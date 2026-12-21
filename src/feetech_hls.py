# SPDX-License-Identifier: GPL-3.0-or-later
"""Feetech FT-HLS bus driver for the HD-1910-C001 servo.

The HD-1910 speaks Feetech's Dynamixel-1.0-style packet protocol but uses the HLS
memory table, which differs from the STS3215 table that rustypot ships (for example
Kp is at address 50, not 21, and a bare goal-position write does not move the servo).
This module therefore talks to the servos directly over pyserial.

Register map and unit conversions follow the hardware-verified notes of the
OpenMicroDuck runtime (JoyandAI/microduck, docs/design/robotd-design.md, firmware 3.46).

    Packet:  FF FF ID LEN INST PARAMS... CHECK      LEN = len(PARAMS) + 2
    Status:  FF FF ID LEN ERR  PARAMS... CHECK      CHECK = ~(ID + LEN + INST/ERR + sum(PARAMS)) & 0xFF
    Multi-byte values are little-endian; signed values use BIT15 as the sign bit.
"""

from __future__ import annotations

import math
import time
from typing import Iterable, Protocol

# --- Instructions --------------------------------------------------------------------
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83
BROADCAST_ID = 0xFE

# --- HLS memory table (decimal addresses) ----------------------------------------------
ADDR_MODEL = 3            # 2 bytes, read only
ADDR_ID = 5               # 1 byte, EEPROM
ADDR_BAUD = 6             # 1 byte, EEPROM, 0 = 1 Mbps
ADDR_SECOND_ID = 7        # 1 byte, EEPROM, factory 253. NOT a return delay (HLS has none)
ADDR_RESPONSE_LEVEL = 8   # 1 byte, EEPROM, 0 = answer READ/PING only, 1 = answer everything
ADDR_MIN_ANGLE = 9        # 2 bytes
ADDR_MAX_ANGLE = 11       # 2 bytes
ADDR_MAX_TEMP = 13        # 1 byte, degC
ADDR_MAX_VOLTAGE = 14     # 1 byte, 0.1 V
ADDR_MIN_VOLTAGE = 15     # 1 byte, 0.1 V
ADDR_MAX_TORQUE = 16      # 2 bytes, 0.1 %
ADDR_PROTECTION_CURRENT = 28  # 2 bytes, 6.5 mA
ADDR_OFFSET = 31          # 2 bytes, BIT15 sign
ADDR_MODE = 33            # 1 byte, 4 = pure position PD
ADDR_TORQUE_ENABLE = 40   # 1 byte
ADDR_ACCEL = 41           # 1 byte, first byte of the WritePosEx block
ADDR_GOAL_POSITION = 42   # 2 bytes
ADDR_GOAL_TORQUE = 44     # 2 bytes, 0.1 %
ADDR_GOAL_SPEED = 46      # 2 bytes, 0 = max
ADDR_TORQUE_LIMIT = 48    # 2 bytes, 0.1 %
ADDR_KP = 50              # 1 byte, RAM
ADDR_KD = 51              # 1 byte, RAM
ADDR_KI = 52              # 1 byte, RAM
ADDR_LOCK = 55            # 1 byte, 1 = EEPROM locked
ADDR_PRESENT_POSITION = 56  # 2 bytes, start of the state block
ADDR_PRESENT_SPEED = 58   # 2 bytes, 0.732 rpm, BIT15 sign
ADDR_PRESENT_LOAD = 60    # 2 bytes, 0.1 %
ADDR_PRESENT_VOLTAGE = 62  # 1 byte, 0.1 V
ADDR_PRESENT_TEMP = 63    # 1 byte, degC
ADDR_STATUS = 65          # 1 byte
ADDR_MOVING = 66          # 1 byte
ADDR_PRESENT_CURRENT = 69  # 2 bytes, 6.5 mA, BIT15 sign

STATE_BLOCK_LEN = 15      # 56 .. 70 (position .. current)
WRITE_POS_EX_LEN = 7      # accel, pos(2), torque(2), speed(2)

# --- Units ---------------------------------------------------------------------------
RESOLUTION = 4096
SPEED_RPM_PER_LSB = 0.732
CURRENT_A_PER_LSB = 0.0065
VOLTAGE_V_PER_LSB = 0.1


class SerialLike(Protocol):
    def write(self, data: bytes) -> int | None: ...
    def read(self, size: int) -> bytes: ...
    def reset_input_buffer(self) -> None: ...


class FeetechError(RuntimeError):
    pass


def checksum(body: Iterable[int]) -> int:
    return (~sum(body)) & 0xFF


def build_packet(servo_id: int, instruction: int, params: bytes = b"") -> bytes:
    length = len(params) + 2
    body = bytes([servo_id, length, instruction]) + params
    return b"\xff\xff" + body + bytes([checksum(body)])


def u16(value: int) -> bytes:
    return bytes([value & 0xFF, (value >> 8) & 0xFF])


def decode_signed15(raw: int) -> int:
    """BIT15 sign + 15-bit magnitude -> signed int."""
    magnitude = raw & 0x7FFF
    return -magnitude if raw & 0x8000 else magnitude


def encode_signed15(value: int) -> int:
    magnitude = min(abs(int(value)), 0x7FFF)
    return magnitude | 0x8000 if value < 0 else magnitude


class FeetechBus:
    """Minimal FT-HLS transport: PING, READ, WRITE, SYNC_READ, SYNC_WRITE."""

    def __init__(self, port: SerialLike) -> None:
        self._port = port

    @classmethod
    def open(cls, serial_port: str, baudrate: int = 1_000_000, timeout: float = 0.02) -> "FeetechBus":
        import serial  # pyserial

        return cls(serial.Serial(serial_port, baudrate=baudrate, timeout=timeout))

    # -- low level ------------------------------------------------------------------
    def _send(self, packet: bytes) -> None:
        self._port.reset_input_buffer()
        self._port.write(packet)

    def _read_exact(self, size: int) -> bytes:
        data = b""
        while len(data) < size:
            chunk = self._port.read(size - len(data))
            if not chunk:
                break
            data += chunk
        return data

    def _read_status(self, expected_id: int) -> tuple[int, bytes]:
        """Read one status packet. Returns (error_byte, params)."""
        # Find the FF FF header, skipping any noise.
        prev = None
        for _ in range(64):
            byte = self._read_exact(1)
            if not byte:
                raise FeetechError(f"servo {expected_id}: no response")
            if prev == 0xFF and byte[0] == 0xFF:
                break
            prev = byte[0]
        else:
            raise FeetechError(f"servo {expected_id}: no packet header")

        head = self._read_exact(3)  # id, len, err
        if len(head) < 3:
            raise FeetechError(f"servo {expected_id}: truncated status")
        servo_id, length, error = head
        rest = self._read_exact(length - 1)  # params + checksum
        if len(rest) < length - 1:
            raise FeetechError(f"servo {expected_id}: truncated status")
        params, check = rest[:-1], rest[-1]
        if checksum(bytes([servo_id, length, error]) + params) != check:
            raise FeetechError(f"servo {expected_id}: bad checksum")
        if servo_id != expected_id:
            raise FeetechError(f"expected servo {expected_id}, got {servo_id}")
        return error, params

    # -- instructions ---------------------------------------------------------------
    def ping(self, servo_id: int) -> bool:
        self._send(build_packet(servo_id, INST_PING))
        try:
            self._read_status(servo_id)
            return True
        except FeetechError:
            return False

    def read(self, servo_id: int, address: int, length: int) -> bytes:
        self._send(build_packet(servo_id, INST_READ, bytes([address, length])))
        _, params = self._read_status(servo_id)
        if len(params) != length:
            raise FeetechError(f"servo {servo_id}: expected {length} bytes, got {len(params)}")
        return params

    def write(self, servo_id: int, address: int, data: bytes, expect_reply: bool = False) -> None:
        self._send(build_packet(servo_id, INST_WRITE, bytes([address]) + data))
        if expect_reply:
            self._read_status(servo_id)

    def sync_write(self, address: int, data_by_id: dict[int, bytes]) -> None:
        if not data_by_id:
            return
        sizes = {len(d) for d in data_by_id.values()}
        if len(sizes) != 1:
            raise ValueError("sync_write needs the same data length for every servo")
        size = sizes.pop()
        params = bytes([address, size])
        for servo_id, data in data_by_id.items():
            params += bytes([servo_id]) + data
        self._send(build_packet(BROADCAST_ID, INST_SYNC_WRITE, params))

    def sync_read(self, address: int, length: int, ids: list[int]) -> dict[int, bytes]:
        self._send(build_packet(BROADCAST_ID, INST_SYNC_READ, bytes([address, length]) + bytes(ids)))
        result: dict[int, bytes] = {}
        for servo_id in ids:
            _, params = self._read_status(servo_id)
            if len(params) != length:
                raise FeetechError(f"servo {servo_id}: expected {length} bytes, got {len(params)}")
            result[servo_id] = params
        return result


class HD1910Controller:
    """HD-1910 servos with the same method names microban used on Xl330PyController.

    Angles are radians with 0 at the servo's neutral (raw 2048), velocities rad/s,
    currents amps. Direction and zero offsets are applied by the caller.
    One sync_read of the 15-byte state block fills position, velocity, current and
    voltage; the following velocity/current/voltage reads on the same ids reuse it.
    """

    CACHE_TTL_S = 0.010

    def __init__(
        self,
        serial_port: str = "/dev/ttyAMA0",
        baudrate: int = 1_000_000,
        timeout: float = 0.02,
        bus: FeetechBus | None = None,
        goal_torque: int = 980,
    ) -> None:
        self.bus = bus if bus is not None else FeetechBus.open(serial_port, baudrate, timeout)
        self.goal_torque = goal_torque
        self._cache_ids: tuple[int, ...] = ()
        self._cache_time = 0.0
        self._cache: dict[int, bytes] = {}

    # -- state block ----------------------------------------------------------------
    def _state(self, ids: list[int], fresh: bool) -> dict[int, bytes]:
        key = tuple(ids)
        now = time.perf_counter()
        if fresh or key != self._cache_ids or now - self._cache_time > self.CACHE_TTL_S:
            self._cache = self.bus.sync_read(ADDR_PRESENT_POSITION, STATE_BLOCK_LEN, ids)
            self._cache_ids = key
            self._cache_time = now
        return self._cache

    @staticmethod
    def _field(block: bytes, address: int, size: int) -> int:
        offset = address - ADDR_PRESENT_POSITION
        return int.from_bytes(block[offset:offset + size], "little")

    @staticmethod
    def raw_to_rad(raw: int) -> float:
        return 2.0 * math.pi * raw / RESOLUTION - math.pi

    @staticmethod
    def rad_to_raw(rad: float) -> int:
        raw = round((rad + math.pi) * RESOLUTION / (2.0 * math.pi))
        return max(0, min(RESOLUTION - 1, raw))

    @staticmethod
    def speed_raw_to_rad_s(raw: int) -> float:
        return decode_signed15(raw) * SPEED_RPM_PER_LSB * 2.0 * math.pi / 60.0

    # -- reads ----------------------------------------------------------------------
    def sync_read_present_position(self, ids: list[int]) -> list[float]:
        state = self._state(ids, fresh=True)
        return [self.raw_to_rad(self._field(state[i], ADDR_PRESENT_POSITION, 2)) for i in ids]

    def read_present_position(self, motor_id: int) -> float:
        return self.sync_read_present_position([motor_id])[0]

    def sync_read_present_velocity(self, ids: list[int]) -> list[float]:
        state = self._state(ids, fresh=False)
        return [self.speed_raw_to_rad_s(self._field(state[i], ADDR_PRESENT_SPEED, 2)) for i in ids]

    def read_present_velocity(self, motor_id: int) -> float:
        return self.sync_read_present_velocity([motor_id])[0]

    def sync_read_present_current(self, ids: list[int]) -> list[float]:
        state = self._state(ids, fresh=False)
        return [decode_signed15(self._field(state[i], ADDR_PRESENT_CURRENT, 2)) * CURRENT_A_PER_LSB for i in ids]

    def sync_read_present_input_voltage(self, ids: list[int]) -> list[float]:
        """Raw 0.1 V units, like the XL330 present_input_voltage register."""
        state = self._state(ids, fresh=False)
        return [float(self._field(state[i], ADDR_PRESENT_VOLTAGE, 1)) for i in ids]

    def read_present_input_voltage(self, motor_id: int) -> float:
        return float(self.bus.read(motor_id, ADDR_PRESENT_VOLTAGE, 1)[0])

    def sync_read_kp(self, ids: list[int]) -> list[int]:
        return [block[0] for block in (self.bus.sync_read(ADDR_KP, 1, ids)[i] for i in ids)]

    # -- writes ---------------------------------------------------------------------
    def sync_write_torque_enable(self, ids: list[int], values: list[bool]) -> None:
        self.bus.sync_write(ADDR_TORQUE_ENABLE, {i: bytes([1 if v else 0]) for i, v in zip(ids, values)})

    def sync_write_response_level(self, ids: list[int], levels: list[int]) -> None:
        self.bus.sync_write(ADDR_RESPONSE_LEVEL, {i: bytes([lvl]) for i, lvl in zip(ids, levels)})

    def sync_write_goal_position(self, ids: list[int], positions: list[float]) -> None:
        """WritePosEx block: accel 0 (max), position, goal torque, speed 0 (max).

        A bare 2-byte write to address 42 leaves goal torque at 0 and the HD-1910 does
        not move, so the whole 7-byte block is written every time.
        """
        data = {
            i: bytes([0]) + u16(self.rad_to_raw(p)) + u16(self.goal_torque) + u16(0)
            for i, p in zip(ids, positions)
        }
        self.bus.sync_write(ADDR_ACCEL, data)

    def sync_write_pd(self, ids: list[int], kps: list[int], kds: list[int]) -> None:
        self.bus.sync_write(ADDR_KP, {i: bytes([kp & 0xFF, kd & 0xFF]) for i, kp, kd in zip(ids, kps, kds)})

    # -- setup helpers (EEPROM) -----------------------------------------------------
    def write_eeprom(self, motor_id: int, address: int, data: bytes) -> None:
        self.bus.write(motor_id, ADDR_LOCK, bytes([0]))
        time.sleep(0.01)
        self.bus.write(motor_id, address, data)
        time.sleep(0.02)
        self.bus.write(motor_id, ADDR_LOCK, bytes([1]))
        time.sleep(0.01)
