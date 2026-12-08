# SPDX-License-Identifier: GPL-3.0-or-later
"""Tests for the HD-1910 driver against an emulated FT-HLS bus (no hardware needed).

Run: python -m pytest tests/test_feetech_hls.py   (or python tests/test_feetech_hls.py)
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import feetech_hls as hls  # noqa: E402


class FakeServoBus:
    """Byte-level emulation of FT-HLS servos sharing one half-duplex line."""

    def __init__(self, ids):
        self.mem = {}
        for i in ids:
            m = bytearray(71)
            m[hls.ADDR_ID] = i
            m[3:5] = (0x4D44).to_bytes(2, "little")
            m[hls.ADDR_PRESENT_POSITION:hls.ADDR_PRESENT_POSITION + 2] = (2048).to_bytes(2, "little")
            m[hls.ADDR_LOCK] = 1
            self.mem[i] = m
        self.rx = bytearray()
        self.packets = []

    # serial API
    def reset_input_buffer(self):
        self.rx.clear()

    def read(self, size):
        out = bytes(self.rx[:size])
        del self.rx[:size]
        return out

    def write(self, data):
        assert data[:2] == b"\xff\xff"
        servo_id, length, inst = data[2], data[3], data[4]
        params = data[5:5 + length - 2]
        assert hls.checksum(data[2:-1]) == data[-1]
        self.packets.append((servo_id, inst, bytes(params)))
        if inst == hls.INST_PING and servo_id in self.mem:
            self._reply(servo_id, b"")
        elif inst == hls.INST_READ and servo_id in self.mem:
            a, n = params
            self._reply(servo_id, bytes(self.mem[servo_id][a:a + n]))
        elif inst == hls.INST_WRITE and servo_id in self.mem:
            a = params[0]
            self.mem[servo_id][a:a + len(params) - 1] = params[1:]
            if params[0] == hls.ADDR_ID:
                self.mem[params[1]] = self.mem.pop(servo_id)
        elif inst == hls.INST_SYNC_WRITE:
            a, n = params[0], params[1]
            body = params[2:]
            for k in range(0, len(body), n + 1):
                sid = body[k]
                if sid in self.mem:
                    self.mem[sid][a:a + n] = body[k + 1:k + 1 + n]
        elif inst == hls.INST_SYNC_READ:
            a, n = params[0], params[1]
            for sid in params[2:]:
                if sid in self.mem:
                    self._reply(sid, bytes(self.mem[sid][a:a + n]))
        return len(data)

    def _reply(self, servo_id, payload):
        body = bytes([servo_id, len(payload) + 2, 0]) + payload
        self.rx += b"\xff\xff" + body + bytes([hls.checksum(body)])


def make(ids=(11, 12, 13)):
    fake = FakeServoBus(ids)
    return fake, hls.HD1910Controller(bus=hls.FeetechBus(fake))


def test_packet_checksum():
    # Feetech manual example: ping ID 1 -> FF FF 01 02 01 FB
    assert hls.build_packet(1, hls.INST_PING) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])


def test_ping_and_read():
    fake, ctrl = make()
    assert ctrl.bus.ping(11) and not ctrl.bus.ping(99)
    assert int.from_bytes(ctrl.bus.read(12, hls.ADDR_MODEL, 2), "little") == 0x4D44


def test_goal_position_uses_write_pos_ex_block():
    fake, ctrl = make()
    ctrl.sync_write_goal_position([11, 12], [0.0, math.pi / 2])
    sid, inst, params = fake.packets[-1]
    assert (sid, inst) == (hls.BROADCAST_ID, hls.INST_SYNC_WRITE)
    assert params[0] == hls.ADDR_ACCEL and params[1] == hls.WRITE_POS_EX_LEN
    m11, m12 = fake.mem[11], fake.mem[12]
    assert int.from_bytes(m11[42:44], "little") == 2048
    assert int.from_bytes(m12[42:44], "little") == 3072
    assert int.from_bytes(m12[44:46], "little") == 980  # goal torque must not be 0
    assert m12[41] == 0 and int.from_bytes(m12[46:48], "little") == 0


def test_state_block_decoding():
    fake, ctrl = make()
    m = fake.mem[13]
    m[56:58] = (1024).to_bytes(2, "little")                 # -90 deg
    m[58:60] = (0x8000 | 100).to_bytes(2, "little")         # -100 * 0.732 rpm
    m[62] = 74                                              # 7.4 V
    m[69:71] = (200).to_bytes(2, "little")                  # 1.3 A
    ids = [11, 13]
    pos = ctrl.sync_read_present_position(ids)
    n = len(fake.packets)
    vel = ctrl.sync_read_present_velocity(ids)
    cur = ctrl.sync_read_present_current(ids)
    volt = ctrl.sync_read_present_input_voltage(ids)
    assert len(fake.packets) == n, "velocity/current/voltage should reuse the position read"
    assert abs(pos[0]) < 1e-9 and abs(pos[1] + math.pi / 2) < 1e-9
    assert abs(vel[1] + 100 * 0.732 * 2 * math.pi / 60) < 1e-9
    assert abs(cur[1] - 1.3) < 1e-9 and volt[1] == 74.0


def test_pd_and_torque_writes():
    fake, ctrl = make()
    ctrl.sync_write_pd([11, 12], [6, 32], [20, 40])
    assert list(fake.mem[11][50:52]) == [6, 20] and list(fake.mem[12][50:52]) == [32, 40]
    assert ctrl.sync_read_kp([11, 12]) == [6, 32]
    ctrl.sync_write_torque_enable([11, 12], [True, False])
    assert fake.mem[11][40] == 1 and fake.mem[12][40] == 0


def test_round_trip_angles():
    for raw in (0, 1, 2048, 4095):
        assert hls.HD1910Controller.rad_to_raw(hls.HD1910Controller.raw_to_rad(raw)) == raw


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
