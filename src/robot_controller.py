# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright 2026 Marc Duclusaud

import numpy as np

from constants import (
    MOTOR_TO_ID,
    MOTOR_SIGN,
    IMU_I2C_BUS,
    PRESENT_CURRENT_UNIT_A,
    SERVO_MODEL,
    KP_DEFAULT,
    KP_RL,
    HD1910_DIRECTION,
    HD1910_ZERO_OFFSET,
    HD1910_PD_DEFAULT,
    HD1910_PD_RL,
    HD1910_KP_PER_XL330_KP,
    HD1910_KD_FALLBACK,
)
from imu_reader import ThreadedIMUReader
from servo_bus import make_servo_controller


def xl330_kp_to_hd1910_pd(kp: int) -> tuple[int, int]:
    """Map the XL330-unit gains used across the code base to HD-1910 (Kp, Kd) registers."""
    if kp == KP_DEFAULT:
        return HD1910_PD_DEFAULT
    if kp == KP_RL:
        return HD1910_PD_RL
    return max(0, min(254, round(kp * HD1910_KP_PER_XL330_KP))), HD1910_KD_FALLBACK


def hd1910_kp_to_xl330(kp: int) -> int:
    if kp == HD1910_PD_DEFAULT[0]:
        return KP_DEFAULT
    if kp == HD1910_PD_RL[0]:
        return KP_RL
    return round(kp / HD1910_KP_PER_XL330_KP)


class RobotController:
    """Servo bus + IMU. Angles in rad, velocities in rad/s, currents in A, joint frame
    as defined by MOTOR_SIGN (XL330 convention)."""

    def __init__(self, serial_port: str = "/dev/ttyAMA0", baudrate: int = 1_000_000, timeout: float = 0.1) -> None:
        self._hd1910 = SERVO_MODEL == "hd1910"
        self._controller = make_servo_controller(serial_port, baudrate, timeout)
        self._id_to_sign: dict[int, float] = {MOTOR_TO_ID[name]: MOTOR_SIGN[name] for name in MOTOR_TO_ID}
        if self._hd1910:
            for motor_id in self._id_to_sign:
                self._id_to_sign[motor_id] *= HD1910_DIRECTION
        self._id_to_offset: dict[int, float] = {
            MOTOR_TO_ID[name]: HD1910_ZERO_OFFSET.get(name, 0.0) if self._hd1910 else 0.0 for name in MOTOR_TO_ID
        }
        self._imu_reader = ThreadedIMUReader(i2c_bus=IMU_I2C_BUS, frequency_hz=200.0)
        self._imu_reader.start()

    @property
    def measures_current_for_free(self) -> bool:
        """HD-1910 returns current in the same bus transaction as position."""
        return self._hd1910

    def sync_write_torque_enable(self, ids: list[int], values: list[bool]) -> None:
        self._controller.sync_write_torque_enable(ids, values)

    def sync_write_status_return_level(self, ids: list[int], levels: list[int]) -> None:
        if self._hd1910:
            # XL330: 0 ping only, 1 reads only, 2 everything. HD-1910: 0 reads/ping only, 1 everything.
            self._controller.sync_write_response_level(ids, [1 if lvl >= 2 else 0 for lvl in levels])
        else:
            self._controller.sync_write_status_return_level(ids, levels)

    def _to_hw(self, motor_id: int, pos: float) -> float:
        return (pos - self._id_to_offset[motor_id]) * self._id_to_sign[motor_id]

    def _from_hw(self, motor_id: int, raw: float) -> float:
        return raw * self._id_to_sign[motor_id] + self._id_to_offset[motor_id]

    def sync_write_goal_position(self, ids: list[int], positions: list[float]) -> None:
        hw_positions = [self._to_hw(motor_id, pos) for motor_id, pos in zip(ids, positions)]
        self._controller.sync_write_goal_position(ids, hw_positions)

    def sync_read_present_position(self, ids: list[int]) -> list[float]:
        raw = self._controller.sync_read_present_position(ids)
        return [self._from_hw(motor_id, r) for motor_id, r in zip(ids, raw)]

    def read_present_position(self, motor_id: int) -> float:
        raw = self._controller.read_present_position(motor_id)
        return self._from_hw(motor_id, raw)

    def _velocity_scale(self) -> float:
        # XL330 returns raw counts of 0.229 rpm; the HD-1910 driver already returns rad/s.
        return 1.0 if self._hd1910 else 0.229 * np.pi / 30

    def sync_read_present_velocity(self, ids: list[int]) -> list[float]:
        raw = np.array(self._controller.sync_read_present_velocity(ids)) * self._velocity_scale()
        return [r * self._id_to_sign[motor_id] for motor_id, r in zip(ids, raw)]

    def read_present_velocity(self, motor_id: int) -> float:
        raw = self._controller.read_present_velocity(motor_id) * self._velocity_scale()
        return raw * self._id_to_sign[motor_id]

    def sync_read_present_current(self, ids: list[int]) -> list[float]:
        """Present current per motor, in Amps (signed). Magnitude is what matters for the BMS budget."""
        raw = self._controller.sync_read_present_current(ids)
        if self._hd1910:
            return [float(r) for r in raw]
        return [
            (r[0] if isinstance(r, (list, tuple)) else float(r)) * PRESENT_CURRENT_UNIT_A
            for r in raw
        ]

    def sync_read_present_input_voltage(self, ids: list[int]) -> list[float]:
        raw = self._controller.sync_read_present_input_voltage(ids)
        return [r[0] if isinstance(r, (list, tuple)) else float(r) for r in raw]

    def read_present_input_voltage(self, motor_id: int) -> float:
        raw = self._controller.read_present_input_voltage(motor_id)
        return raw[0] if isinstance(raw, (list, tuple)) else float(raw)

    def sync_read_kp(self, ids: list[int]) -> list[int]:
        """Gains in XL330 units, whatever the servo."""
        if self._hd1910:
            return [hd1910_kp_to_xl330(int(v)) for v in self._controller.sync_read_kp(ids)]
        return [int(v) for v in self._controller.sync_read_position_p_gain(ids)]

    def sync_write_kp(self, ids: list[int], gains: list[int]) -> None:
        """Gains in XL330 units (KP_DEFAULT, KP_RL, ...), mapped for the HD-1910."""
        if self._hd1910:
            pairs = [xl330_kp_to_hd1910_pd(int(g)) for g in gains]
            self._controller.sync_write_pd(ids, [p[0] for p in pairs], [p[1] for p in pairs])
        else:
            self._controller.sync_write_position_p_gain(ids, gains)

    def read_acc(self) -> tuple[float, float, float]:
        """Return raw accelerometer (ax, ay, az) in g."""
        return self._imu_reader.get_latest().acc

    def read_gyro(self) -> tuple[float, float, float]:
        """Return (gx, gy, gz) in rad/s."""
        return self._imu_reader.get_latest().gyro

    def read_quat(self, dt: float) -> tuple[float, float, float, float]:
        """Return orientation quaternion (w, x, y, z)."""
        _ = dt
        return self._imu_reader.get_latest().quat

    def get_imu_status(self) -> dict[str, float | int | bool]:
        return self._imu_reader.get_status()

    def shutdown(self) -> None:
        self._imu_reader.stop()

    def close(self) -> None:
        self.shutdown()
