# SPDX-License-Identifier: GPL-3.0-or-later
"""Open the servo bus for the configured SERVO_MODEL (no IMU, usable from setup scripts)."""

from constants import SERVO_MODEL, HD1910_GOAL_TORQUE


def make_servo_controller(serial_port: str = "/dev/ttyAMA0", baudrate: int = 1_000_000, timeout: float = 0.1):
    """Open the servo bus for SERVO_MODEL."""
    if SERVO_MODEL == "hd1910":
        from feetech_hls import HD1910Controller

        return HD1910Controller(serial_port=serial_port, baudrate=baudrate, goal_torque=HD1910_GOAL_TORQUE)
    if SERVO_MODEL == "xl330":
        from rustypot import Xl330PyController

        return Xl330PyController(serial_port=serial_port, baudrate=baudrate, timeout=timeout)
    raise ValueError(f"Unknown SERVO_MODEL {SERVO_MODEL!r}")
