# SPDX-License-Identifier: GPL-3.0-or-later
"""Drive the MuJoCo simulation with a gamepad (Linux joystick API, same as the robot).

The gamepad does not replace the viewer keyboard: both stay active. Sticks set the
velocity command directly (absolute, like on the robot); buttons are forwarded as the
matching viewer key, so every action behaves exactly as with the keyboard.
"""

from input.gamepad_input import GamepadInputSource
from sim.mujoco_input import MuJoCoInputSource

# Gamepad button name -> viewer key it acts like. Same moves as on the robot (A = walk,
# B = stop); START resets the robot pose, which only makes sense in simulation.
SIM_BUTTON_KEYS = {
    "A": "V",      # walk on/off
    "X": "S",      # squat on/off
    "Y": "H",      # head move on/off
    "B": "Q",      # quit
    "START": "R",  # reset to the initial pose
    "BACK": "I",   # IMU frame + terminal display
}


class SimGamepadInputSource(GamepadInputSource):
    """Gamepad that writes into a MuJoCoInputSource instead of keeping its own state."""

    def __init__(self, target: MuJoCoInputSource, device_path: str | None = None) -> None:
        # No moves/IMU handled by the base class: every button goes through _handle_button.
        super().__init__(button_moves={}, imu_button=None, device_path=device_path)
        self._target = target
        self._keycode_by_number = {
            self._number(button): ord(key) for button, key in SIM_BUTTON_KEYS.items()
        }

    def _set_velocity(self, axis: str, norm: float) -> None:
        self._target.set_velocity(axis, norm)

    def _on_disconnect(self) -> None:
        for axis in ("vx", "vy", "vtheta"):
            self._target.set_velocity(axis, 0.0)
        print("Gamepad disconnected (velocity zeroed)", flush=True)

    def _handle_button(self, number: int) -> None:
        keycode = self._keycode_by_number.get(number)
        if keycode is not None:
            self._target.key_callback(keycode)

    def _print_help(self) -> None:
        names = {
            "V": "toggle move 'walk'", "S": "toggle move 'squat'", "H": "toggle move 'head'",
            "Q": "quit", "R": "reset robot to initial pose", "I": "toggle IMU frame + display",
        }
        print("Gamepad controls (keyboard still works):")
        print("  left stick   vx (up/down), vy (left/right)")
        print("  right stick  vtheta")
        for button, key in SIM_BUTTON_KEYS.items():
            print(f"  [{button}]  {names[key]}")
