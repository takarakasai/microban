# SPDX-License-Identifier: GPL-3.0-or-later
"""Interactive gamepad mapping wizard.

Different controllers (Xbox over Bluetooth or USB, PlayStation, cheap generic pads)
report different axis and button numbers through the Linux joystick API. This tool asks
you to move each stick and press each button once, then writes the numbers it saw to a
mapping file that the robot (src/main.py, the headless daemon) and the simulation
(make sim) load automatically.

Usage (on the Pi with `make gamepad-map`, or on a Linux PC with `make gamepad-map-local`):
    PYTHONPATH=src python src/gamepad_map.py            # run the wizard
    PYTHONPATH=src python src/gamepad_map.py --test     # show what the sticks/buttons do now

Press Enter at any step to skip it and keep the current value.
"""

import argparse
import json
import os
import select
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Iterator

from input import gamepad_input as gp

# An axis counts as "moved" once it is this far from where it started (half of full scale),
# so that the small cross-talk of a stick pushed slightly off-axis is ignored.
MOVE_DELTA = 16000

# Steps of the wizard: (key, prompt). Sticks map to a velocity command with the
# convention used everywhere else: forward = +vx, left = +vy, turn left (CCW) = +vtheta.
STICK_STEPS = [
    ("vx", "Push the LEFT stick fully FORWARD (up), then let it go"),
    ("vy", "Push the LEFT stick fully LEFT, then let it go"),
    ("vtheta", "Push the RIGHT stick fully LEFT, then let it go"),
]
TRIGGER_STEPS = [
    ("LT", "Press the LEFT trigger (LT / L2 / ZL) fully, then release it"),
    ("RT", "Press the RIGHT trigger (RT / R2 / ZR) fully, then release it"),
]
BUTTON_STEPS = [
    ("A", "walk on/off"),
    ("B", "stop the control loop (sim: quit)"),
    ("X", "squat on/off"),
    ("Y", "head move on/off"),
    ("BACK", "IMU display on/off (View / Share / Select)"),
    ("START", "hold to launch in headless mode (sim: reset pose) (Menu / Options / Start)"),
]


@dataclass
class Event:
    """One input event: a joystick axis/button change, or the user pressing Enter."""

    kind: str  # "axis", "button" or "skip"
    number: int = 0
    value: int = 0


@dataclass
class AxisCapture:
    axis: int
    rest: int
    peak: int

    @property
    def pressed_high(self) -> bool:
        return self.peak > self.rest


@dataclass
class Mapping:
    name: str | None = None
    axes: dict[str, dict] = field(default_factory=dict)
    buttons: dict[str, int] = field(default_factory=dict)
    triggers: dict[str, dict] = field(default_factory=dict)

    def to_json(self) -> dict:
        out: dict = {"name": self.name, "axes": self.axes, "buttons": self.buttons}
        if self.triggers:
            out["triggers"] = self.triggers
        return out


def capture_axis(events: Iterator[Event], start_values: dict[int, int], exclude: set[int],
                 button_exclude: set[int] | None = None) -> AxisCapture | int | None:
    """Wait for one axis to be pushed and released; return it, or None if skipped.

    The deflection is measured from `start_values` (the startup snapshot; 0 for an axis
    not in it). The first non-excluded axis that moves MOVE_DELTA away from there is the
    one; it is returned once it has come back MOVE_DELTA from its peak.

    With `button_exclude` set (triggers), a button press not in it is accepted too and
    its number is returned: ZL/ZR on Switch-style pads are buttons, not axes.
    """
    candidate: int | None = None
    peak = 0
    for ev in events:
        if ev.kind == "skip":
            return None
        if (button_exclude is not None and candidate is None and ev.kind == "button"
                and ev.value == 1 and ev.number not in button_exclude):
            return ev.number
        if ev.kind != "axis":
            continue
        start = start_values.get(ev.number, 0)
        if candidate is None:
            if ev.number not in exclude and abs(ev.value - start) >= MOVE_DELTA:
                candidate, peak = ev.number, ev.value
            continue
        if ev.number != candidate:
            continue
        if abs(ev.value - start) > abs(peak - start):
            peak = ev.value
        elif abs(ev.value - peak) >= MOVE_DELTA:
            return AxisCapture(axis=candidate, rest=start, peak=peak)
    return None


def capture_button(events: Iterator[Event], exclude: set[int]) -> int | None:
    """Wait for a button press that is not already used; None if skipped."""
    for ev in events:
        if ev.kind == "skip":
            return None
        if ev.kind == "button" and ev.value == 1:
            if ev.number in exclude:
                print(f"  button {ev.number} is already used, press another one (Enter to skip)")
                continue
            return ev.number
    return None


def run_wizard(events: Iterator[Event], start_values: dict[int, int], name: str | None,
               say: Callable[[str], None] = print) -> Mapping:
    mapping = Mapping(name=name)

    used_axes: set[int] = set()
    used_buttons: set[int] = set()
    for key, prompt in STICK_STEPS:
        say(f"\n{prompt}  [Enter = skip]")
        cap = capture_axis(events, start_values, used_axes)
        if not isinstance(cap, AxisCapture):
            say("  skipped")
            continue
        sign = 1.0 if cap.peak > 0 else -1.0
        mapping.axes[key] = {"axis": cap.axis, "sign": sign}
        used_axes.add(cap.axis)
        say(f"  -> axis {cap.axis}, sign {sign:+.0f}")

    say("\nTriggers are only used by headless mode (hold both to power off the Pi).")
    for key, prompt in TRIGGER_STEPS:
        say(f"\n{prompt}  [Enter = skip]")
        cap = capture_axis(events, start_values, used_axes, button_exclude=used_buttons)
        if cap is None:
            say("  skipped")
            continue
        if not isinstance(cap, AxisCapture):
            mapping.triggers[key] = {"button": cap}
            used_buttons.add(cap)
            say(f"  -> button {cap}")
            continue
        # "Pressed" = within MOVE_DELTA of a full press (about 3/4 travel). The rest value
        # is not used: some drivers report a trigger as 0 until it is first pressed.
        threshold = cap.peak - MOVE_DELTA if cap.pressed_high else cap.peak + MOVE_DELTA
        mapping.triggers[key] = {"axis": cap.axis, "threshold": threshold, "pressed_high": cap.pressed_high}
        used_axes.add(cap.axis)
        say(f"  -> axis {cap.axis} (pressed at {cap.peak})")

    for key, role in BUTTON_STEPS:
        say(f"\nPress the button for [{key}]: {role}  [Enter = skip]")
        number = capture_button(events, used_buttons)
        if number is None:
            say("  skipped")
            continue
        mapping.buttons[key] = number
        used_buttons.add(number)
        say(f"  -> button {number}")

    return mapping


# ----------------------------------------------------------------------------
# Device I/O


def read_events(fd: int, start_values: dict[int, int], watch_stdin: bool = True) -> Iterator[Event]:
    """Yield events from a joystick fd forever; Enter on stdin yields a "skip" event."""
    while True:
        fds = [fd, sys.stdin] if watch_stdin else [fd]
        ready = select.select(fds, [], [], 0.1)[0]
        if sys.stdin in ready:
            if sys.stdin.readline():
                yield Event("skip")
            else:
                watch_stdin = False  # stdin closed (not a terminal): no skipping
        if fd not in ready:
            continue
        try:
            data = os.read(fd, gp.JS_EVENT.size * 32)
        except BlockingIOError:
            continue
        if not data:
            raise RuntimeError("Gamepad disconnected")
        for offset in range(0, len(data) - gp.JS_EVENT.size + 1, gp.JS_EVENT.size):
            _, value, ev_type, number = gp.JS_EVENT.unpack_from(data, offset)
            if ev_type & gp.JS_EVENT_INIT:
                if ev_type & gp.JS_EVENT_AXIS:
                    start_values[number] = value
                continue
            if ev_type == gp.JS_EVENT_AXIS:
                yield Event("axis", number, value)
            elif ev_type == gp.JS_EVENT_BUTTON:
                yield Event("button", number, value)


def open_device() -> tuple[int, str]:
    path = gp.find_gamepad_path()
    if path is None:
        sys.exit("No gamepad found (/dev/input/js*). Connect it first, or set MICROBAN_GAMEPAD_DEVICE.")
    return os.open(path, os.O_RDONLY | os.O_NONBLOCK), path


def drain_init(fd: int, start_values: dict[int, int]) -> None:
    """Read the startup snapshot so the axis rest values are known."""
    deadline = time.monotonic() + 0.3
    while time.monotonic() < deadline:
        if not select.select([fd], [], [], 0.05)[0]:
            continue
        data = os.read(fd, gp.JS_EVENT.size * 64)
        for offset in range(0, len(data) - gp.JS_EVENT.size + 1, gp.JS_EVENT.size):
            _, value, ev_type, number = gp.JS_EVENT.unpack_from(data, offset)
            if ev_type == (gp.JS_EVENT_AXIS | gp.JS_EVENT_INIT):
                start_values[number] = value


def live_test() -> None:
    """Print the normalized command and button names as the current mapping sees them."""
    fd, path = open_device()
    print(f"{path}: {gp.gamepad_name(path) or 'unknown'}")
    print(f"mapping: {gp.select_mapping_for(path) or 'built-in defaults (Xbox)'}")
    print("Move the sticks / press buttons. Ctrl+C to quit.\n")
    names = {v: k for k, v in gp.XBOX_BUTTONS.items()}
    src = gp.GamepadInputSource.__new__(gp.GamepadInputSource)  # only for _normalize
    vel = {"vx": 0.0, "vy": 0.0, "vtheta": 0.0}
    try:
        for ev in read_events(fd, {}, watch_stdin=False):
            if ev.kind == "axis":
                if ev.number == gp._AXIS_LY:
                    vel["vx"] = gp.VX_SIGN * src._normalize(ev.value)
                elif ev.number == gp._AXIS_LX:
                    vel["vy"] = gp.VY_SIGN * src._normalize(ev.value)
                elif ev.number == gp._AXIS_RX:
                    vel["vtheta"] = gp.VTHETA_SIGN * src._normalize(ev.value)
                trig = [t for t, a in gp.TRIGGER_AXES.items() if a == ev.number and t not in gp.TRIGGER_BUTTONS
                        and gp.trigger_pressed(t, ev.value)]
                extra = f"  {'+'.join(trig)} pressed" if trig else ""
                print(f"\rvx {vel['vx']:+.2f}  vy {vel['vy']:+.2f}  vtheta {vel['vtheta']:+.2f}{extra}      ",
                      end="", flush=True)
            elif ev.kind == "button" and ev.value == 1:
                trig = [t for t, b in gp.TRIGGER_BUTTONS.items() if b == ev.number]
                label = trig[0] if trig else names.get(ev.number, "(unmapped)")
                print(f"\nbutton {ev.number} = {label}")
    except KeyboardInterrupt:
        print()
    except RuntimeError as exc:
        print(f"\n{exc}")
    finally:
        os.close(fd)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--test", action="store_true", help="show live what the current mapping does")
    parser.add_argument("--output", type=Path, default=gp.MAPPING_PATH, help=f"mapping file (default {gp.MAPPING_PATH})")
    args = parser.parse_args()

    if args.test:
        live_test()
        return

    fd, path = open_device()
    name = gp.gamepad_name(path)
    print(f"Gamepad: {path} ({name or 'unknown'})")
    print("Keep the sticks centered and the triggers released while starting...")
    start_values: dict[int, int] = {}
    drain_init(fd, start_values)
    try:
        mapping = run_wizard(read_events(fd, start_values), start_values, name)
    except (KeyboardInterrupt, RuntimeError) as exc:
        sys.exit(f"\n{exc or 'Aborted'}: nothing written.")
    finally:
        os.close(fd)

    # Keep values the user skipped from the existing file, so a re-run can fix one control.
    previous: dict = {}
    if args.output.is_file():
        try:
            previous = json.loads(args.output.read_text(encoding="utf-8"))
        except ValueError:
            previous = {}
    merged = mapping.to_json()
    for section in ("axes", "buttons", "triggers"):
        merged[section] = {**previous.get(section, {}), **merged.get(section, {})}
        if not merged[section]:
            merged.pop(section)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(merged, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved {args.output}. Check it with: python src/gamepad_map.py --test")


if __name__ == "__main__":
    main()
