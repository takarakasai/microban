# SPDX-License-Identifier: GPL-3.0-or-later
"""Tests for the gamepad mapping wizard, mapping files and the simulation gamepad bridge.

No controller needed: joystick events are fed in as lists.
Run: python -m pytest tests/test_gamepad.py
"""

import importlib
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))


@pytest.fixture
def gp(tmp_path, monkeypatch):
    """A freshly imported gamepad_input with no mapping file."""
    monkeypatch.setenv("MICROBAN_GAMEPAD_CONFIG", str(tmp_path / "gamepad.json"))
    import input.gamepad_input as module

    return importlib.reload(module)


def axis_sweep(number, start, end, steps=6):
    from gamepad_map import Event

    return [Event("axis", number, start + (end - start) * i // steps) for i in range(1, steps + 1)]


def test_capture_stick_ignores_crosstalk(gp):
    from gamepad_map import Event, capture_axis

    events = [Event("axis", 0, 3000), *axis_sweep(1, 0, -32767), Event("axis", 0, -2000), *axis_sweep(1, -32767, 0)]
    cap = capture_axis(iter(events), {0: 0, 1: 0}, exclude=set())
    assert (cap.axis, cap.peak) == (1, -32767)


def test_capture_trigger_reported_as_zero_until_pressed(gp):
    from gamepad_map import capture_axis

    events = axis_sweep(5, 0, 32767) + axis_sweep(5, 32767, -32767)
    cap = capture_axis(iter(events), {5: 0}, exclude=set())
    assert cap.axis == 5 and cap.pressed_high


def test_capture_skips_excluded_and_enter(gp):
    from gamepad_map import Event, capture_axis

    assert capture_axis(iter(axis_sweep(1, 0, 32767) + [Event("skip")]), {}, exclude={1}) is None


def test_wizard_ps4_like_layout(gp, tmp_path):
    """PlayStation-style layout: right stick on axis 3, triggers on 2/5, other buttons."""
    from gamepad_map import Event, run_wizard

    def push(axis, peak, rest=0):
        return axis_sweep(axis, rest, peak) + axis_sweep(axis, peak, rest)

    events = [
        *push(1, -32767),            # left stick forward -> axis 1 negative
        *push(0, -32767),            # left stick left -> axis 0 negative
        *push(3, -32767),            # right stick left -> axis 3 negative
        *push(2, 32767, -32767),     # L2
        Event("skip"),               # R2 skipped
        Event("button", 0, 1), Event("button", 0, 0),   # A (cross)
        Event("button", 0, 1),                          # same button again: refused
        Event("button", 1, 1),                          # B (circle)
        Event("button", 3, 1),                          # X (square)
        Event("button", 2, 1),                          # Y (triangle)
        Event("button", 8, 1),                          # BACK (share)
        Event("button", 9, 1),                          # START (options)
    ]
    mapping = run_wizard(iter(events), {0: 0, 1: 0, 2: -32767, 3: 0}, "Wireless Controller", say=lambda _: None)
    assert mapping.axes == {
        "vx": {"axis": 1, "sign": -1.0},
        "vy": {"axis": 0, "sign": -1.0},
        "vtheta": {"axis": 3, "sign": -1.0},
    }
    assert mapping.buttons == {"A": 0, "B": 1, "X": 3, "Y": 2, "BACK": 8, "START": 9}
    assert mapping.triggers["LT"]["axis"] == 2 and "RT" not in mapping.triggers

    # The written mapping is what GamepadInputSource then uses.
    path = tmp_path / "gamepad.json"
    path.write_text(json.dumps(mapping.to_json()))
    assert gp.load_mapping(path)
    src = gp.GamepadInputSource(button_moves={"A": "walk", "Y": "head"})
    src._handle_axis(1, -32767)  # stick forward
    src._handle_axis(3, -32767)  # right stick left
    src._handle_axis(2, 32767)   # L2: must not drive anything
    src._handle_button(2)        # triangle -> head
    state = src.read()
    assert state.velocity == {"vx": 1.0, "vy": 0.0, "vtheta": 1.0}
    assert state.active_moves == {"head"}
    lt = mapping.triggers["LT"]["threshold"]
    assert gp.trigger_pressed("LT", 32767) and not gp.trigger_pressed("LT", -32767) and lt > 0


def test_defaults_unchanged_without_mapping(gp):
    assert not gp.MAPPING_LOADED
    assert (gp._AXIS_LX, gp._AXIS_LY, gp._AXIS_RX) == (0, 1, 2)
    assert gp.XBOX_BUTTONS["A"] == 0 and gp.TRIGGER_AXES == {"LT": 4, "RT": 5}
    assert gp.trigger_pressed("RT", 100) and not gp.trigger_pressed("RT", -100)


def test_inverted_trigger(gp):
    gp.apply_mapping({"triggers": {"RT": {"axis": 5, "threshold": -16000, "pressed_high": False}}})
    assert gp.trigger_pressed("RT", -32767) and not gp.trigger_pressed("RT", 32767)


def test_sim_gamepad_drives_viewer_input(gp, tmp_path):
    pytest.importorskip("mujoco")
    from sim.mujoco_input import MuJoCoInputSource
    from sim.sim_gamepad import SimGamepadInputSource

    stop = tmp_path / "stop"
    target = MuJoCoInputSource(move_keys={"h": "head", "s": "squat", "v": "walk"}, stop_flag_path=str(stop))
    pad = SimGamepadInputSource(target)
    pad._handle_axis(1, -32767)                 # forward
    pad._handle_axis(0, -16000)                 # half left
    pad._handle_button(gp.XBOX_BUTTONS["A"])    # walk
    state = target.read()
    assert state.active_moves == {"walk"}
    assert state.velocity["vx"] == 1.0 and state.velocity["vy"] == pytest.approx(16000 / 32767)

    pad._handle_button(gp.XBOX_BUTTONS["START"])
    assert target.consume_reset()
    pad._on_disconnect()
    assert target.read().velocity == {"vx": 0.0, "vy": 0.0, "vtheta": 0.0}
    pad._handle_button(gp.XBOX_BUTTONS["B"])
    assert stop.exists()


def test_switch_pro_layout_is_picked_by_name(gp, tmp_path, monkeypatch):
    """8BitDo Ultimate 2C (Switch mode) shows up as a Pro Controller through hid-nintendo."""
    monkeypatch.setattr(gp, "gamepad_name", lambda path: "Pro Controller")
    stop = tmp_path / "stop"
    src = gp.GamepadInputSource(button_moves={"A": "walk", "X": "squat", "Y": "head"},
                                device_path="/dev/input/js0", stop_flag_path=str(stop))
    assert "Switch" in src._mapping
    src._handle_button(1)  # A (right face button)
    src._handle_button(3)  # Y (left face button)
    assert src.read().active_moves == {"walk", "head"}
    src._handle_button(0)  # B (bottom face button)
    assert stop.exists()
    assert gp.TRIGGER_BUTTONS == {"LT": 7, "RT": 8}

    # Another controller afterwards gets the Xbox defaults back.
    monkeypatch.setattr(gp, "gamepad_name", lambda path: "Xbox Wireless Controller")
    assert gp.select_mapping_for("/dev/input/js0") is None
    assert gp.XBOX_BUTTONS["A"] == 0 and gp.TRIGGER_BUTTONS == {}


def test_mapping_file_wins_over_builtin(gp, tmp_path, monkeypatch):
    path = tmp_path / "gamepad.json"
    path.write_text(json.dumps({"buttons": {"A": 5}}))
    assert gp.load_mapping(path)
    monkeypatch.setattr(gp, "gamepad_name", lambda p: "Pro Controller")
    assert gp.select_mapping_for("/dev/input/js0") == str(path)
    assert gp.XBOX_BUTTONS["A"] == 5


def test_wizard_accepts_trigger_buttons(gp):
    from gamepad_map import Event, run_wizard

    events = [Event("skip")] * 3 + [Event("button", 7, 1), Event("button", 7, 0), Event("button", 8, 1)]
    events += [Event("button", 7, 1), Event("button", 1, 1)] + [Event("skip")] * 5
    mapping = run_wizard(iter(events), {}, None, say=lambda _: None)
    assert mapping.triggers == {"LT": {"button": 7}, "RT": {"button": 8}}
    assert mapping.buttons == {"A": 1}  # ZL refused for A
    gp.apply_mapping(mapping.to_json())
    assert gp.TRIGGER_BUTTONS == {"LT": 7, "RT": 8}


def test_daemon_shutdown_with_zl_zr(gp, tmp_path, monkeypatch):
    import threading
    import time

    monkeypatch.setattr(gp, "gamepad_name", lambda path: "Pro Controller")
    import gamepad_daemon

    daemon = importlib.reload(gamepad_daemon)
    monkeypatch.setattr(daemon, "SHUTDOWN_HOLD_SECONDS", 0.2)
    fifo = tmp_path / "js0"
    os.mkfifo(fifo)

    def feed():
        with open(fifo, "wb", buffering=0) as f:
            for number in (7, 8):  # ZL, ZR held
                f.write(gp.JS_EVENT.pack(0, 1, gp.JS_EVENT_BUTTON, number))
            time.sleep(1.0)

    threading.Thread(target=feed, daemon=True).start()
    assert daemon.wait_for_action(str(fifo)) == "shutdown"
