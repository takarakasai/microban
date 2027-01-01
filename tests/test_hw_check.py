# SPDX-License-Identifier: GPL-3.0-or-later
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import hw_check as hw  # noqa: E402
from constants import HD1910_ZERO_OFFSET, MOTOR_TO_ID, NEUTRAL_POSE  # noqa: E402


def test_positive_motion_texts_match_the_model():
    """The direction described for each joint is the one of the MJCF model the policy uses."""
    mujoco = pytest.importorskip("mujoco")
    model = mujoco.MjModel.from_xml_path(str(ROOT / "src/model/mjcf/scene_hd1910.xml"))
    data = mujoco.MjData(model)

    def axis(name):
        data.qpos[:7] = (0, 0, 0, 1, 0, 0, 0)
        for n, a in NEUTRAL_POSE.items():
            data.qpos[model.joint(n).qposadr[0]] = a
        mujoco.mj_kinematics(model, data)
        return data.xaxis[model.joint(name).id]

    for name in MOTOR_TO_ID:
        kind = name.removeprefix("left_").removeprefix("right_")
        # all texts describe a positive turn about +x (roll), +y (pitch, knee, elbow) or +z
        expected = 0 if "roll" in kind else 2 if kind in ("hip_yaw", "head") else 1
        assert axis(name)[expected] > 0.9, name


def test_judge_motion():
    d = np.zeros(19)
    assert hw.judge_motion(d, 3) is None
    d[3] = 15; d[4] = 5
    assert hw.judge_motion(d, 3) == ("ok", 3)
    assert hw.judge_motion(-d, 3) == ("reversed", 3)
    assert hw.judge_motion(np.eye(19)[5] * 30, 3) == ("other", 5)


def test_judge_imu():
    forward = (np.array([0.05, 0.5, 0.0]), np.array([0.48, 0.05, -0.87]), 1, (0, 1))
    assert hw.judge_imu(*forward) == []
    assert len(hw.judge_imu(-forward[0], -forward[1], *forward[2:])) == 2


def test_imu_motion_signs():
    """Projected gravity expected by IMU_MOTIONS, from the code the walk itself uses."""
    from imu_reader import quat_apply_inverse

    for _, axis, expected in hw.IMU_MOTIONS[:2]:
        q = [np.cos(0.25), 0.0, 0.0, 0.0]; q[1 + axis] = np.sin(0.25)
        g = quat_apply_inverse(q, [0.0, 0.0, -1.0])
        assert hw.judge_imu(0.5 * np.eye(3)[axis], g, axis, expected) == []


class FakeServos:
    """Servos that reach their goal at once, behind RobotController's frame conversion."""
    def __init__(self):
        self.raw = {i: 0.3 for i in MOTOR_TO_ID.values()}
        self.torque, self.moves_while_enabling = False, 0.0

    def sync_write_torque_enable(self, ids, values): self.torque = values[0]
    def sync_write_response_level(self, ids, levels): pass
    def sync_write_pd(self, ids, kps, kds): pass
    def sync_read_present_position(self, ids): return [self.raw[i] for i in ids]
    def sync_read_present_current(self, ids): return [0.0] * len(ids)
    def sync_write_goal_position(self, ids, pos):
        if not self.torque:
            self.moves_while_enabling = max(abs(p - self.raw[i]) for i, p in zip(ids, pos))
        self.raw.update(zip(ids, pos))


@pytest.fixture
def servos(monkeypatch, tmp_path):
    import robot_controller

    class NoImu:
        def __init__(self, **_): pass
        def start(self): pass
        def stop(self): pass

    fake = FakeServos()
    monkeypatch.setattr(robot_controller, "ThreadedIMUReader", NoImu)
    monkeypatch.setattr(robot_controller, "make_servo_controller", lambda *_: fake)
    monkeypatch.setattr(hw, "PID_FILE", tmp_path / "pid")
    monkeypatch.setattr(hw.signal, "signal", lambda *_: None)
    return fake


def test_zero_offsets_make_the_corrected_pose_read_zero(servos, monkeypatch, capsys):
    from types import SimpleNamespace
    import robot_controller

    # the knee looks straight after +3 degrees
    answers = iter(["", "3", "", ""])
    monkeypatch.setattr("builtins.input", lambda *_: next(answers))
    seen = {}
    real = hw.corrected_offset
    monkeypatch.setattr(hw, "corrected_offset", lambda old, m: seen.setdefault("v", real(old, m)))
    hw.cmd_zero(SimpleNamespace(names=["left_knee"]))
    assert servos.moves_while_enabling == pytest.approx(0.0, abs=1e-9)
    assert servos.torque is False and not hw.PID_FILE.exists()
    assert '"left_knee": -0.0524' in capsys.readouterr().out
    monkeypatch.setitem(HD1910_ZERO_OFFSET, "left_knee", seen["v"])
    c = robot_controller.RobotController()
    assert c.sync_read_present_position([MOTOR_TO_ID["left_knee"]])[0] == pytest.approx(0.0, abs=1e-9)


def test_torque_goes_off_when_interrupted(servos):
    with pytest.raises(KeyboardInterrupt):
        with hw.robot() as c:
            hw.move_to(c, NEUTRAL_POSE, seconds=0.05, enable=True)
            assert servos.torque is True
            raise KeyboardInterrupt
    assert servos.torque is False and not hw.PID_FILE.exists()
