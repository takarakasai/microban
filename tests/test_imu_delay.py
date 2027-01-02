# SPDX-License-Identifier: GPL-3.0-or-later
"""The IMU delay measurement recovers the delays injected in a simulated hanging robot."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("bam")

import imu_delay  # noqa: E402


def hanging_model(string=0.25, spread=0.03, damping=2e-4):
    """The HD-1910 scene with the trunk hanging from two strings (front to back: one plane)."""
    spec = mujoco.MjSpec.from_file(str(ROOT / "src/model/mjcf/scene_hd1910.xml"))
    trunk = spec.body("trunk")
    for side, y in (("l", spread), ("r", -spread)):
        # above the centre of mass of the neutral pose, at the height of the shoulders
        trunk.add_site(name=f"hook_{side}", pos=[0.008, y, 0.10])
        spec.worldbody.add_site(name=f"anchor_{side}", pos=[0.008, y, 0.60 + 0.10 + string])
        rope = spec.add_tendon(name=f"rope_{side}", limited=True, range=[0, string])
        rope.wrap_site(f"anchor_{side}"); rope.wrap_site(f"hook_{side}")
    model = spec.compile()
    model.dof_damping[:6] = damping  # air drag
    return model


def simulate(monkeypatch, gyro_ticks, quat_ticks, noise=True, **hang):
    from constants import MOTOR_TO_ID, NEUTRAL_POSE
    from sim.mujoco_controller import MuJoCoController

    model = hanging_model(**hang)
    monkeypatch.setattr(mujoco.MjModel, "from_xml_path", lambda _path: model)
    c = MuJoCoController("", delay_act_steps=2, delay_vel_ticks=1,
                         delay_gyro_ticks=gyro_ticks, delay_quat_ticks=quat_ticks, headless=True)
    c._data.qpos[2] = 0.60
    ids, neutral = list(MOTOR_TO_ID.values()), list(NEUTRAL_POSE.values())
    for _ in range(200):
        c.sync_write_goal_position(ids, neutral)
    log = imu_delay.run(c, clock=lambda: c._data.time, sleep=lambda _s: None)
    if noise:
        rng = np.random.default_rng(0)
        log["gyro_y"] += rng.normal(0, 0.05, len(log["t"]))
        log["pitch"] += rng.normal(0, 0.005, len(log["t"]))
    return log


@pytest.mark.parametrize("gyro_ticks,quat_ticks", [(0, 0), (3, 4), (5, 6)])
def test_recovers_injected_delay(monkeypatch, gyro_ticks, quat_ticks):
    r = imu_delay.analyze(simulate(monkeypatch, gyro_ticks, quat_ticks))
    assert r["problems"] == []
    assert r["gyro"]["delay"] == pytest.approx(gyro_ticks * 0.02, abs=0.008)
    assert r["quat"]["delay"] == pytest.approx(quat_ticks * 0.02, abs=0.008)
    assert ("歩行の試行に進めます" in imu_delay.report(r)) == (quat_ticks <= 4)
    assert r["velocity"]["delay"] == pytest.approx(0.02, abs=0.005)
