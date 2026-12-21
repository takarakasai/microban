# SPDX-License-Identifier: GPL-3.0-or-later
"""QP walking (src/mpc): gait timeline, CoM MPC on the ideal cart-table model,
and the whole-body controller tick.

Needs numpy and the misa_qp wheel (placo too for the controller test).
Run from the repository root: python -m pytest tests/test_mpc_walk.py
"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

pytest.importorskip("misa_qp")

from mpc.gait import GaitPlanner  # noqa: E402
from mpc.lipm_mpc import LipmMpc  # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")
SEP = 0.093


def _local(z, center, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    d = z - center
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])


def _walk(script, seconds, stop_at=None):
    """Closed loop of the MPC on its own model; returns the max ZMP box violation."""
    gait = GaitPlanner(np.array([0.0, SEP / 2, 0.0]), np.array([0.0, -SEP / 2, 0.0]), foot_sep=SEP, zmp_inset=0.02)
    mpc = LipmMpc(0.14)
    sx, sy = np.zeros(3), np.zeros(3)
    worst = 0.0
    for i in range(int(seconds / mpc.dt)):
        t = i * mpc.dt
        if stop_at is not None and t >= stop_at:
            gait.stop_requested = True
        gait.update(t, script(t))
        times = t + mpc.dt * np.arange(1, mpc.N + 1)
        center, yaw, half, ref = gait.support_boxes(times, return_ref=True)
        ux, uy = mpc.solve(sx, sy, center, yaw, half, ref=ref)
        assert mpc.exit in ("optimal", "optimal_inexact")
        sx, sy = mpc.step(sx, ux), mpc.step(sy, uy)
        k = 0.14 / 9.81
        z = np.array([sx[0] - k * sx[2], sy[0] - k * sy[2]])
        worst = max(worst, float(np.max(np.abs(_local(z, center[0], yaw[0])) - half[0])))
    return gait, sx, sy, worst


def test_zmp_stays_in_support_forward_side_turn():
    def script(t):
        if t < 4:
            return (0.15, 0.0, 0.0)
        if t < 6:
            return (0.0, 0.08, 0.0)
        return (0.08, 0.0, 0.6)

    gait, sx, sy, worst = _walk(script, 8.0)
    assert worst < 1e-4
    assert sx[0] > 0.4                      # walked forward
    assert gait.feet["left"][2] > 0.5       # and turned


def test_stop_ends_standing_between_the_feet():
    gait, sx, sy, worst = _walk(lambda t: (0.1, 0.0, 0.0), 5.0, stop_at=2.0)
    assert worst < 1e-4
    assert gait.standing
    mid = 0.5 * (gait.feet["left"][:2] + gait.feet["right"][:2])
    assert np.linalg.norm(np.array([sx[0], sy[0]]) - mid) < 0.01
    assert abs(np.linalg.norm(gait.feet["left"][:2] - gait.feet["right"][:2]) - SEP) < 1e-6


def test_footstep_feedback_never_crosses_the_feet():
    gait = GaitPlanner(np.array([0.0, SEP / 2, 0.0]), np.array([0.0, -SEP / 2, 0.0]), foot_sep=SEP)
    gait.update(gait.t_start + 0.01, (0.0, 0.0, 0.0))
    st = gait.current
    assert st.swing == "right"
    # Push the right foot toward the left one: refused; outward: accepted (clamped)
    assert gait.adjust_current(gait.t_start + 0.01, (0.01, 0.05))
    assert st.target[1] == pytest.approx(-SEP / 2)
    assert st.target[0] == pytest.approx(0.01)
    gait.adjust_current(gait.t_start + 0.01, (0.0, -0.05))
    assert st.target[1] == pytest.approx(-SEP / 2 - 0.03)


def test_controller_tick_tracks_the_feet():
    pytest.importorskip("placo")
    pytest.importorskip("bmi088")
    from mpc.walk_controller import JOINTS, WalkController

    wc = WalkController(model_path=os.path.join(ROOT, "src", "model", "urdf"))
    for _ in range(int(2.0 / wc.dt)):
        targets = wc.tick((0.1, 0.0, 0.0))
    assert set(targets) == set(JOINTS)
    assert all(np.isfinite(list(targets.values())))
    feet = wc.gait.foot_poses(wc.t, wc.step_height)
    for side in ("left", "right"):
        p = wc.robot.get_T_world_frame(side + "_foot")[:3, 3]
        assert np.linalg.norm(p - feet[side][0][:3]) < 2e-3
    com = wc.robot.com_world()
    assert np.linalg.norm(com[:2] - np.array([wc.sx[0], wc.sy[0]])) < 5e-3
    assert wc.ik.fallbacks == 0
