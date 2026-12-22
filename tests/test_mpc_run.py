# SPDX-License-Identifier: GPL-3.0-or-later
"""Hopping / running (src/mpc): hop schedule, contact-force MPC on its own
point-mass model, footstep MPC, and the controller tick.

Needs numpy and the misa_qp wheel (placo too for the controller test).
Run from the repository root: python -m pytest tests/test_mpc_run.py
"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

pytest.importorskip("misa_qp")

from mpc.centroidal_mpc import CentroidalMpc  # noqa: E402
from mpc.hop import HopSchedule  # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")
G = 9.81
MASS = 0.82
H = 0.135


def test_hop_schedule_is_periodic_and_lands_at_the_stance_height():
    hs = HopSchedule(MASS, H, stance_time=0.16, flight_time=0.06, start_time=0.6)
    assert hs.phase(0.3) == (True, None, -1)
    c, z0, vz0, _ = hs.reference(0.6)
    assert c and z0 == pytest.approx(H, abs=1e-6)
    # Lift-off and touchdown at the stance height, with opposite vertical speeds
    _, z_to, vz_to, _ = hs.reference(0.6 + 0.16 - 1e-9)
    assert z_to == pytest.approx(H, abs=2e-4)
    assert vz_to == pytest.approx(hs.vz0, abs=2e-2)
    assert hs.reference(0.6 + 0.19)[0] is False
    assert hs.reference(0.6 + 0.19)[3] == 0.0
    # Mean force over a period carries the weight
    ts = np.linspace(0.6, 0.6 + hs.period, 2001)[:-1]
    assert np.mean([hs.reference(t)[3] for t in ts]) == pytest.approx(MASS * G, rel=0.02)


def test_contact_force_mpc_hops_on_its_own_model():
    hs = HopSchedule(MASS, H)
    mpc = CentroidalMpc(MASS, w_pos=(0.0, 0.0, 1e4), w_vel=(0.0, 0.0, 10.0))
    p, v = np.array([0.0, 0.0, H]), np.zeros(3)
    z_min, z_max = H, H
    for i in range(int(2.0 / mpc.dt)):
        t = i * mpc.dt
        ts = t + mpc.dt * np.arange(mpc.N)
        ref_now = [hs.reference(x) for x in ts]
        ref_next = [hs.reference(x + mpc.dt) for x in ts]
        f = mpc.solve(p, v, [r[0] for r in ref_now],
                      np.array([[0, 0, r[1]] for r in ref_next]), np.array([[0, 0, r[2]] for r in ref_next]),
                      np.array([[0, 0, r[3]] for r in ref_now]))
        assert mpc.exit in ("optimal", "optimal_inexact")
        # Unilateral contact, no force in flight
        assert f[2] >= -1e-6
        if not ref_now[0][0]:
            assert abs(f[2]) < 1e-6
        p, v = mpc.step(p, v, f)
        if t > 1.0:
            z_min, z_max = min(z_min, p[2]), max(z_max, p[2])
    # Follows the hop: rises above the stance height in flight, dips in stance
    assert z_max > H + 0.002
    assert z_min < H - 0.5 * hs.dip
    assert z_max < H + 0.02 and z_min > H - 2 * hs.dip - 0.005


@pytest.mark.parametrize("gait", ["run", "hop"])
def test_controller_alternates_feet_and_stops(gait):
    pytest.importorskip("placo")
    from mpc.run_controller import RunController

    rc = RunController(gait=gait, model_path=os.path.join(ROOT, "src", "model", "urdf"))
    lifted = {1: 0.0, -1: 0.0}
    both_up = 0
    for i in range(int(2.0 / rc.dt)):
        if i == int(1.6 / rc.dt):
            rc.stop()
        targets = rc.tick(0.1)
        assert all(np.isfinite(v) for v in targets.values())
        assert rc.vmpc.exit in ("optimal", "optimal_inexact")
        assert rc.hmpc.exit in ("optimal", "optimal_inexact")
        zl, zr = rc.foot_pose(1, rc.t)[0][2], rc.foot_pose(-1, rc.t)[0][2]
        lifted[1] = max(lifted[1], zl)
        lifted[-1] = max(lifted[-1], zr)
        both_up += zl > 1e-4 and zr > 1e-4
        # The IK reaches the planned feet
        for task, foot in ((rc.wc.left, 1), (rc.wc.right, -1)):
            got = rc.wc.robot.get_T_world_frame(task.frame_name if hasattr(task, "frame_name") else
                                                ("left_foot" if foot > 0 else "right_foot"))[:3, 3]
            assert np.linalg.norm(got - task.T_world_frame[:3, 3]) < 2e-3
    assert lifted[1] > 0.01 and lifted[-1] > 0.01
    if gait == "hop":
        assert both_up > 0
    # Ends standing on both feet, side by side
    for _ in range(int(0.6 / rc.dt)):
        rc.tick(0.0)
    assert rc.standing
    pl, pr = rc.foot_pose(1, rc.t)[0], rc.foot_pose(-1, rc.t)[0]
    assert pl[2] == 0.0 and pr[2] == 0.0
    assert pl[1] - pr[1] == pytest.approx(rc.sep, abs=1e-6)
    assert abs(pl[0] - pr[0]) < 1e-6
    # Moved forward
    assert pl[0] > 0.02
