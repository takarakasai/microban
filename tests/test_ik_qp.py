# SPDX-License-Identifier: GPL-3.0-or-later
"""The daqp_rs IK backend gives the same squat IK as placo's own QP solver.

Needs placo and the misa_qp wheel (skipped otherwise).
Run from the repository root: python -m pytest tests/test_ik_qp.py
"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

pytest.importorskip("placo")
pytest.importorskip("misa_qp")
pytest.importorskip("bmi088")

from moves.squat import SquatMove, _LOWER_JOINTS, _UPPER_JOINTS  # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")


def _move(backend: str) -> SquatMove:
    move = SquatMove(ik_backend=backend)
    move._model_path = os.path.join(ROOT, "src", "model", "urdf")
    move.preload()
    return move


def test_backend_selection(monkeypatch):
    from ik_qp import ik_backend_name

    monkeypatch.delenv("MICROBAN_IK_BACKEND", raising=False)
    assert ik_backend_name() == "placo"
    monkeypatch.setenv("MICROBAN_IK_BACKEND", "DAQP")
    assert ik_backend_name() == "daqp"
    with pytest.raises(ValueError):
        ik_backend_name("qpoases")


def test_daqp_matches_placo_along_a_squat():
    placo_move, daqp_move = _move("placo"), _move("daqp")
    names = _LOWER_JOINTS + _UPPER_JOINTS
    # Same start (50 initial IK iterations each)
    np.testing.assert_allclose(placo_move._start_target_angles, daqp_move._start_target_angles, atol=1e-8)
    worst = 0.0
    for k in range(300):
        t = k * 0.02
        for move in (placo_move, daqp_move):
            p_com = move._com_initial.copy()
            p_com[2] -= 0.02 * (1.0 - math.cos(2.0 * math.pi * 0.3 * t))
            move._com_task.target_world = p_com
            move._solve_ik()
            move._robot.update_kinematics()
        assert daqp_move._ik.exit == "optimal"
        worst = max(worst, max(abs(placo_move._robot.get_joint(n) - daqp_move._robot.get_joint(n)) for n in names))
    assert worst < 1e-7
    # Hot-started from the previous tick, about one active-set iteration per tick
    assert daqp_move._ik.hot
    assert daqp_move._ik.fallbacks == 0
