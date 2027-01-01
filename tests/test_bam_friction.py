"""The BAM servo model must subtract each joint's own friction from its load torque."""

import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("bam")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from constants import ID_TO_MOTOR, MOTOR_TO_ID, NEUTRAL_POSE  # noqa: E402
from sim.mujoco_controller import MuJoCoController  # noqa: E402


@pytest.mark.parametrize("scene", ["scene.xml", "scene_hd1910.xml"])
def test_load_torque_excludes_own_friction(scene, monkeypatch):
    sim = MuJoCoController(str(ROOT / "src/model/mjcf" / scene), headless=True)
    sim.reset()
    bam, model, data = sim._bam, sim._model, sim._data
    dofs = bam.dof_indexes
    seen = []
    compute_frictions = bam.model.compute_frictions

    def spy(motor_torque, external_torque, dtheta):
        rows = data.efc_type == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF.value
        friction = np.zeros(model.nv)
        np.add.at(friction, data.efc_id[rows], data.efc_force[rows])
        expected = data.qfrc_constraint[dofs] - data.qfrc_bias[dofs] - friction[dofs]
        seen.append((external_torque.copy(), expected, friction[dofs]))
        return compute_frictions(motor_torque, external_torque, dtheta)

    monkeypatch.setattr(bam.model, "compute_frictions", spy)
    ids = list(MOTOR_TO_ID.values())
    for tick in range(20):
        # Move every joint so that every joint has a friction force
        offset = 0.1 * np.sin(0.5 * tick)
        sim.sync_write_goal_position(ids, [NEUTRAL_POSE.get(ID_TO_MOTOR[i], 0.0) + offset for i in ids])

    external, expected, friction = (np.array(a) for a in zip(*seen))
    assert np.all(np.abs(friction).max(axis=0) > 1e-3)
    np.testing.assert_allclose(external, expected, atol=1e-12)
