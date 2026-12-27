# QP walking: CoM MPC + whole-body IK (daqp_rs), with feedback

`src/mpc/` is a model-based walking controller whose two QPs are solved every
tick by **daqp_rs** (the Rust DAQP of [misa-qp](https://github.com/takarakasai/misa-qp),
Python package `misa_qp`). It is an extra move (`mpc_walk`); the default walk
(ONNX policy) is unchanged. **Simulation only so far** (HD-1910 MuJoCo model).

```text
velocity cmd ─► gait planner ─► CoM MPC (QP, daqp_rs) ─► whole-body IK (QP, daqp_rs) ─► joint targets
                    ▲   footsteps            planned CoM            + tau/K sag compensation
                    │                                               + ankle gyro damping
   IMU + encoders ──┴─ CoM / DCM estimate ─► footstep shift (capture step)
```

| Part | File | What it does |
| --- | --- | --- |
| Gait planner | `mpc/gait.py` | Footsteps from (vx, vy, wz), single/double support timeline, support boxes for the ZMP, swing-foot trajectories, stop-and-stand. |
| CoM MPC | `mpc/lipm_mpc.py` | Cart-table model, jerk input, 1 s horizon (50 × 20 ms). One QP, 100 variables, 100 soft box rows (rotated boxes couple x and y when turning). Hot-started each tick. |
| Whole-body IK | `mpc/walk_controller.py` + `ik_qp.py` | placo tasks (feet hard, CoM, trunk, posture), QP solved by daqp_rs (`DaqpKinematics`). |
| Feedback | `mpc/walk_controller.py` | CoM estimate from the joint encoders (stance foot flat) plus the IMU tilt the joints do not explain; DCM error moves the swinging foot's footstep (`step_fb`); stance ankles damp the gyro roll/pitch rate (`ankle_kd`). |
| Move | `moves/mpc_walk.py` | Scheduler move: blend to the start pose, walk with the velocity command, on stop finish the steps, stand, blend back. |

## Running it

```sh
make sim                        # then press M in the viewer (arrows: velocity)
PYTHONPATH=src uv run --group sim src/sim/mpc_walk_demo.py --video walk.mp4   # scripted run
PYTHONPATH=src uv run --group sim src/sim/mpc_walk_demo.py --open-loop        # no feedback
python -m pytest tests/test_mpc_walk.py
```

`mpc_walk_demo.py` uses the same sensor/actuation delays as `make sim`
(gyro 60 ms, orientation 80 ms) and can add a push (`--push T FX FY`), a trunk CoM
error (`--trunk-com-offset`), another servo gain (`--kp`), or any controller argument
(`--param 'step_fb=(0.5,0.5)'`).

## Why feedback is needed, and which kind works

With the HD-1910 at its factory gain the servos are soft (about 6 Nm/rad in the BAM
model) and lag their targets, so open loop the robot rocks about ±10° sideways and
falls at 0.15 m/s. What was tried (MuJoCo, make-sim delays):

- **Measured state into the MPC** (replace or blend the planned CoM with the estimate),
  also with a second-order servo-lag model in the MPC: falls within one step at any
  gain. With position servos the commanded CoM must lead the actual one; resetting the
  plan to the lagging measurement removes that lead.
- **CoM error into the IK target**, **trunk-orientation (hip) feedback**: no better.
- **Ankle damping on the gyro + footstep shift from the DCM error**: works. These act
  through the contacts (where the ZMP and the next foothold go) instead of fighting
  the servo lag, and the footstep correction is slow enough for the delayed IMU.

Defaults: CoM height 0.14 m, step 0.28 s (double support 0.04 s), foot lift 15 mm,
ZMP reference 20 mm inward of the foot centre (less sway), sag compensation 1/8 rad/Nm,
`ankle_kd=(0.05, 0.03)`, `step_fb=(0.3, 0.3)`.

## Open points before the robot

- The IMU latency of the real robot sets how much feedback is possible; the sim assumes
  60/80 ms, and the walk depends on it: with small random pushes the scripted walk
  survives 24/24 runs at 60/80 ms and 23/24 at 20/40 ms (gyro/orientation), but only 1/24
  without any IMU delay. Retune the feedback once the real latency is known.
- Compute: one tick is ~1.2 ms on a PC (MPC 0.24 ms, IK 0.17 ms, the rest is Python /
  numpy). On the Raspberry Pi Zero 2W expect roughly 10x: to be measured.
- `walk.onnx`-style low gains (KP_RL) are not used: the move keeps the default gain.
