# Torque-controlled running study (simulation)

Rotation-aware running with flight phases, assuming the HD-1910 joints are
driven in current (torque) mode. Simulation only; the robot still uses
position mode.

## Why torque control

The point-mass run (docs/mpc_run.md) pitches backwards at push-off. A
single-rigid-body (SRB) MPC that plans trunk roll/pitch fixes that on its
own model, but on position servos with flat feet the trunk orientation is
set by the joint angles. The robot does not rotate by contact force the way
the SRB model assumes, so the plan cannot be tracked: it falls in 1-4 s.

## Structure

- `src/mpc/srb_mpc.py`: SRB MPC with state (CoM pos/vel, roll, pitch, rates)
  and inputs (contact force, sole moment). Condensed, 125 variables, solved
  with daqp_rs at 50 Hz. Footholds come from the RunMpc lateral plan plus
  a Raibert sagittal rule (`footsteps=hybrid`).
- `src/mpc/wbc.py`: whole-body inverse-dynamics QP (daqp_rs). The variables
  are joint accelerations and a 6D wrench per stance foot. The QP enforces
  floating-base dynamics, no foot slip, friction, CoP and torque limits.
  Tasks: CoM (planned force + PD), trunk orientation, swing foot, posture.
- `src/sim/torque_run_demo.py`: MuJoCo demo. Joint torques are applied after
  a command delay, then clipped by the HD-1910 electrical limits:
  kt 0.624 Nm/A, R 4.91 ohm, 3.25 A firmware limit, back-EMF at the given
  supply voltage. IMU delay is applied to the base orientation and rate
  that both the MPC and the WBC see.

```
PYTHONPATH=src uv run --group sim python src/sim/torque_run_demo.py --gait run \
  --param footsteps=hybrid --param raibert_gain=[0.1,0.12] --param com_height=0.145 \
  --param step_height=0.03 --param raibert_pos_gain=0.1 --param stance_time=0.12 \
  --param flight_time=0.06 --rate 50 --supply 8.4 --vx 0.25
```

## Results (6 s, 50 Hz WBC)

| supply | stance/flight | vx cmd | delays (IMU/cmd) | fell | travel | airborne | max tilt |
|---|---|---|---|---|---|---|---|
| 7.5 V | 0.12/0.06 | 0.15 | 0/6 ms | no | 0.40 m | 1.52 s | 6.4 deg |
| 7.5 V | 0.12/0.06 | 0.25 | 0/6 ms | no | 0.55 m | 1.32 s | 7.8 deg |
| 8.4 V | 0.12/0.06 | 0.25 | 0/6 ms | no | 0.65 m | 1.64 s | 5.8 deg |
| 8.4 V | 0.12/0.06 | 0.35 | 0/6 ms | 5.2 s | - | - | - |
| 8.4 V | 0.12/0.06 | 0.25 | 20/10 ms | 1.6 s | - | - | - |
| 12 V | 0.10/0.08 | 0.3 | 0/6 ms | no | 0.74 m | 2.26 s | 6.4 deg |
| 12 V | 0.10/0.08 | 0.3 | 20/6 ms | no | 0.77 m | 2.36 s | 8.2 deg |
| 12 V | 0.10/0.08 | 0.3 | 40/6 ms (rot gains 60,10) | no | 0.77 m | 2.30 s | 12 deg |
| 12 V | 0.10/0.08 | 0.3 | 80/6 ms | 1.8 s | - | - | - |
| 12 V | 0.10/0.08 | 0.3 | 0/10 ms | no | 0.74 m | 2.24 s | 6.1 deg |
| 12 V | 0.10/0.08 | 0.3 | 0/15 ms | 1.1 s | - | - | - |

Also at 12 V and vx 0.3, the robot did not fall with the WBC at 500, 200,
100 or 50 Hz, or with a 0.6 N forward / 0.4 N sideways push.

Findings:

- With torque control the trunk stays upright and the gait is a run with
  flight phases of 60-80 ms each.
- At 7.5-8.4 V the knees and ankles hit the current/back-EMF limits. Running
  works up to about 0.25 m/s commanded (≈0.1 m/s actual), but with no margin
  for sensor delay.
- At 12 V the robot follows 0.3 m/s and tolerates 40 ms IMU delay and
  10 ms command delay.
- The state used is the simulator's base position/velocity (an estimator
  is assumed); only the IMU orientation/rate is delayed.

## HD-1910 current mode

The FEETECH HLS memory table lists Operating Mode (address 33): 0 position,
1 speed, 2 constant current, 3 PWM. It also lists Target Current
(address 44, 6.5 mA units). The HD-1910 itself is sold for 4-8.4 V
(10 kg·cm at 6 V), so the 12 V results are outside its rating. Whether the
HD-1910 firmware actually accepts mode 2, and how fast the current
loop and bus round trip are, has not been tested on hardware.
