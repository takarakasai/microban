# QP hopping and running (flight phases): contact-force MPC + footstep MPC + IK (daqp_rs)

Follow-up of [mpc_walk.md](mpc_walk.md): gaits with a **flight phase** (both feet
off the ground), with every QP solved by **daqp_rs** (`misa_qp`). **Simulation only**
(HD-1910 MuJoCo model, same delays as `make sim`); nothing here is a move yet and
the default walk (ONNX policy) is unchanged.

```text
hop schedule ─► contact-force MPC (QP) ─► vertical force plan ─┐ ω²(t) = fz / (m z)
(stance/flight,  fz ≥ 0, friction cone, fz = 0 in flight       ▼
 force, height)                                footstep + ZMP MPC (QP) ─► CoM plan, footholds
                                                                │
IMU (slow, once per cycle) ─► CoM offset ──────────────────────►+─► whole-body IK (QP) ─► joint targets
                                                                      (feet, CoM 2 ticks ahead)
                                                                      + sag compensation × fz / mg
```

| Part | File | What it does |
| --- | --- | --- |
| Hop schedule | `mpc/hop.py` | Stance 0.16 s / flight 0.06 s, repeated. Vertical reference in closed form: stance force F(1 − cos 2πt/Ts) whose impulse carries the weight and turns the landing speed into the same take-off speed. |
| Contact-force MPC | `mpc/centroidal_mpc.py` | Point mass, force input, 0.5 s horizon (25 × 20 ms), 75 variables. Unilateral force with a friction pyramid in stance, **zero force in flight**. |
| Footstep MPC | `mpc/run_mpc.py` | Horizontal pendulum with the time-varying ω² from the planned force (exact cosh/sinh steps, free flight when ω² = 0). Variables: ZMP per step **and the footholds of the stances to come**; soft ZMP boxes per foot, lateral spacing limits between alternating feet. |
| Controller | `mpc/run_controller.py` | Gaits `run` (alternating single-foot stances) and `hop` (both feet). Speed command with an acceleration limit, stop (land on both feet and stand), swing-foot trajectories, IK, slow IMU feedback. |
| Demo | `sim/mpc_run_demo.py` | Headless MuJoCo run: falls, flight time, clearance, drift, solve times, video. |

## Running it

```sh
PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --gait run --video run.mp4
PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --gait run --vx 0.1 --kp 64
PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --gait hop --no-feedback
python -m pytest tests/test_mpc_run.py
```

`--kp` sets the servo P gain (HD-1910 firmware units, factory 32); the sag
compensation is scaled by 32 / kp. `--push T FX FY`, `--delay-gyro/--delay-quat`
and `--param NAME=VALUE` (any `RunController` argument) as in the walking demo.

## Results: factory gain (Kp 32) vs Kp 64

6 s runs (0.6 s standing start, then the gait; speed ramp 0.1 m/s²), each under 6
conditions: nominal, IMU delays 40/60 ms and 80/100 ms, a 0.1 s push of 0.6 N
forward / 0.6 N backward / 0.4 N sideways at 2 s. Medians over the runs that did not
fall. Airborne = no contact with the floor, sampled at 50 Hz. Planned travel at
0.1 m/s ≈ 0.49 m.

| Gait | Kp | Did not fall | Airborne (of 5.4 s) | Flight (median) | Foot clearance | Travel x | Max tilt |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Hop in place | 32 | 6/6 | 1.17 s | 40 ms | 11 mm | −0.10 m | 10° |
| Hop in place | 64 | 4/6 | 2.03 s | 80 ms | 21 mm | −0.32 m | 21° |
| Run in place | 32 | 6/6 | 0.73 s | 20 ms | 18 mm | +0.10 m | 20° |
| Run in place | 64 | 6/6 | 1.44 s | 40 ms | 23 mm | −0.23 m | 19° |
| Run 0.05 m/s | 32 | 6/6 | 0.80 s | 20 ms | 16 mm | +0.12 m | 15° |
| Run 0.05 m/s | 64 | 6/6 | 1.29 s | 20 ms | 19 mm | −0.06 m | 14° |
| Run 0.1 m/s | 32 | 6/6 | 1.10 s | 20 ms | 16 mm | +0.24 m | 15° |
| Run 0.1 m/s | 64 | 5/6 | 1.78 s | 80 ms | 19 mm | −0.08 m | 14° |
| Run 0.15 m/s | 32 | 3/6 (fall 4.9–5.3 s) | 1.26 s | 40 ms | 16 mm | +0.27 m | 16° |
| Run 0.15 m/s | 64 | 6/6 | 1.73 s | 60 ms | 19 mm | +0.07 m | 14° |

These two tables were measured after the servo friction fix of 2026-12-27 (each joint's
load-dependent friction used another joint's friction force before); the other numbers
on this page are from before it.

Without the IMU feedback (`--no-feedback`):

| Gait | Kp | Did not fall | Airborne | Travel x |
| --- | --- | --- | --- | --- |
| Run in place | 32 | 6/6 | 0.51 s | +0.03 m |
| Run in place | 64 | 6/6 | 1.56 s | −0.36 m |
| Run 0.1 m/s | 32 | 6/6 | 0.32 s | +0.09 m |
| Run 0.1 m/s | 64 | 6/6 | 1.12 s | −0.15 m |

- **Kp 32** runs forward up to about 0.1 m/s, at about half the commanded speed; the flights
  are short (one 20 ms tick, sometimes two). At 0.15 m/s half of the runs fall.
- **Kp 64** flies longer (up to twice), but does not follow the speed command: it
  drifts backward 0.06–0.3 m in 5 s, also when asked to run forward at 0.05–0.1 m/s.
- The slow IMU feedback increases the airborne time at Kp 32 (1.4 to 3.4 times) and
  reduces the backward drift at Kp 64 by a third to a half.
- Solve times on a PC (one core): contact-force MPC + footstep MPC 0.6–1.0 ms,
  IK 0.2 ms, whole tick 1.2–1.9 ms (p50). On the Pi Zero 2W expect several times
  more, close to the 20 ms budget: not measured yet.

## What made the difference

- **Commands 2 ticks ahead** (`lead_ticks`): the CoM and feet targets are the plan
  40 ms ahead, for the servo lag.
- **Sag compensation scaled by the planned force** (`compliance` × fz / mg, on the
  stance leg): in flight the legs are not loaded.
- **Delayed horizontal swing** (`swing_delay` = 80 ms): the robot lifts off later than
  planned, and a foot moved forward while still on the ground pushes the body
  backward. Without it the two-footed hop goes backward when asked to go forward
  (−0.26 m at 0.1 m/s).
- **Acceleration limit** on the speed command (0.1 m/s²): a speed step falls within
  four steps.
- **Slow IMU feedback**: the mean trunk pitch/roll over each hop cycle moves the CoM
  target relative to the feet (integral gain 0.02, leak 0.1 per cycle).

## Feedback that did not work

Each was tried at both gains, and each made the robot fall more often:

| Feedback | Result |
| --- | --- |
| Fast IMU feedback (ankle gyro damping, tilt → CoM / trunk) | Falls: the IMU delay (60–80 ms) is 30–40 % of the 0.22 s cycle. |
| Capture step: encoder DCM error shifts the next foothold (as in walking) | Falls at gains 0.3–1.0, sideways worst. |
| Re-anchoring the plan on the measured CoM once per stance | Falls within 1–3 s (as in walking). |
| Speed reference corrected by the stance velocity from the encoders | Wrong sign: the stance velocity says "too fast" while the robot drifts backward (the drift happens at landing); with either sign it falls. |

Why: within a 0.16 s stance at 50 Hz the encoder CoM velocity does not correlate with
the true one (correlation 0.2–0.35, or negative with the IMU tilt left out), and the
encoder CoM position is off by 8–13 mm rms, as large as the signal. Only averages over
a whole cycle are usable at this rate.

## Open points

- Backward drift at Kp 64, and speed tracking at Kp 32 (about half the command).
- The two-footed hop does not go forward: at 0.1 m/s it goes backward (−0.26 m without
  the swing delay, −0.17 m with 40 ms) or falls (80 ms).
- 100 Hz control (sim only, same delays in seconds; one run per case, before the swing
  delay) gave about the same results, so the control rate alone does not seem to be the
  limit.
- Real robot: Kp 64 needs a current/heat check; Pi timing not measured.
