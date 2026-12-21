# Squat IK QP backend (placo / daqp_rs)

The squat move solves an IK QP every tick with placo. placo builds and solves that
QP itself (eiquadprog). `src/ik_qp.py` can instead rebuild the same QP from the placo
tasks and solve it with **daqp_rs**, the Rust DAQP port of
[misa-qp](https://github.com/takarakasai/misa-qp), through its Python bindings.

```text
min_dq  Σ_soft w‖A dq − b‖² + 1e-8‖dq‖²
s.t.    A dq = b                          hard tasks (feet)
        q_min − q ≤ dq ≤ q_max − q        joint limits (soft rows, exact L1 penalty)
```

- **Same result as placo**: same tasks and weights, same regularisation. Joint
  angles agree to 1e-10 rad along a squat (`tests/test_ik_qp.py`).
- **Soft constraints**: the joint limits are soft rows with a large L1 weight. They
  hold whenever they can, and a hard foot task that pushes against a limit cannot make
  the QP infeasible.
- **Warm start**: one solver object per move, so each tick starts from the previous
  tick's active set (about 1 iteration per tick).
- **Fallback**: if daqp_rs returns no solution, that tick is solved by placo.

## Selecting the backend

```sh
MICROBAN_IK_BACKEND=daqp   # default: placo
MICROBAN_IK_LOG=/tmp/ik.json   # optional: per-tick squat step times, written when the squat stops
```

`SquatMove(ik_backend="daqp")` sets it in code.

## Installing misa_qp

The backend is optional and only imported when `daqp` is selected. Install the wheel
into the venv:

```sh
# On a PC (x86_64), from a misa-qp checkout:
pip install maturin && cd misa-qp/python && maturin develop --release
# For the Raspberry Pi (64-bit OS), cross-built on a PC:
pip install maturin ziglang && rustup target add aarch64-unknown-linux-gnu
maturin build --release --target aarch64-unknown-linux-gnu --zig -o dist
scp dist/misa_qp-*-manylinux*_aarch64.whl microban:
ssh microban 'cd microban && uv pip install --python .venv/bin/python ~/misa_qp-*.whl'
```

Note: `make setup` runs `uv sync --frozen`, which removes packages that are not in the
lock file. Install the wheel again after it.

## Measuring

- `src/sim/ik_loop_bench.py` (PC, MuJoCo, headless): runs the real Scheduler at
  50 Hz, sleeping between ticks like on the robot, with the squat on. It reports the squat
  step time, the QP time, the control period and its jitter, and trunk height and tilt
  (did the robot fall?).
  `PYTHONPATH=src uv run --group sim src/sim/ik_loop_bench.py --seconds 60`
- `src/ik_bench.py` (on the robot, no motors needed): the squat IK alone at 50 Hz.
  `PYTHONPATH=src .venv/bin/python src/ik_bench.py --seconds 30` (`--no-sleep` for
  back-to-back ticks).

## Results (PC, x86_64, 2026-12-21)

Closed loop in MuJoCo (`ik_loop_bench.py`, 60 s, 2 runs, ~2900 squat ticks each):

| backend | squat step p50 / p99 [µs] | QP alone p50 / p99 [µs] | period std [µs] | ticks > 22 ms | fell |
|---|---|---|---|---|---|
| placo (eiquadprog) | 187–188 / 407–422 | – | 204–330 | 10–18 | no |
| daqp_rs | 300–342 / 718–823 | 38–45 / 101–144 | 158–235 | 6–9 | no |

Both backends give identical trunk height (min 0.118 m) and tilt (max 12.45°), and
daqp_rs ended `optimal` on every tick (at most 2 iterations, always hot-started).
The control period jitter comes from the sleep and the simulator, not from the IK:
the IK takes about 1–2 % of the 20 ms period with either backend.

IK alone (`ik_bench.py`, 20 s):

| backend | step p50 / p99, sleeping 50 Hz [µs] | step p50 / p99, back-to-back [µs] |
|---|---|---|
| placo | 158 / 350 | 27 / 70 |
| daqp_rs (QP alone) | 339 / 837 (43 / 107) | 59 / 244 (10 / 38) |

- In a real 50 Hz loop each tick is **5–6x slower than back-to-back**, because caches
  and the CPU clock go cold during the sleep. Microbenchmarks without sleeping
  understate the time per tick.
- With daqp_rs the squat step is slower than with placo. The QP itself is short
  (10 µs hot); most of the time goes to fetching the task matrices from placo and
  assembling the QP in numpy (about 50 µs). placo does that assembly in C++.
  To gain speed, the QP assembly also has to move out of Python.

Robot (Raspberry Pi Zero 2W) numbers: not measured yet. Run `src/ik_bench.py` there.
