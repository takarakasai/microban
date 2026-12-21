# SPDX-License-Identifier: GPL-3.0-or-later
"""Closed-loop IK benchmark in MuJoCo — never deployed to the robot.

Runs the real Scheduler (50 Hz, sleep-paced like on the robot) on the headless
MuJoCo model with the squat move switched on, once per IK backend, and reports:

- the squat step time (IK build + QP solve + forward kinematics), per tick
- the QP time inside it (daqp backend) and its iterations / hot starts
- the control period (tick start to tick start) and its jitter, overruns
- stability: trunk height and tilt over the run, and whether the robot fell

That both backends give the same IK solution for the same state is checked by
tests/test_ik_qp.py (the closed loops here see slightly different tick times).

Usage:
    PYTHONPATH=src uv run --group sim src/sim/ik_loop_bench.py --seconds 30
    PYTHONPATH=src uv run --group sim src/sim/ik_loop_bench.py --backends daqp --no-realtime
"""

import argparse
import json
import math
import os
import tempfile
import time

import numpy as np

from constants import SERVO_MODEL
from input.input_source import InputSource, UserInput
from moves.squat import SquatMove
from scheduler import Scheduler
from sim.mujoco_controller import MuJoCoController


class ScriptedInput(InputSource):
    """Squat on from tick `start_tick` until the run is stopped."""

    def __init__(self, start_tick: int) -> None:
        self.start_tick = start_tick
        self.ticks = 0

    def read(self) -> UserInput:
        self.ticks += 1
        return UserInput(active_moves={"squat"} if self.ticks > self.start_tick else set())


def stats_us(ns: list[int]) -> dict:
    if not ns:
        return {}
    a = np.asarray(ns, dtype=float) / 1e3
    return {
        "n": int(a.size),
        "mean": float(a.mean()),
        "p50": float(np.median(a)),
        "p99": float(np.percentile(a, 99)),
        "max": float(a.max()),
        "std": float(a.std()),
    }


def run(backend: str, seconds: float, hz: float, realtime: bool) -> dict:
    stop_path = os.path.join(tempfile.gettempdir(), f"ik_loop_bench_{os.getpid()}.stop")
    controller = MuJoCoController(
        mjcf_path="src/model/mjcf/scene_hd1910.xml" if SERVO_MODEL == "hd1910" else "src/model/mjcf/scene.xml",
        stop_flag_path=stop_path,
        delay_act_steps=2,
        delay_vel_ticks=1,
        delay_gyro_ticks=3,
        delay_quat_ticks=4,
        headless=True,
    )
    # bam's MujocoController runs mj_setConst, which puts qpos back to qpos0 (trunk on
    # the floor): start from the standing pose again.
    controller.reset()
    squat = SquatMove(ik_backend=backend)
    squat._model_path = "src/model/urdf"
    squat.preload()
    start_tick = int(0.5 * hz)
    scheduler = Scheduler(
        frequency_hz=hz,
        controller=controller,
        stop_flag_path=stop_path,
        input_source=ScriptedInput(start_tick),
        moves={"squat": squat},
    )

    n_ticks = int(seconds * hz)
    tick_starts: list[int] = []
    step_ns: list[int] = []
    qp_ns: list[int] = []
    iters: list[int] = []
    hot: list[bool] = []
    trunk_z: list[float] = []
    tilt_deg: list[float] = []
    exits: dict[str, int] = {}

    data = controller._data
    read_state = scheduler.observer.read_state

    def timed_read_state(dt):
        tick_starts.append(time.perf_counter_ns())
        z = float(data.qpos[2])
        w, x, y, zq = data.qpos[3:7]
        # Angle between the trunk z axis and the world z axis
        cz = 1.0 - 2.0 * (x * x + y * y)
        trunk_z.append(z)
        tilt_deg.append(math.degrees(math.acos(max(-1.0, min(1.0, cz)))))
        if len(tick_starts) >= n_ticks:
            open(stop_path, "w").write("stop\n")
        return read_state(dt)

    scheduler.observer.read_state = timed_read_state

    step = squat.step

    def timed_step(obs, command):
        t0 = time.perf_counter_ns()
        step(obs, command)
        step_ns.append(time.perf_counter_ns() - t0)
        ik = squat._ik
        if ik is not None:
            qp_ns.append(ik.qp_ns)
            iters.append(ik.iterations)
            hot.append(ik.hot)
            exits[ik.exit] = exits.get(ik.exit, 0) + 1

    squat.step = timed_step

    if not realtime:
        # As fast as possible: no sleeping between ticks (compute-only timing)
        import scheduler as scheduler_module

        real_sleep = scheduler_module.time.sleep
        scheduler_module.time.sleep = lambda s: None
    try:
        scheduler.run()
    finally:
        if not realtime:
            scheduler_module.time.sleep = real_sleep

    periods = np.diff(np.asarray(tick_starts, dtype=float))
    dt_ns = 1e9 / hz
    result = {
        "backend": backend,
        "hz": hz,
        "realtime": realtime,
        "ticks": len(tick_starts),
        "squat_ticks": len(step_ns),
        "step_us": stats_us(step_ns),
        "qp_us": stats_us(qp_ns),
        "iterations_mean": float(np.mean(iters)) if iters else None,
        "iterations_max": int(max(iters)) if iters else None,
        "hot_ratio": float(np.mean(hot)) if hot else None,
        "exits": exits,
        "fallbacks": 0 if squat._ik is None else squat._ik.fallbacks,
        "period_us": stats_us(periods.tolist()),
        "period_abs_err_p99_us": float(np.percentile(np.abs(periods - dt_ns), 99) / 1e3) if realtime else None,
        "overruns": int(np.sum(periods > 1.1 * dt_ns)) if realtime else None,
        "trunk_z_min": float(min(trunk_z)),
        "trunk_z_max": float(max(trunk_z)),
        "tilt_deg_max": float(max(tilt_deg)),
        "fell": bool(min(trunk_z) < 0.08 or max(tilt_deg) > 30.0),
    }
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--backends", nargs="+", default=["placo", "daqp"], choices=["placo", "daqp"])
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--hz", type=float, default=50.0)
    parser.add_argument("--no-realtime", action="store_true", help="Do not sleep between ticks")
    parser.add_argument("--out", default=None, help="Write the results as JSON here")
    args = parser.parse_args()

    results = [run(b, args.seconds, args.hz, not args.no_realtime) for b in args.backends]
    report = {"servo_model": SERVO_MODEL, "results": results}
    print(json.dumps(report, indent=2))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(report, f, indent=2)


if __name__ == "__main__":
    main()
