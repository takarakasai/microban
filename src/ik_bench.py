# SPDX-License-Identifier: GPL-3.0-or-later
"""Squat IK timing on the robot's computer, without motors.

Runs the squat move's IK (placo tasks, then placo's own QP or daqp_rs) at a fixed
rate, sleeping between ticks like the control loop does, and prints the step time
per backend (IK build + QP + forward kinematics). Nothing is sent to the motors.

Usage (on the Raspberry Pi, after `make sync`):
    PYTHONPATH=src .venv/bin/python src/ik_bench.py --seconds 30
The daqp backend needs the misa_qp wheel installed in the venv (see docs/ik_backend.md).
"""

import argparse
import json
import math
import time

import numpy as np

from moves.squat import SquatMove


def run(backend: str, seconds: float, hz: float, sleep: bool) -> dict:
    move = SquatMove(ik_backend=backend)
    move.preload()
    dt = 1.0 / hz
    step_ns, qp_ns, iters = [], [], []
    period_ns = []
    last = None
    for k in range(int(seconds * hz)):
        start = time.perf_counter()
        if last is not None:
            period_ns.append((start - last) * 1e9)
        last = start
        t = k * dt
        p_com = move._com_initial.copy()
        p_com[2] -= move.amplitude * (1.0 - math.cos(2.0 * math.pi * move.frequency * t))
        move._com_task.target_world = p_com
        t0 = time.perf_counter_ns()
        move._solve_ik()
        move._robot.update_kinematics()
        step_ns.append(time.perf_counter_ns() - t0)
        if move._ik is not None:
            qp_ns.append(move._ik.qp_ns)
            iters.append(move._ik.iterations)
        if sleep:
            rest = dt - (time.perf_counter() - start)
            if rest > 0:
                time.sleep(rest)

    def st(ns):
        if not ns:
            return None
        a = np.asarray(ns, dtype=float) / 1e3
        return {"p50": float(np.median(a)), "p99": float(np.percentile(a, 99)), "max": float(a.max())}

    return {
        "backend": backend,
        "sleep": sleep,
        "ticks": len(step_ns),
        "step_us": st(step_ns),
        "qp_us": st(qp_ns),
        "iterations_mean": float(np.mean(iters)) if iters else None,
        "fallbacks": 0 if move._ik is None else move._ik.fallbacks,
        "period_us": st(period_ns),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--backends", nargs="+", default=["placo", "daqp"], choices=["placo", "daqp"])
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--hz", type=float, default=50.0)
    parser.add_argument("--no-sleep", action="store_true", help="Back-to-back ticks (hot caches)")
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    results = [run(b, args.seconds, args.hz, not args.no_sleep) for b in args.backends]
    print(json.dumps(results, indent=2))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(results, f, indent=2)


if __name__ == "__main__":
    main()
