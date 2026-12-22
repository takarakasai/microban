# SPDX-License-Identifier: GPL-3.0-or-later
"""Hopping / running with flight phases in MuJoCo (contact-force MPC + footstep
MPC + whole-body IK, all on daqp_rs) — never deployed to the robot.

Drives the headless HD-1910 MuJoCo model (BAM actuator model, same delays as
make sim: actuation 2 steps, velocity 1 tick, gyro 3 ticks, orientation 4
ticks) with mpc.run_controller.RunController: a standing start, the gait at a
forward speed (acceleration-limited), and optionally a stop. Reports falls,
flight time, foot clearance, drift, tilt and solve times, and optionally
records a video.

The servo P gain matters a lot here (--kp, HD-1910 firmware units, factory
32): the gravity-sag compensation is scaled by 32 / kp.

Usage:
    PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --gait run --video run.mp4
    PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --gait run --vx 0.1 --kp 64
    PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --gait hop --no-feedback
    PYTHONPATH=src uv run --group sim src/sim/mpc_run_demo.py --push 2.0 0.6 0
"""

import argparse
import ast
import json
import math
import os
import subprocess
import tempfile

import mujoco
import numpy as np

from constants import MOTOR_TO_ID, SERVO_MODEL
from mpc.run_controller import RunController
from mpc.walk_controller import JOINTS, imu_tilt
from sim.mujoco_controller import MuJoCoController


def stats_us(ns):
    a = np.asarray(ns, float) / 1e3
    return {"p50": float(np.median(a)), "p99": float(np.percentile(a, 99)), "max": float(a.max())}


def _param(text):
    name, value = text.split("=", 1)
    try:
        return name.strip(), ast.literal_eval(value.strip())
    except (ValueError, SyntaxError):
        return name.strip(), value.strip()   # a bare word is a string


def run(args) -> dict:
    stop_path = os.path.join(tempfile.gettempdir(), f"mpc_run_demo_{os.getpid()}.stop")
    sim = MuJoCoController(
        mjcf_path="src/model/mjcf/scene_hd1910.xml" if SERVO_MODEL == "hd1910" else "src/model/mjcf/scene.xml",
        stop_flag_path=stop_path,
        delay_act_steps=args.delay_act,
        delay_vel_ticks=1,
        delay_gyro_ticks=args.delay_gyro,
        delay_quat_ticks=args.delay_quat,
        headless=True,
    )
    # bam's controller runs mj_setConst (qpos back to qpos0): start from standing again
    sim.reset()
    kp = 32.0 if args.kp is None else args.kp
    if args.kp is not None:
        sim._bam.model.actuator.kp = args.kp
    kwargs = {"gait": args.gait, "compliance": 0.125 * 32.0 / kp}
    if args.no_feedback:
        kwargs["tilt_ki"] = 0.0
    kwargs.update(dict(args.param or []))
    rc = RunController(**kwargs)
    ids = [MOTOR_TO_ID[n] for n in JOINTS]
    model, data = sim._model, sim._data
    trunk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "trunk")
    feet = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f) for f in ("left_foot", "right_foot")]
    floor = 0

    renderer = ffmpeg = None
    if args.video:
        renderer = mujoco.Renderer(model, height=args.height, width=args.width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = trunk
        cam.distance = 0.7
        cam.elevation = -10
        cam.azimuth = args.azimuth
        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{args.width}x{args.height}", "-r", "50", "-i", "-",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", args.video],
            stdin=subprocess.PIPE,
        )

    # Blend from the standing pose to the start pose (1 s), then the gait
    start = {n: float(data.qpos[sim._name_to_qpos_idx[n]]) for n in JOINTS}
    log = {"t": [], "base": [], "tilt": [], "airborne": [], "com_plan": []}
    mpc_ns, ik_ns, tick_ns, iters = [], [], [], []
    clearance, flights, run_ticks = [], [], 0
    blend_ticks = 50
    fell = False
    for i in range(blend_ticks + int(args.seconds / rc.dt)):
        if i < blend_ticks:
            s = (i + 1) / blend_ticks
            target = {n: start[n] * (1 - s) + rc.start_angles[n] * s for n in JOINTS}
        else:
            t = rc.t
            if args.stop is not None and abs(t - args.stop) < 0.5 * rc.dt:
                rc.stop()
            imu = imu_tilt(sim.read_quat(0.02), sim.read_gyro())
            rc.set_imu(*imu)
            target = rc.tick(args.vx if args.stop is None or t < args.stop else 0.0)
            mpc_ns.append(rc.mpc_ns)
            ik_ns.append(rc.ik_ns)
            tick_ns.append(rc.tick_ns)
            iters.append(rc.iterations)
            log["t"].append(t)
            log["com_plan"].append(rc.p.tolist())
        # Optional push on the trunk: (time [s], fx [N], fy [N]) for 0.1 s
        data.xfrc_applied[trunk, :3] = 0.0
        if args.push is not None and i >= blend_ticks:
            tp, fx, fy = args.push
            if tp <= rc.t < tp + 0.1:
                data.xfrc_applied[trunk, :3] = (fx, fy, 0.0)
        sim.sync_write_goal_position(ids, [target[n] for n in JOINTS])
        x, y = data.qpos[4:6]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))
        if i >= blend_ticks:
            on_floor = any(c.geom1 == floor or c.geom2 == floor for c in data.contact[: data.ncon])
            log["base"].append(data.qpos[:3].tolist())
            log["tilt"].append(tilt)
            log["airborne"].append(not on_floor)
            if not on_floor:
                run_ticks += 1
                clearance.append(min(data.site_xpos[f][2] for f in feet))
            elif run_ticks:
                flights.append(run_ticks)
                run_ticks = 0
        if data.qpos[2] < 0.07 or tilt > 45:
            fell = True
        if renderer is not None:
            renderer.update_scene(data, camera=cam)
            ffmpeg.stdin.write(renderer.render().tobytes())
        if fell:
            break
    if ffmpeg is not None:
        ffmpeg.stdin.close()
        ffmpeg.wait()

    base = np.array(log["base"])
    tilt = np.array(log["tilt"])
    iters = np.array(iters)
    return {
        "gait": args.gait,
        "kp": kp,
        "vx": args.vx,
        "feedback": not args.no_feedback,
        "fell": fell,
        "seconds": len(log["t"]) * rc.dt,
        # Sampled at the 50 Hz control rate
        "airborne_s": float(np.sum(log["airborne"]) * rc.dt),
        "flights": len(flights),
        "flight_ms_median": float(np.median(flights) * rc.dt * 1000) if flights else 0.0,
        "clearance_mm_max": float(max(clearance) * 1000) if clearance else 0.0,
        "distance_x": float(base[-1, 0] - base[0, 0]),
        "distance_y": float(base[-1, 1] - base[0, 1]),
        "tilt_max_deg": float(tilt.max()),
        "mpc_us": stats_us(mpc_ns),
        "mpc_iterations_mean": iters.mean(axis=0).tolist(),
        "ik_us": stats_us(ik_ns),
        "tick_us": stats_us(tick_ns),
        "standing_at_end": rc.standing,
        "log": log,
    }


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--gait", choices=("run", "hop"), default="run",
                   help="run: alternating single-foot stances; hop: both feet together")
    p.add_argument("--vx", type=float, default=0.0, help="forward speed [m/s] (0.1 m/s/s ramp)")
    p.add_argument("--seconds", type=float, default=6.0)
    p.add_argument("--stop", type=float, default=None, help="land on both feet and stand at this time [s]")
    p.add_argument("--no-feedback", action="store_true", help="no IMU tilt feedback")
    p.add_argument("--param", action="append", type=_param, metavar="NAME=VALUE",
                   help="RunController argument (Python literal), e.g. --param 'swing_delay=0.04'")
    p.add_argument("--push", type=float, nargs=3, default=None, metavar=("T", "FX", "FY"),
                   help="push the trunk with (FX, FY) N for 0.1 s at T s")
    p.add_argument("--delay-act", type=int, default=2, help="sim steps (make sim default)")
    p.add_argument("--delay-gyro", type=int, default=3, help="ticks (make sim default)")
    p.add_argument("--delay-quat", type=int, default=4, help="ticks (make sim default)")
    p.add_argument("--kp", type=float, default=None, help="servo P gain, HD-1910 firmware units (default: factory 32)")
    p.add_argument("--video", default=None)
    p.add_argument("--azimuth", type=float, default=120.0)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--out", default=None, help="write the results (with the log) as JSON")
    return p


def main() -> None:
    args = parser().parse_args()
    res = run(args)
    print(json.dumps({k: v for k, v in res.items() if k != "log"}, indent=2))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f)


if __name__ == "__main__":
    main()
