# SPDX-License-Identifier: GPL-3.0-or-later
"""Scripted QP walking run in MuJoCo (CoM MPC + whole-body IK on daqp_rs, with
IMU / encoder feedback) — never deployed to the robot.

Drives the headless HD-1910 MuJoCo model (BAM actuator model, same delays as
make sim: actuation 2 steps, velocity 1 tick, gyro 3 ticks, orientation 4
ticks) with mpc.walk_controller.WalkController through a scripted velocity
profile. Reports whether the robot fell, its tilt, solve times, and
optionally records a video.

Usage:
    PYTHONPATH=src uv run --group sim src/sim/mpc_walk_demo.py --video walk.mp4
    PYTHONPATH=src uv run --group sim src/sim/mpc_walk_demo.py --open-loop
    PYTHONPATH=src uv run --group sim src/sim/mpc_walk_demo.py --push 3.0 0 6
    PYTHONPATH=src uv run --group sim src/sim/mpc_walk_demo.py --param 'step_fb=(0.5,0.5)'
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
from mpc.walk_controller import JOINTS, WalkController, imu_tilt
from sim.mujoco_controller import MuJoCoController

# (until time [s], vx [m/s], vy [m/s], wz [rad/s]); stop after the last entry
DEFAULT_SCRIPT = [
    (1.0, 0.0, 0.0, 0.0),
    (5.0, 0.15, 0.0, 0.0),
    (7.0, 0.0, 0.08, 0.0),
    (9.0, 0.08, 0.0, 0.6),
    (11.0, -0.08, 0.0, 0.0),
    (12.0, 0.0, 0.0, 0.0),
]


def command_at(script, t):
    for until, vx, vy, wz in script:
        if t < until:
            return (vx, vy, wz)
    return None


def stats_us(ns):
    a = np.asarray(ns, float) / 1e3
    return {"p50": float(np.median(a)), "p99": float(np.percentile(a, 99)), "max": float(a.max())}


def _param(text):
    name, value = text.split("=", 1)
    return name.strip(), ast.literal_eval(value.strip())


def run(args) -> dict:
    stop_path = os.path.join(tempfile.gettempdir(), f"mpc_walk_demo_{os.getpid()}.stop")
    sim = MuJoCoController(
        mjcf_path="src/model/mjcf/scene_hd1910.xml" if SERVO_MODEL == "hd1910" else "src/model/mjcf/scene.xml",
        stop_flag_path=stop_path,
        delay_act_steps=args.delay_act,
        delay_vel_ticks=1,
        delay_gyro_ticks=args.delay_gyro,
        delay_quat_ticks=args.delay_quat,
        trunk_com_offset=tuple(args.trunk_com_offset),
        headless=True,
    )
    # bam's controller runs mj_setConst (qpos back to qpos0): start from standing again
    sim.reset()
    if args.kp is not None:
        sim._bam.model.actuator.kp = args.kp  # HD-1910 firmware units (factory 32)
    kwargs = dict(args.param or [])
    wc = WalkController(**kwargs)
    ids = [MOTOR_TO_ID[n] for n in JOINTS]
    model, data = sim._model, sim._data
    trunk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "trunk")

    renderer = ffmpeg = None
    if args.video:
        renderer = mujoco.Renderer(model, height=args.height, width=args.width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = trunk
        cam.distance = 0.75
        cam.elevation = -15
        cam.azimuth = args.azimuth
        opt = mujoco.MjvOption()
        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{args.width}x{args.height}", "-r", "50", "-i", "-",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", args.video],
            stdin=subprocess.PIPE,
        )

    # Blend from the standing pose to the walking start pose (1 s), then walk
    start = {n: float(data.qpos[sim._name_to_qpos_idx[n]]) for n in JOINTS}
    log = {"t": [], "base": [], "tilt": [], "yaw": [], "com_plan": []}
    mpc_ns, ik_ns, tick_ns, iters, ik_iters = [], [], [], [], []
    blend_ticks = 50
    total_ticks = blend_ticks + int(args.seconds / wc.dt)
    fell = False
    stopping = False
    for i in range(total_ticks):
        imu = imu_tilt(sim.read_quat(0.02), sim.read_gyro())
        q = sim.sync_read_present_position(ids)
        if i < blend_ticks:
            s = (i + 1) / blend_ticks
            target = {n: start[n] * (1 - s) + wc.start_angles[n] * s for n in JOINTS}
        else:
            t = (i - blend_ticks) * wc.dt
            cmd = command_at(args.script, t)
            if cmd is None:
                if not stopping:
                    wc.stop()
                    stopping = True
                cmd = (0.0, 0.0, 0.0)
            if not args.open_loop:
                wc.set_imu(*imu)
                wc.set_measurement(dict(zip(JOINTS, q)), imu[0], imu[1])
            target = wc.tick(cmd)
            mpc_ns.append(wc.mpc_ns)
            ik_ns.append(wc.ik_ns)
            tick_ns.append(wc.tick_ns)
            iters.append(wc.mpc.iterations)
            ik_iters.append(wc.ik.iterations)
            log["t"].append(t)
            log["com_plan"].append([float(wc.sx[0]), float(wc.sy[0])])
        # Optional push on the trunk: (time [s], fx [N], fy [N]) for 0.1 s
        data.xfrc_applied[trunk, :3] = 0.0
        if args.push is not None and i >= blend_ticks:
            tp, fx, fy = args.push
            if tp <= (i - blend_ticks) * wc.dt < tp + 0.1:
                data.xfrc_applied[trunk, :3] = (fx, fy, 0.0)
        sim.sync_write_goal_position(ids, [target[n] for n in JOINTS])
        w, x, y, z = data.qpos[3:7]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))
        if i >= blend_ticks:
            log["base"].append(data.qpos[:3].tolist())
            log["tilt"].append(tilt)
            log["yaw"].append(math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))
        if data.qpos[2] < 0.08 or tilt > 45:
            fell = True
        if renderer is not None:
            renderer.update_scene(data, camera=cam, scene_option=opt)
            ffmpeg.stdin.write(renderer.render().tobytes())
        if fell and len(log["t"]) > 50:
            break
    if ffmpeg is not None:
        ffmpeg.stdin.close()
        ffmpeg.wait()

    base = np.array(log["base"])
    tilt = np.array(log["tilt"])
    return {
        "feedback": not args.open_loop,
        "fell": fell,
        "seconds_walked": len(log["t"]) * wc.dt,
        "distance_xy": float(np.linalg.norm(base[-1, :2] - base[0, :2])),
        "tilt_max_deg": float(tilt.max()),
        "tilt_rms_deg": float(np.sqrt((tilt**2).mean())),
        "mpc_us": stats_us(mpc_ns),
        "mpc_iterations_mean": float(np.mean(iters)),
        "mpc_iterations_max": int(max(iters)),
        "ik_us": stats_us(ik_ns),
        "ik_iterations_mean": float(np.mean(ik_iters)),
        "tick_us": stats_us(tick_ns),
        "standing_at_end": wc.standing,
        "log": log,
    }


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seconds", type=float, default=14.0)
    p.add_argument("--open-loop", action="store_true", help="no IMU / encoder feedback")
    p.add_argument("--param", action="append", type=_param, metavar="NAME=VALUE",
                   help="WalkController argument (Python literal), e.g. --param 'ankle_kd=(0.05,0.03)'")
    p.add_argument("--push", type=float, nargs=3, default=None, metavar=("T", "FX", "FY"),
                   help="push the trunk with (FX, FY) N for 0.1 s at T s")
    p.add_argument("--delay-act", type=int, default=2, help="sim steps (make sim default)")
    p.add_argument("--delay-gyro", type=int, default=3, help="ticks (make sim default)")
    p.add_argument("--delay-quat", type=int, default=4, help="ticks (make sim default)")
    p.add_argument("--trunk-com-offset", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                   help="CoM offset on the trunk body in meters (model error)")
    p.add_argument("--kp", type=float, default=None, help="servo P gain, HD-1910 firmware units (default: factory 32)")
    p.add_argument("--video", default=None)
    p.add_argument("--azimuth", type=float, default=130.0)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--out", default=None, help="write the results (with the log) as JSON")
    return p


def main() -> None:
    args = parser().parse_args()
    args.script = DEFAULT_SCRIPT
    res = run(args)
    print(json.dumps({k: v for k, v in res.items() if k != "log"}, indent=2))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f)


if __name__ == "__main__":
    main()
