# SPDX-License-Identifier: GPL-3.0-or-later
"""Running with torque-controlled joints in MuJoCo (simulation study).

What if the HD-1910 joints were driven by torque (current) instead of
position? The single-rigid-body MPC (mpc.srb_mpc, through
mpc.run_controller in plan-only mode) plans the CoM, the body roll/pitch, the
contact wrench and the footholds every 20 ms from the measured state; the
whole-body inverse-dynamics QP (mpc.wbc) turns them into joint torques at
--rate Hz. Both QPs run on daqp_rs.

The joints are MuJoCo motors with the HD-1910 electrical limits (kt 0.62 Nm/A,
R 4.9 ohm, 7.5 V supply, 3.25 A firmware limit: the back-EMF lowers the
available torque with speed), a command delay, and the joint friction of the
MJCF model, which the WBC does not know. The state is the simulator's
(ideal estimation) unless --imu-delay is given.

Usage:
    PYTHONPATH=src uv run --group sim src/sim/torque_run_demo.py --gait run --vx 0.3 --video run.mp4
    PYTHONPATH=src uv run --group sim src/sim/torque_run_demo.py --rate 50
"""

import argparse
import ast
import json
import math
import subprocess
import time

import mujoco
import numpy as np

from mpc.run_controller import RunController
from mpc.wbc import Wbc

KT, R_MOTOR, I_MAX = 0.6238, 4.91, 3.25


def _param(text):
    name, value = text.split("=", 1)
    try:
        return name.strip(), ast.literal_eval(value.strip())
    except (ValueError, SyntaxError):
        return name.strip(), value.strip()


def _rot_err(r_des, r):
    """Rotation vector (world) from r to r_des (small angles)."""
    e = r_des @ r.T
    return 0.5 * np.array([e[2, 1] - e[1, 2], e[0, 2] - e[2, 0], e[1, 0] - e[0, 1]])


def _rp(r):
    return float(np.arctan2(r[2, 1], r[2, 2])), float(-np.arcsin(np.clip(r[2, 0], -1.0, 1.0)))


def run(args) -> dict:
    m = mujoco.MjModel.from_xml_path("src/model/mjcf/scene_hd1910.xml")
    d = mujoco.MjData(m)
    sim_dt = m.opt.timestep
    kwargs = {"gait": args.gait, "model": "srb", "swing_delay": 0.0, "lead_ticks": 0}
    kwargs.update(dict(args.param or []))
    rc = RunController(**kwargs)
    # Start pose of the planner, feet on the floor
    for n, q in rc.start_angles.items():
        d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]] = q
    mujoco.mj_forward(m, d)
    wbc = Wbc(m)
    ls, rs = wbc.sites
    d.qpos[2] -= min(d.site_xpos[ls][2], d.site_xpos[rs][2])
    mujoco.mj_forward(m, d)
    origin = 0.5 * (d.site_xpos[ls] + d.site_xpos[rs])
    origin[2] = 0.0
    trunk = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "trunk")
    mass = m.body_subtreemass[trunk]
    ad = wbc.act_dof
    qadr = np.array([m.jnt_qposadr[m.dof_jntid[k]] for k in ad])
    q_nominal = d.qpos[qadr].copy()
    nv = m.nv
    S = np.zeros((len(ad), nv))
    S[np.arange(len(ad)), ad] = 1.0
    arms = np.array(["hip" not in mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.dof_jntid[k]) and
                     "knee" not in mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.dof_jntid[k]) and
                     "ankle" not in mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.dof_jntid[k])
                     for k in ad])
    post_w = np.where(arms, 1.0, 0.01)

    renderer = ffmpeg = None
    if args.video:
        renderer = mujoco.Renderer(m, height=480, width=640)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = trunk
        cam.distance = 0.7
        cam.elevation = -10
        cam.azimuth = args.azimuth
        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "640x480",
             "-r", "50", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", args.video],
            stdin=subprocess.PIPE)

    steps_per_mpc = round(rc.dt / sim_dt)
    steps_per_wbc = round(1.0 / args.rate / sim_dt)
    delay = max(0, round(args.cmd_delay / sim_dt))
    tau_queue = [np.zeros(m.nu)] * (delay + 1)
    tau = np.zeros(m.nu)
    hist = []          # measured states for the IMU delay
    log = {"t": [], "base": [], "tilt": [], "airborne": [], "tau_max": []}
    flights, run_air, clearance, wbc_ns, fails = [], 0, [], [], 0
    fell = False
    t_mpc = 0.0
    total = int(args.seconds / sim_dt)
    dm = mujoco.MjData(m)          # what the controller sees
    imu_steps = round(args.imu_delay / sim_dt)
    for i in range(total):
        t = i * sim_dt
        # Base orientation and angular velocity as the IMU gives them (delayed); the rest
        # (joints, and the base position/velocity, which an estimator would give) as is
        hist.append((d.qpos[3:7].copy(), d.qvel[3:6].copy()))
        del hist[:-(imu_steps + 1)]
        need = i % steps_per_mpc == 0 or i % steps_per_wbc == 0
        if need:
            dm.qpos[:] = d.qpos
            dm.qvel[:] = d.qvel
            dm.qpos[3:7], dm.qvel[3:6] = hist[0]
            mujoco.mj_forward(m, dm)
        if i % steps_per_mpc == 0:
            # Measured SRB state (plan frame)
            jc = np.zeros((3, nv))
            mujoco.mj_jacSubtreeCom(m, dm, jc, trunk)
            c = dm.subtree_com[trunk] - origin
            v = jc @ dm.qvel
            rmat = dm.xmat[trunk].reshape(3, 3)
            roll, pitch = _rp(rmat)
            jp, jr = np.zeros((3, nv)), np.zeros((3, nv))
            mujoco.mj_jacBody(m, dm, jp, jr, trunk)
            w = jr @ dm.qvel
            x = np.concatenate([c, v, [roll, pitch], w[:2]])
            if not args.mpc_rotation_feedback:
                # Body rotation is regulated by the WBC; the MPC keeps its own rotation plan
                x[6:10] = rc.x[6:10]
            vx = args.vx if args.stop is None or t < args.stop else 0.0
            if args.stop is not None and abs(t - args.stop) < 0.5 * sim_dt:
                rc.stop()
            rc.tick(vx, x_meas=x, ik=False)
            x_at_mpc = x
            t_mpc = t
        if i % steps_per_wbc == 0:
            t0 = time.perf_counter_ns()
            tau_new = _wbc_step(m, dm, rc, wbc, trunk, origin, mass, S, q_nominal, qadr, post_w, t, t_mpc, x_at_mpc, args)
            wbc_ns.append(time.perf_counter_ns() - t0)
            if tau_new is None:
                fails += 1
            else:
                tau = tau_new
        tau_queue.append(tau.copy())
        applied = tau_queue.pop(0)
        om = d.qvel[ad]
        lo = np.maximum(KT * (-args.supply - KT * om) / R_MOTOR, -KT * I_MAX)
        hi = np.minimum(KT * (args.supply - KT * om) / R_MOTOR, KT * I_MAX)
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[ad] = np.clip(applied, lo, hi)
        if args.push is not None and args.push[0] <= t < args.push[0] + 0.1:
            d.xfrc_applied[trunk, :2] = args.push[1:]
        else:
            d.xfrc_applied[trunk, :2] = 0.0
        mujoco.mj_step(m, d)
        if i % steps_per_mpc == 0:
            x_, y_ = d.qpos[4:6]
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x_ * x_ + y_ * y_)))))
            on_floor = any(cc.geom1 == 0 or cc.geom2 == 0 for cc in d.contact[: d.ncon])
            log["t"].append(t)
            log["base"].append(d.qpos[:3].tolist())
            log["tilt"].append(tilt)
            log["airborne"].append(not on_floor)
            log["tau_max"].append(float(np.abs(applied).max()))
            if not on_floor:
                run_air += 1
                clearance.append(min(d.site_xpos[ls][2], d.site_xpos[rs][2]))
            elif run_air:
                flights.append(run_air)
                run_air = 0
            if renderer is not None:
                renderer.update_scene(d, camera=cam)
                ffmpeg.stdin.write(renderer.render().tobytes())
            if tilt > 45 or d.qpos[2] < 0.07:
                fell = True
                break
    if ffmpeg is not None:
        ffmpeg.stdin.close()
        ffmpeg.wait()
    base = np.array(log["base"])
    return {
        "gait": args.gait, "vx": args.vx, "rate_hz": args.rate, "fell": fell, "seconds": log["t"][-1],
        "airborne_s": float(np.sum(log["airborne"]) * rc.dt), "flights": len(flights),
        "flight_ms_median": float(np.median(flights) * rc.dt * 1000) if flights else 0.0,
        "clearance_mm_max": float(max(clearance) * 1000) if clearance else 0.0,
        "distance_x": float(base[-1, 0] - base[0, 0]), "distance_y": float(base[-1, 1] - base[0, 1]),
        "tilt_max_deg": float(max(log["tilt"])), "tau_max_nm": float(max(log["tau_max"])),
        "wbc_us_p50": float(np.median(wbc_ns) / 1e3), "mpc_us_p50": rc.mpc_ns / 1e3, "wbc_fails": fails,
    }


def _wbc_step(m, d, rc, wbc, trunk, origin, mass, S, q_nominal, qadr, post_w, t, t_mpc, x0, args):
    nv = m.nv
    ad = wbc.act_dof
    tp = rc.t - rc.dt          # plan time of the last MPC tick
    tau_in = t - t_mpc         # time since it
    st = rc.plan_stance[0]
    # Contact feet from the plan (stance index -> side)
    if st < 0:
        contacts = []
    else:
        s = rc.side(st)
        contacts = [0, 1] if s == 0 else [0] if s > 0 else [1]
    # Also release a planned contact foot that is still in the air (late landing)
    contacts = [k for k in contacts if d.site_xpos[wbc.sites[k]][2] < args.touch]
    u = rc.plan_u[0] if rc.plan_u else np.zeros(5)
    u = rc.srb.U[0] if rc.srb.exit else u
    xp = rc.srb.X[0]
    # CoM task: planned force + PD to the plan, interpolated within the MPC step
    jc = np.zeros((3, nv))
    mujoco.mj_jacSubtreeCom(m, d, jc, trunk)
    c = d.subtree_com[trunk] - origin
    v = jc @ d.qvel
    a = min(1.0, tau_in / rc.dt)
    p_des = (1 - a) * x0[:3] + a * xp[:3]
    v_des = (1 - a) * x0[3:6] + a * xp[3:6]
    a_ff = u[:3] / mass + np.array([0.0, 0.0, -9.81])
    kp, kd = args.com_gains
    a_com = a_ff + kp * (p_des - c) + kd * (v_des - v)
    if not contacts:
        a_com = np.array([0.0, 0.0, -9.81])   # ballistic: nothing to push on
    # Trunk orientation
    jp, jr = np.zeros((3, nv)), np.zeros((3, nv))
    mujoco.mj_jacBody(m, d, jp, jr, trunk)
    rmat = d.xmat[trunk].reshape(3, 3)
    th = (1 - a) * x0[6:8] + a * xp[6:8]
    cr, sr, cpi, spi = np.cos(th[0]), np.sin(th[0]), np.cos(th[1] + rc.trunk_pitch), np.sin(th[1] + rc.trunk_pitch)
    r_des = np.array([[cpi, 0, spi], [0, 1, 0], [-spi, 0, cpi]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    kr, krd = args.rot_gains
    a_rot = kr * _rot_err(r_des, rmat) - krd * (jr @ d.qvel)
    tasks = [(jc, a_com, args.w_com), (jr, a_rot, args.w_rot)]
    # Swing feet: PD to the planned trajectory (flat, no yaw)
    for k, foot in ((0, 1), (1, -1)):
        if k in contacts:
            continue
        pos = rc.foot_pose(foot, tp + tau_in)[0] + origin
        pos2 = rc.foot_pose(foot, tp + tau_in + 0.005)[0] + origin
        vel_des = (pos2 - pos) / 0.005
        js = wbc.site_jac(d, k)
        e = np.concatenate([pos - d.site_xpos[wbc.sites[k]], _rot_err(np.eye(3), d.site_xmat[wbc.sites[k]].reshape(3, 3))])
        vel = js @ d.qvel
        kf, kfd = args.foot_gains
        acc = np.concatenate([kf * e[:3] + kfd * (vel_des - vel[:3]), kf * e[3:] - kfd * vel[3:]])
        tasks.append((js, acc - wbc.site_jacdot_qd(d, k), args.w_foot))
    # Posture
    a_post = 50.0 * (q_nominal - d.qpos[qadr]) - 10.0 * d.qvel[ad]
    tasks.append((post_w[:, None] * S, post_w * a_post, 0.01))
    # Contact wrench reference from the plan
    lam_ref = np.zeros(6 * len(contacts))
    share = 1.0 / max(len(contacts), 1)
    for i, _ in enumerate(contacts):
        lam_ref[6 * i:6 * i + 6] = share * np.array([u[0], u[1], u[2], u[3], u[4], 0.0])
    om = d.qvel[ad]
    lo = np.maximum(KT * (-args.supply - KT * om) / R_MOTOR, -KT * I_MAX)
    hi = np.minimum(KT * (args.supply - KT * om) / R_MOTOR, KT * I_MAX)
    return wbc.solve(d, contacts, tasks, lam_ref, (lo, hi))


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--gait", choices=("run", "hop"), default="run")
    p.add_argument("--vx", type=float, default=0.0)
    p.add_argument("--seconds", type=float, default=6.0)
    p.add_argument("--stop", type=float, default=None)
    p.add_argument("--rate", type=float, default=500.0, help="WBC / torque update rate [Hz]")
    p.add_argument("--cmd-delay", type=float, default=0.006, help="torque command delay [s]")
    p.add_argument("--supply", type=float, default=7.5, help="servo supply voltage [V] (microban: 7.5)")
    p.add_argument("--imu-delay", type=float, default=0.0, help="orientation/rate delay [s]")
    p.add_argument("--touch", type=float, default=0.004, help="a planned contact foot counts as down below this height [m]")
    p.add_argument("--mpc-rotation-feedback", action="store_true", help="measured roll/pitch into the MPC state")
    p.add_argument("--com-gains", type=float, nargs=2, default=[100.0, 20.0])
    p.add_argument("--rot-gains", type=float, nargs=2, default=[200.0, 25.0])
    p.add_argument("--foot-gains", type=float, nargs=2, default=[900.0, 60.0])
    p.add_argument("--w-com", type=float, default=10.0)
    p.add_argument("--w-rot", type=float, default=1.0)
    p.add_argument("--w-foot", type=float, default=10.0)
    p.add_argument("--param", action="append", type=_param, metavar="NAME=VALUE", help="RunController argument")
    p.add_argument("--push", type=float, nargs=3, default=None, metavar=("T", "FX", "FY"))
    p.add_argument("--video", default=None)
    p.add_argument("--azimuth", type=float, default=90.0)
    p.add_argument("--out", default=None)
    return p


def main() -> None:
    args = parser().parse_args()
    res = run(args)
    print(json.dumps(res, indent=2))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f)


if __name__ == "__main__":
    main()
