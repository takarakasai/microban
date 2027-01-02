# SPDX-License-Identifier: GPL-3.0-or-later
"""Evaluate a walk policy on the HD-1910 sim: 155 runs (5 commands x 31
seeds, pushes <= 1.5 N) plus standing. A run counts as "walked" if it did not fall AND the mean speed
along the command was at least half of the commanded one (a policy that just stands also survives). "tracked" also asks for a mean yaw rate within 0.3 rad/s
of the command (a policy that veers also walks).
Usage (from the repository root):
  uv run --group sim python src/sim/walk_eval.py POLICY.onnx OUT.json
  ... --delays        sweep the IMU delay instead (8 seeds per command and delay)"""
import json, os, sys
sys.path[:0] = ["src"]
from multiprocessing import Pool
import numpy as np
import moves.walk
moves.walk.AGENT_NAME = os.path.relpath(os.path.abspath(sys.argv[1]), "src/agents")


def push(seed, fmax):
    r = np.random.default_rng(seed)
    a, f, t = r.uniform(0, 2 * np.pi), r.uniform(0, fmax), r.uniform(1.0, 3.0)
    return ["--push", f"{t:.3f}", f"{f*np.cos(a):.4f}", f"{f*np.sin(a):.4f}"]


def policy(vel, seed, seconds=8.0, squat=False, gyro_ticks=3, quat_ticks=4):
    """Default ONNX walk (or squat) through microban's own observer and moves."""
    import mujoco
    from constants import MOTOR_TO_ID
    from input.input_source import UserInput, scale_velocity
    from moves.move import MotorCommand, MoveState
    from observer import Observation, Observer
    from sim.mujoco_controller import MuJoCoController
    c = MuJoCoController("src/model/mjcf/scene_hd1910.xml", delay_act_steps=2, delay_vel_ticks=1,
                         delay_gyro_ticks=gyro_ticks, delay_quat_ticks=quat_ticks, headless=True)
    c.reset()
    if squat:
        from moves.squat import SquatMove
        mv = SquatMove(ik_backend="daqp"); mv._model_path = "src/model/urdf"; mv.preload()
    else:
        from moves.walk import WalkMove
        mv = WalkMove(controller=c)
    ob, d = Observer(c), c._data
    trunk = mujoco.mj_name2id(c._model, mujoco.mjtObj.mjOBJ_BODY, "trunk")
    tp, fx, fy = map(float, push(seed, 1.5)[1:]) if seed else (99, 0, 0)
    tilts, xy, bv, fell, sat = [], [], [], False, 0
    for i in range(int(seconds * 50)):
        t = i * 0.02
        s = ob.read_state(0.02); s.time_s = t
        u = UserInput(); u.velocity = scale_velocity(dict(vx=vel[0], vy=vel[1], vtheta=vel[2]))
        o, cmd = Observation(robot_state=s, user_input=u), MotorCommand()
        if t >= 0.5:
            (mv.step if mv.state == MoveState.ACTIVE else mv.on_start)(o, cmd)
        d.xfrc_applied[trunk, :3] = (fx, fy, 0) if tp <= t < tp + 0.1 else 0
        c.sync_write_goal_position([MOTOR_TO_ID[n] for n in cmd.target_angles], list(cmd.target_angles.values()))
        x, y = d.qpos[4:6]
        tilts.append(float(np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))))
        xy.append(d.qpos[:3].tolist())
        # planar velocity in the heading frame, and yaw rate
        w, qx, qy, qz = d.qpos[3:7]; yaw = np.arctan2(2*(w*qz+qx*qy), 1-2*(qy*qy+qz*qz))
        c_, s_ = np.cos(yaw), np.sin(yaw); vx, vy = d.qvel[:2]
        bv.append([c_*vx+s_*vy, -s_*vx+c_*vy, d.qvel[5]])
        if tilts[-1] > 45 or d.qpos[2] < 0.08:
            fell = True; break
    b = np.array(xy)
    track = np.mean(bv[75:], 0).tolist() if len(bv) > 100 else [0., 0., 0.]  # after 1.5 s
    tgt = scale_velocity(dict(vx=vel[0], vy=vel[1], vtheta=vel[2]))
    return dict(track=track, target=[tgt["vx"], tgt["vy"], tgt["vtheta"]], fell=fell, seconds=len(xy) * 0.02, tilt_max_deg=max(tilts), tilt_rms_deg=float(np.sqrt(np.mean(np.square(tilts)))),
                distance_x=float(b[-1, 0] - b[0, 0]), distance_y=float(b[-1, 1] - b[0, 1]), z_min=float(b[:, 2].min()), z_max=float(b[:, 2].max()))


V = [(1, 0, 0), (.5, 0, 0), (-.5, 0, 0), (0, .5, 0), (0, 0, .5), (0, 0, 0)]
J = [(v, s) for v in V for s in range(31)]


def f(j): return policy(j[0], j[1])


def walked(r):
    t, m = np.array(r["target"]), np.array(r["track"])
    return not r["fell"] and (not t.any() or float(m @ t / (t @ t)) >= 0.5)


def tracked(r):
    return walked(r) and abs(r["track"][2] - r["target"][2]) <= 0.3


IMU_TICKS = [(0, 0), (2, 2), (3, 4), (4, 4), (5, 5), (5, 6), (6, 6), (7, 7), (8, 8)]  # 20 ms each
SWEEP = [(d, v, s) for d in IMU_TICKS for v in V[:5] for s in range(8)]


def g(j): return policy(j[1], j[2], gyro_ticks=j[0][0], quat_ticks=j[0][1])


def sweep():
    with Pool(4) as p: R = p.map(g, SWEEP, chunksize=2)
    json.dump([dict(imu_ticks=j[0], vel=j[1], seed=j[2], **r) for j, r in zip(SWEEP, R)], open(sys.argv[2], "w"))
    for d in IMU_TICKS:
        r = [x for x, j in zip(R, SWEEP) if j[0] == d]
        per = [sum(tracked(x) for x, j in zip(R, SWEEP) if j[0] == d and j[1] == v) for v in V[:5]]
        print("gyro %3d ms, gravity %3d ms: survived %d tracked %d of %d, per command %s, mean tilt %.1f max %.0f deg" % (
            d[0] * 20, d[1] * 20, sum(not x["fell"] for x in r), sum(per), len(r), per,
            np.mean([x["tilt_rms_deg"] for x in r]), max(x["tilt_max_deg"] for x in r)))


if __name__ == "__main__":
    if "--delays" in sys.argv: sweep(); sys.exit()
    with Pool(4) as p: R = p.map(f, J, chunksize=2)
    json.dump([dict(vel=j[0], seed=j[1], **r) for j, r in zip(J, R)], open(sys.argv[2], "w"))
    tot = np.zeros(3, int)
    for v in V:
        r = [x for x, j in zip(R, J) if j[0] == v]
        n = np.array([sum(not x["fell"] for x in r), sum(map(walked, r)), sum(map(tracked, r))]); tot += n * any(v)
        ok = [x["track"] for x in r if not x["fell"]]
        print(v, "target", np.round(r[0]["target"], 2), f"survived {n[0]}/31 walked {n[1]}/31 tracked {n[2]}/31 mean velocity", np.round(np.mean(ok, 0), 2) if ok else "-")
    print("moving commands: survived %d, walked %d, tracked %d of 155" % tuple(tot))
