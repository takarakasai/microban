# SPDX-License-Identifier: GPL-3.0-or-later
"""Hopping and running with flight phases: contact-force MPC (vertical) +
footstep/ZMP MPC (horizontal) + whole-body IK, all solved with daqp_rs.

Each 50 Hz tick:
1. the hop schedule gives the contact timeline (stance / flight) and the
   periodic vertical reference (force and height),
2. the contact-force MPC (CentroidalMpc) plans the vertical force: unilateral
   in stance, zero in flight,
3. the horizontal MPC (RunMpc) plans the ZMP and the footsteps of the stances
   to come, with the time-varying pendulum given by the planned force,
4. the whole-body IK (placo tasks on daqp_rs, as for walking) is given the
   planned CoM a few ticks ahead (the servos lag) and the planned feet, and
   the gravity sag is compensated in proportion to the planned force.

Gaits: "hop" (both feet together, every stance on both feet) and "run"
(alternating single-foot stances after a two-footed push-off).

The horizontal swing of a foot is delayed (swing_delay): the actual lift-off
comes later than planned (servo lag) and a foot moved forward while still on
the ground pushes the body backward.

Feedback is slow, once per hop cycle: the cycle's mean trunk pitch/roll (IMU)
moves the CoM target relative to the feet (integral with leak). Faster
feedback (IMU damping, capture steps from the encoder DCM error, re-anchoring
the plan on the measured state, stance-velocity correction of the speed
reference) made it fall more often: the IMU delay (60-80 ms) is a large part
of the 0.22 s cycle and, at 50 Hz, the encoder CoM velocity within a 0.16 s
stance does not correlate with the true one. See docs/mpc_run.md.
"""

import time

import numpy as np

from mpc.centroidal_mpc import CentroidalMpc
from mpc.hop import HopSchedule
from mpc.run_mpc import RunMpc
from mpc.srb_mpc import NX, SrbMpc
from mpc.walk_controller import JOINTS, WalkController, _frame

G = 9.81


def _rot_rp(roll: float, pitch: float) -> np.ndarray:
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return ry @ rx


class RunController:
    def __init__(
        self,
        gait: str = "run",
        model_path: str = "src/model/urdf",
        dt: float = 0.02,
        com_height: float = 0.135,
        stance_time: float = 0.16,
        flight_time: float = 0.06,
        start_time: float = 0.6,
        step_height: float = 0.015,
        foot_sep: float = 0.093,
        run_lateral: float = 0.08,
        lateral_bounds: tuple[float, float] = (0.06, 0.10),
        lead_ticks: int = 2,
        compliance: float = 1.0 / 8.0,
        com_offset_x: float = 0.0,
        tilt_ki: float = 0.02,
        tilt_leak: float = 0.1,
        swing_delay: float = 0.08,
        max_accel: float = 0.1,
        w_foot: float = 1.0,
        ik_iterations: int = 2,
        both_feet_half_y: float = 0.01,
        trunk_pitch: float = 0.0,
        model: str = "point",
        force_ff: bool = True,
        rot_fb: tuple[float, float] = (0.0, 0.0),
        imu_delay_ticks: tuple[int, int] = (4, 3),
        footsteps: str = "mpc",
        raibert_gain: tuple[float, float] = (0.05, 0.05),
        raibert_pos_gain: float = 0.0,
    ) -> None:
        if gait not in ("hop", "run"):
            raise ValueError(gait)
        self.gait = gait
        self.dt = dt
        self.lead = lead_ticks
        self.compliance = compliance
        self.step_height = step_height
        self.sep = foot_sep
        self.run_lateral = run_lateral
        self.lateral_bounds = lateral_bounds
        self.com_offset0 = np.array([com_offset_x, 0.0])
        self.tilt_ki = tilt_ki
        self.tilt_leak = tilt_leak
        self.trunk_pitch = trunk_pitch
        self.swing_delay = swing_delay
        self.max_accel = max_accel
        self.both_half_y = both_feet_half_y

        # IK from the walking controller (its own gait and feedback are unused)
        self.wc = WalkController(model_path=model_path, dt=dt, com_height=com_height, compliance=0.0,
                                 ik_iterations=ik_iterations, foot_sep=foot_sep,
                                 trunk_pitch=trunk_pitch)
        self.start_angles = self.wc.start_angles
        self.m = self.wc.robot.total_mass()
        self.sched = HopSchedule(self.m, com_height, stance_time, flight_time, start_time)
        self.vmpc = CentroidalMpc(self.m, dt=dt, horizon=round(0.5 / dt), w_pos=(0.0, 0.0, 1e4), w_vel=(0.0, 0.0, 10.0))
        self.hmpc = RunMpc(dt=dt, horizon=self.vmpc.N, w_foot=w_foot)
        if model not in ("point", "srb"):
            raise ValueError(model)
        self.model = model
        self.force_ff = force_ff
        self.srb = SrbMpc(self.m, dt=dt, horizon=self.vmpc.N) if model == "srb" else None
        self.u = np.zeros(5)
        self.rot_fb = np.asarray(rot_fb, float)
        self.footsteps = footsteps
        self.raibert_gain = np.asarray(raibert_gain, float)
        self.raibert_pos_gain = raibert_pos_gain
        self.imu_delay = imu_delay_ticks
        self._x_hist = []          # past SRB states (for the delayed IMU)
        self._gyro = None

        c = self.wc.robot.com_world()
        self.p = np.array([c[0], c[1], com_height])
        self.v = np.zeros(3)
        self.x = np.zeros(NX)
        self.x_travel = 0.0
        self.x[:3] = self.p
        self.init_feet = {"left": np.array([0.0, foot_sep / 2]), "right": np.array([0.0, -foot_sep / 2])}
        self.steps = [np.array([0.0, 0.0])]   # footstep 0: standing, both feet
        self.vx = 0.0
        self.t = 0.0
        self.force = np.array([0.0, 0.0, self.m * G])

        # Slow feedback state
        self.offset = self.com_offset0.copy()
        self._tilt_acc = []
        self._cycle = -1
        self._imu = None

        self.mpc_ns = 0
        self.ik_ns = 0
        self.tick_ns = 0
        self.iterations = (0, 0)

    # --- schedule / footsteps ------------------------------------------------------
    def side(self, k: int) -> int:
        """+1 left foot, -1 right foot, 0 both feet, for stance k."""
        if k <= 0 or self.gait == "hop":
            return 0
        if self.sched.stopping_at is not None and self.sched.t0 + k * self.sched.period >= self.sched.stopping_at - 1e-9:
            return 0
        return 1 if k % 2 == 1 else -1

    def _nominal(self, k: int) -> np.ndarray:
        prev = self.steps[k - 1]
        s = self.side(k)
        stopping = s == 0 and self.gait == "run" and k > 0
        x = prev[0] + (0.0 if stopping else self.vx * self.sched.period * (0.5 if k == 1 else 1.0))
        return np.array([x, 0.5 * self.run_lateral * s])

    def _ensure_steps(self, k: int) -> None:
        while len(self.steps) <= k:
            self.steps.append(self._nominal(len(self.steps)))

    def _foot_at(self, foot: int, j: int) -> np.ndarray:
        """Where the foot (+1 left, -1 right) is during stance j (if it is in contact)."""
        if j == 0 or self.side(j) == 0:
            return self.steps[j] + np.array([0.0, 0.5 * self.sep * foot])
        return self.steps[j].copy()

    def foot_pose(self, foot: int, t: float) -> tuple[np.ndarray, bool]:
        """Planned (x, y, z) of a foot at t and whether it is on the ground."""
        contact, _, k = self.sched.phase(t)
        if k < 0:
            if self.sched.stopping_at is not None and t >= self.sched.t0:
                # Stopped: the last stance goes on
                k_last = round((self.sched.stopping_at - self.sched.t0) / self.sched.period)
                self._ensure_steps(k_last)
                return np.array([*self._foot_at(foot, k_last), 0.0]), True
            return np.array([*self.init_feet["left" if foot > 0 else "right"], 0.0]), True
        # Last stance of this foot up to k, next stance of this foot after it
        def uses(j):
            return self.side(j) in (0, foot)
        jl = max(j for j in range(k + 1) if uses(j))
        if contact and jl == k:
            self._ensure_steps(k)
            return np.array([*self._foot_at(foot, k), 0.0]), True
        jn = k + 1
        while not uses(jn):
            jn += 1
        self._ensure_steps(jn)
        t_lift = self.sched.t0 + jl * self.sched.period + self.sched.Ts
        t_land = self.sched.t0 + jn * self.sched.period
        u = float(np.clip((t - t_lift) / max(t_land - t_lift, 1e-6), 0.0, 1.0))
        s = u**3 * (10 - 15 * u + 6 * u * u)
        a, b = self._foot_at(foot, jl), self._foot_at(foot, jn)
        return np.array([*(a + (b - a) * s), self.step_height * np.sin(np.pi * u)]), False

    # --- inputs ------------------------------------------------------------------------
    def set_imu(self, roll: float, pitch: float, gyro_x: float | None = None, gyro_y: float | None = None) -> None:
        self._imu = (roll, pitch)
        self._gyro = None if gyro_x is None else (gyro_x, gyro_y)

    def stop(self) -> None:
        """Land on both feet at the next stance and stand."""
        self.sched.stop(self.t)
        # Footsteps not started yet are replanned with the new sides
        _, _, k = self.sched.phase(self.t)
        del self.steps[max(k, 0) + 1:]

    @property
    def standing(self) -> bool:
        return self.sched.stopping_at is not None and self.t >= self.sched.stopping_at

    # --- tick ----------------------------------------------------------------------------
    def tick(self, vx: float = 0.0, x_meas=None, ik: bool = True) -> dict[str, float] | None:
        """One control tick. x_meas (srb model only): measured state (p, v, roll/pitch,
        roll/pitch rate) that replaces the plan's own state. ik=False stops after the
        plan (for torque control: see plan_com / plan_theta / plan_u / plan_contact)."""
        if x_meas is not None:
            self.x = np.asarray(x_meas, float).copy()
            self.p = self.x[:3].copy()
            self.v = self.x[3:6].copy()
        t0 = time.perf_counter_ns()
        dt, N = self.dt, self.vmpc.N
        t = self.t
        # Speed command with an acceleration limit (from the start of the gait)
        if t >= self.sched.t0:
            dv = self.max_accel * dt
            self.vx = float(np.clip(vx, self.vx - dv, self.vx + dv))
        vx = self.vx
        sched = self.sched
        ts = t + dt * np.arange(N)
        ref_now = [sched.reference(x) for x in ts]
        ref_next = [sched.reference(x + dt) for x in ts]
        contact = [r[0] for r in ref_now]
        p_ref = np.array([[0.0, 0.0, r[1]] for r in ref_next])
        v_ref = np.array([[0.0, 0.0, r[2]] for r in ref_next])
        f_ref = np.array([[0.0, 0.0, r[3]] for r in ref_now])

        _, _, kc = sched.phase(t)
        self._slow_feedback(kc)

        # Stance index of each step of the horizon (-1 = flight)
        stance_of = []
        for x in ts:
            c, tau, k = sched.phase(x)
            if tau is None:
                if sched.stopping_at is not None and x >= sched.t0:
                    k = round((sched.stopping_at - sched.t0) / sched.period)
                else:
                    k = 0
                stance_of.append(k)
            else:
                stance_of.append(k if c else -1)
        k_now = max(kc, 0) if sched.phase(t)[1] is not None else max(stance_of[0], 0)
        nfix = k_now + 1
        kmax = max(stance_of)
        self._ensure_steps(max(kmax, k_now))
        nfree = max(0, kmax - k_now)
        f_nom = [self._nominal(j) for j in range(nfix, nfix + nfree)]
        sides = [self.side(j) for j in range(nfix + nfree)]
        halves = [np.array([0.02, self.both_half_y if self.gait == "run" else 0.5 * self.sep - 0.01]) if s == 0 else np.array([0.02, 0.01]) for s in sides]

        tm = time.perf_counter_ns()
        so = np.array(stance_of)
        vxr = vx if t >= sched.t0 else 0.0
        vr = np.tile([vxr, 0.0], (N, 1))
        if self.model == "point":
            fz_now = self.vmpc.solve(self.p, self.v, contact, p_ref, v_ref, f_ref)
            z_plan = np.concatenate([[self.p[2]], self.vmpc.P[:-1, 2]])
            w2 = np.where(so >= 0, np.maximum(self.vmpc.F[:, 2], 0.0) / (self.m * np.maximum(z_plan, 0.05)), 0.0)
        else:
            w2 = np.where(so >= 0, f_ref[:, 2] / (self.m * np.maximum(p_ref[:, 2], 0.05)), 0.0)
        if self.footsteps == "raibert" and self.model == "srb":
            zmp, free = None, self._raibert(nfix, nfree, vxr)
        elif self.footsteps == "hybrid" and self.model == "srb":
            # Lateral from the footstep MPC, sagittal from the Raibert rule
            zmp, free = self.hmpc.solve(self.p[:2], self.v[:2], w2, so, [self.steps[j] for j in range(nfix)],
                                        nfree, f_nom, vr, sep_bounds=self.lateral_bounds, sides=sides, halves=halves)
            rb = self._raibert(nfix, nfree, vxr)
            free = [np.array([r[0], f[1]]) for r, f in zip(rb, free)]
        else:
            zmp, free = self.hmpc.solve(self.p[:2], self.v[:2], w2, so, [self.steps[j] for j in range(nfix)],
                                        nfree, f_nom, vr, sep_bounds=self.lateral_bounds, sides=sides, halves=halves)
        for jj in range(nfree):
            self.steps[nfix + jj] = free[jj].copy()
        if self.model == "point":
            self.iterations = (self.vmpc.iterations, self.hmpc.iterations)
            xy, vxy = self.hmpc.step(self.p[:2], self.v[:2], zmp)
            self.p = np.array([xy[0], xy[1], self.vmpc.P[0, 2]])
            self.v = np.array([vxy[0], vxy[1], self.vmpc.V[0, 2]])
            plan_com = [np.array([*self.hmpc.X[k], self.vmpc.P[k, 2]]) for k in range(N)]
            plan_theta = [np.zeros(2)] * N
            plan_u = [np.array([0.0, 0.0, self.vmpc.F[k, 2], 0.0, 0.0]) for k in range(N)]
        else:
            fz_now = self._solve_srb(so, p_ref, v_ref, f_ref, vxr)
            self.iterations = (self.srb.iterations, self.hmpc.iterations)
            plan_com = [self.srb.X[k, :3] for k in range(N)]
            plan_theta = [self.srb.X[k, 6:8] for k in range(N)]
            plan_u = [self.srb.U[min(k + 1, N - 1)] for k in range(N)]
        self.mpc_ns = time.perf_counter_ns() - tm
        self.plan_com, self.plan_theta, self.plan_u = plan_com, plan_theta, plan_u
        self.plan_stance = list(stance_of)
        self.force = fz_now
        self.t += dt

        if not ik:
            self.tick_ns = time.perf_counter_ns() - t0
            return None
        # IK: the plan lead ticks ahead (servo lag)
        k = min(self.lead, N)
        target = plan_com[k - 1].copy() if k > 0 else self.p.copy()
        theta = plan_theta[k - 1] if k > 0 else np.zeros(2)
        u_lead = plan_u[k - 1] if k > 0 else self.u
        ramp = float(np.clip((t - 0.1) / 0.4, 0.0, 1.0))
        target[:2] += self.offset * ramp
        t_ik = self.t + dt * self.lead
        wc = self.wc
        for task, foot in ((wc.left, 1), (wc.right, -1)):
            pos, _ = self.foot_pose(foot, t_ik)
            if self.swing_delay:
                # The horizontal swing waits for the actual lift-off, which comes later
                # than planned (servo lag): a foot moved while still on the ground pushes
                # the body the other way
                pos[:2] = self.foot_pose(foot, t_ik - self.swing_delay)[0][:2]
            task.T_world_frame = _frame(pos[0], pos[1], pos[2], 0.0)
        wc.com.target_world = target
        if self.model == "srb":
            wc.trunk.R_world_frame = _rot_rp(theta[0], theta[1] + self.trunk_pitch)
        t2 = time.perf_counter_ns()
        for _ in range(wc.ik_iterations):
            wc.ik.solve(True)
            wc.robot.update_kinematics()
        self.ik_ns = time.perf_counter_ns() - t2
        targets = {n: wc.robot.get_joint(n) for n in JOINTS}
        if self.compliance and self.model == "srb" and self.force_ff:
            self._force_feedforward(targets, u_lead, stance_of[min(k, N - 1)])
        elif self.compliance:
            scale = self.force[2] / (self.m * G)
            st = stance_of[0]
            s = self.side(st) if st >= 0 else 0
            w_left = 0.5 if s == 0 else (1.0 if s > 0 else 0.0)
            tl = wc.robot.static_gravity_compensation_torques_dict("left_foot")
            tr = wc.robot.static_gravity_compensation_torques_dict("right_foot")
            for n in JOINTS:
                targets[n] += self.compliance * scale * (w_left * tl[n] + (1.0 - w_left) * tr[n])
        self.tick_ns = time.perf_counter_ns() - t0
        return targets

    def _contact(self, k: int):
        """Contact point (x, y, 0) and CoP half sizes for stance k."""
        if k == 0 or self.side(k) == 0:
            return np.array([*self.steps[k], 0.0]), np.array([0.02, 0.5 * self.sep + 0.01])
        return np.array([*self.steps[k], 0.0]), np.array([0.02, 0.01])

    def _solve_srb(self, so, p_ref, v_ref, f_ref, vxr):
        N, dt = self.srb.N, self.dt
        contact = so >= 0
        cps, halves = [], []
        last = max(int(so[0]), 0)
        for k in range(N):
            j = int(so[k]) if so[k] >= 0 else last
            last = j
            c, h = self._contact(j)
            cps.append(c)
            halves.append(h)
        x_ref = np.zeros((N, NX))
        # Horizontal reference: the commanded travel (not the measured position)
        x_ref[:, 0] = self.x_travel + vxr * dt * np.arange(1, N + 1)
        x_ref[:, 1] = [c[1] * 0.0 for c in cps]
        x_ref[:, 2] = p_ref[:, 2]
        x_ref[:, 3] = vxr
        x_ref[:, 5] = v_ref[:, 2]
        u_ref = np.zeros((N, 5))
        u_ref[:, 2] = f_ref[:, 2]
        # Lever arms along the previous plan (shifted), else the reference
        lever_p = np.vstack([self.x[:3], self.srb.X[:-1, :3]]) if self.srb.exit else \
            np.column_stack([x_ref[:, 0], np.zeros(N), p_ref[:, 2]])
        self._rotation_feedback()
        u = self.srb.solve(self.x, contact, np.array(cps), np.array(halves), x_ref, u_ref, lever_p)
        self.x = self.srb.step(self.x, u)
        self._x_hist.append(self.x.copy())
        del self._x_hist[:-10]
        self.p = self.x[:3].copy()
        self.v = self.x[3:6].copy()
        self.u = u
        self.x_travel += vxr * dt
        return u[:3]

    def _raibert(self, nfix: int, nfree: int, vxr: float) -> list:
        """Footholds of the coming stances from the (measured) CoM state: under the CoM
        predicted at touchdown, half a stance of the commanded speed ahead, plus a gain
        on the speed error (Raibert)."""
        out = []
        sched = self.sched
        for jj in range(nfree):
            j = nfix + jj
            t_land = sched.t0 + j * sched.period
            dt_land = max(t_land - self.t, 0.0)
            pc = self.p[:2] + self.v[:2] * dt_land
            err = self.v[:2] - np.array([vxr, 0.0])
            fx = pc[0] + vxr * sched.Ts / 2 + self.raibert_gain[0] * err[0] \
                + self.raibert_pos_gain * (self.p[0] - self.x_travel)
            s = self.side(j)
            fy = pc[1] + 0.5 * self.run_lateral * s + self.raibert_gain[1] * err[1] if s else pc[1]
            if s:
                # keep the feet apart, never crossing
                other = self.steps[j - 1][1] if j - 1 < len(self.steps) else 0.0
                lo, hi = self.lateral_bounds
                gap = (fy - other) * s
                fy = other + s * float(np.clip(gap, lo, hi)) if self.side(j - 1) else fy
            out.append(np.array([fx, fy]))
        return out

    def _rotation_feedback(self) -> None:
        """Body roll/pitch (and rates) from the delayed IMU into the MPC state: the
        error of the measurement against the plan state it is delayed to is added
        to the current plan state (rot_fb gains for angle and rate)."""
        if not self.rot_fb.any() or self._imu is None:
            return
        dq, dg = self.imu_delay
        h = self._x_hist
        if len(h) > dq:
            past = h[-1 - dq]
            e = np.array(self._imu) - np.array([0.0, self.trunk_pitch]) - past[6:8]
            self.x[6:8] += self.rot_fb[0] * e
        if self._gyro is not None and len(h) > dg:
            past = h[-1 - dg]
            self.x[8:10] += self.rot_fb[1] * (np.array(self._gyro) - past[8:10])

    def _force_feedforward(self, targets, u, stance):
        """Joint offsets compliance * tau with tau = -J^T (f, m) of the planned contact
        wrench on the stance foot (split over both feet in two-footed stances)."""
        if stance < 0 or u[2] <= 0.0:
            return
        r = self.wc.robot
        s = self.side(stance)
        feet = [("left_foot", 1.0)] if s > 0 else [("right_foot", 1.0)] if s < 0 else \
            [("left_foot", 0.5), ("right_foot", 0.5)]
        for frame, share in feet:
            J = r.frame_jacobian(frame, "local_world_aligned")
            w = share * np.array([u[0], u[1], u[2], u[3], u[4], 0.0])
            tau = -J.T @ w
            for n in JOINTS:
                targets[n] += self.compliance * tau[r.get_joint_v_offset(n)]

    # --- feedback ------------------------------------------------------------------------
    def _slow_feedback(self, cycle: int) -> None:
        if self._imu is not None:
            self._tilt_acc.append(self._imu)
        if cycle != self._cycle:
            if self._cycle >= 0 and self._tilt_acc:
                roll, pitch = np.mean(self._tilt_acc, axis=0)
                self.offset[0] += -self.tilt_ki * pitch - self.tilt_leak * (self.offset[0] - self.com_offset0[0])
                self.offset[1] += self.tilt_ki * roll - self.tilt_leak * (self.offset[1] - self.com_offset0[1])
                self.offset = np.clip(self.offset, -0.04, 0.04)
            self._tilt_acc = []
            self._cycle = cycle
