# SPDX-License-Identifier: GPL-3.0-or-later
"""Footstep and contact timeline for the CoM MPC.

After an initial double support (shifting the CoM over the first support
foot), the gait is a sequence of steps of length step_time: single support
(the other foot swings to its new footstep) then double support. Footsteps
follow the velocity command (vx, vy in the robot frame, wz). Steps that have
not started are replanned every tick from the latest command; a started
step's footstep is fixed.

The ZMP support region at each time is a box in the foot frame: the support
foot in single support, and a box sliding from one foot to the other during
double support (a conservative inner part of the convex hull).
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class Step:
    t0: float          # start of single support
    swing: str         # "left" or "right"
    start: np.ndarray  # swing foot pose (x, y, yaw) at lift-off
    target: np.ndarray # footstep (x, y, yaw)
    support: np.ndarray
    last: bool = False  # no step follows (the robot stands after it)
    nominal: np.ndarray | None = None  # target before feedback adjustments


def _rot(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _lerp_pose(a, b, s):
    out = a + (b - a) * s
    out[2] = a[2] + np.arctan2(np.sin(b[2] - a[2]), np.cos(b[2] - a[2])) * s
    return out


class GaitPlanner:
    def __init__(
        self,
        left: np.ndarray,
        right: np.ndarray,
        step_time: float = 0.3,
        ds_time: float = 0.08,
        start_time: float = 0.6,
        foot_half: tuple[float, float] = (0.025, 0.010),
        foot_sep: float | None = None,
        max_step: tuple[float, float, float] = (0.05, 0.03, 0.3),
        zmp_inset: float = 0.0,
    ) -> None:
        self.feet = {"left": np.array(left, float), "right": np.array(right, float)}
        self.Ts = step_time
        self.Tds = ds_time
        self.Tss = step_time - ds_time
        self.t_start = start_time
        self.half = np.array(foot_half)
        self.sep = foot_sep if foot_sep is not None else float(np.linalg.norm(self.feet["left"][:2] - self.feet["right"][:2]))
        self.max_step = np.array(max_step)
        # The ZMP reference sits zmp_inset inward of the foot centre (less lateral sway)
        self.zmp_inset = zmp_inset
        self.cmd = np.zeros(3)
        self.stop_requested = False
        self.standing = False
        self.current: Step | None = None  # the started step
        self.k = 0                        # index of the next step to start
        self._zero_steps = 0
        self._stand_from = None           # time the final double support starts

    # --- footstep rule -------------------------------------------------------
    def _plan_step(self, k: int, feet: dict, cmd: np.ndarray, zero_steps: int, stop: bool) -> Step:
        swing = "right" if k % 2 == 0 else "left"
        sup = "left" if swing == "right" else "right"
        p = feet[sup]
        v = np.clip(cmd, -self.max_step / self.Ts, self.max_step / self.Ts)
        if stop:
            v = np.zeros(3)
        yaw = p[2] + v[2] * self.Ts
        sign = 1.0 if swing == "left" else -1.0
        lat = sign * self.sep
        # Sideways: the outward step carries the motion, the inward one stays at sep
        if v[1] * sign > 0:
            lat += 2.0 * v[1] * self.Ts
        off = _rot(yaw) @ np.array([v[0] * self.Ts, lat])
        target = np.array([p[0] + off[0], p[1] + off[1], yaw])
        last = stop and zero_steps >= 1
        return Step(t0=self.t_start + k * self.Ts, swing=swing, start=feet[swing].copy(), target=target, support=p.copy(), last=last)

    # --- timeline ------------------------------------------------------------
    def update(self, t: float, cmd) -> None:
        """Advance to time t with the velocity command (vx, vy, wz)."""
        self.cmd = np.asarray(cmd, float)
        if self.standing:
            return
        if self.current is not None and t >= self.current.t0 + self.Tss:
            # Landed
            self.feet[self.current.swing] = self.current.target.copy()
            if self.current.last:
                self.standing = True
                self._stand_from = self.current.t0 + self.Tss
                self.current = None
                return
        while t >= self.t_start + self.k * self.Ts:
            stop = self.stop_requested
            st = self._plan_step(self.k, self.feet, self.cmd, self._zero_steps, stop)
            self._zero_steps = self._zero_steps + 1 if stop else 0
            self.current = st
            self.k += 1
            if t >= st.t0 + self.Tss:
                self.feet[st.swing] = st.target.copy()

    def adjust_current(self, t: float, offset_xy, latest: float = 0.6, max_offset: float = 0.03) -> bool:
        """Moves the footstep of the swinging foot by offset_xy (world frame) from its
        nominal place, while the swing is before `latest` of its duration. The lateral
        offset never brings the feet closer than the nominal separation."""
        st = self.current
        if st is None or st.last or not (st.t0 <= t < st.t0 + latest * self.Tss):
            return False
        if st.nominal is None:
            st.nominal = st.target.copy()
        off = np.clip(np.asarray(offset_xy, float), -max_offset, max_offset)
        # In the support foot frame: keep the lateral distance >= nominal (no crossing)
        r = _rot(st.support[2])
        local = r.T @ off
        sign = 1.0 if st.swing == "left" else -1.0
        if local[1] * sign < 0.0:
            local[1] = 0.0
        off = r @ local
        st.target = st.nominal.copy()
        st.target[:2] += off
        return True

    def preview(self, t_end: float) -> list[Step]:
        """The started step and the planned ones that begin before t_end."""
        steps = []
        if self.standing:
            return steps
        feet = {k: v.copy() for k, v in self.feet.items()}
        if self.current is not None:
            steps.append(self.current)
            feet[self.current.swing] = self.current.target.copy()
            if self.current.last:
                return steps
        k, zero = self.k, self._zero_steps
        while self.t_start + k * self.Ts < t_end:
            st = self._plan_step(k, feet, self.cmd, zero, self.stop_requested)
            zero = zero + 1 if self.stop_requested else 0
            steps.append(st)
            feet[st.swing] = st.target.copy()
            k += 1
            if st.last:
                break
        return steps

    def support_boxes(self, times: np.ndarray, return_ref: bool = False):
        """Support box (center xy, yaw, half xy) at each time."""
        n = len(times)
        center = np.zeros((n, 2))
        yaw = np.zeros(n)
        half = np.zeros((n, 2))
        steps = self.preview(float(times[-1]) + self.Ts)
        stand_half = np.array([self.half[0], 0.5 * self.sep - 0.005])
        mid_now = _lerp_pose(self.feet["left"], self.feet["right"], 0.5)
        for i, tau in enumerate(times):
            box = None
            if not steps:
                box = (mid_now, stand_half)
            elif self.current is None and tau < steps[0].t0:
                # Initial double support: midpoint -> first support foot
                ramp = 0.5 * self.t_start
                s = np.clip((tau - (steps[0].t0 - ramp)) / ramp, 0.0, 1.0)
                box = (_lerp_pose(mid_now, steps[0].support, s), stand_half + (self.half - stand_half) * s)
            else:
                for st in steps:
                    if tau < st.t0 + self.Tss:
                        box = (st.support, self.half)
                        break
                    if tau < st.t0 + self.Ts:
                        s = (tau - st.t0 - self.Tss) / self.Tds
                        if st.last:
                            m = _lerp_pose(st.support, st.target, 0.5)
                            box = (_lerp_pose(st.support, m, s), self.half + (stand_half - self.half) * s)
                        else:
                            box = (_lerp_pose(st.support, st.target, s), self.half)
                        break
                if box is None:
                    st = steps[-1]
                    box = (_lerp_pose(st.support, st.target, 0.5), stand_half) if st.last else (st.target, self.half)
            center[i] = box[0][:2]
            yaw[i] = box[0][2]
            half[i] = box[1]
        if return_ref:
            # Reference: the box centre pulled toward the midline of the robot
            ref = center.copy()
            if self.zmp_inset > 0.0:
                mid = _lerp_pose(self.feet["left"], self.feet["right"], 0.5)
                for i in range(n):
                    c, s_ = np.cos(yaw[i]), np.sin(yaw[i])
                    lat = -s_ * (center[i, 0] - mid[0]) + c * (center[i, 1] - mid[1])
                    shift = -np.sign(lat) * min(self.zmp_inset, abs(lat))
                    ref[i] += shift * np.array([-s_, c])
            return center, yaw, half, ref
        return center, yaw, half

    def foot_poses(self, t: float, height: float):
        """Planned pose of each foot at t: (x, y, z, yaw) and whether it is in contact."""
        out = {}
        for side in ("left", "right"):
            p = self.feet[side]
            out[side] = (np.array([p[0], p[1], 0.0, p[2]]), True)
        st = self.current
        if st is not None and st.t0 <= t < st.t0 + self.Tss:
            tau = (t - st.t0) / self.Tss
            # Horizontal: minimum-jerk profile, done slightly before touch-down
            u = np.clip(tau / 0.85, 0.0, 1.0)
            s = u**3 * (10 - 15 * u + 6 * u * u)
            xy = _lerp_pose(st.start, st.target, s)
            z = height * 0.5 * (1.0 - np.cos(2.0 * np.pi * tau))
            out[st.swing] = (np.array([xy[0], xy[1], z, xy[2]]), False)
        elif st is not None and t >= st.t0 + self.Tss:
            # Landed (update() may not have run yet for this time)
            p = st.target
            out[st.swing] = (np.array([p[0], p[1], 0.0, p[2]]), True)
        return out
