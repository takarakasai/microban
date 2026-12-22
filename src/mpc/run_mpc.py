# SPDX-License-Identifier: GPL-3.0-or-later
"""Horizontal MPC for running: footsteps and ZMP with flight phases.

With the vertical force profile fz(t) and height z(t) of the hop plan, the
horizontal CoM dynamics per axis is a time-varying inverted pendulum

    ddx = w(t)^2 (x - p),   w(t)^2 = fz(t) / (m z(t))     in stance
    ddx = 0                                               in flight

with p the ZMP (centre of pressure). In stance p must lie in the stance foot's
box around its footstep F_j; the footsteps of the stances that have not
started yet are decision variables, so the MPC places the feet (capture-step
behaviour) as well as moving the ZMP inside the foot. Per step the dynamics is
discretised exactly (cosh/sinh), condensed over the horizon, and the QP is
solved with daqp_rs (misa_qp.Daqp):

    vars:  p_x (N), p_y (N), F_x (M), F_y (M)
    min    wv ||V - v_ref||^2 + wz ||p - F||^2 + wf ||F - F_nom||^2 + wr ||p||^2 (flight)
    s.t.   |p_k - F_j(k)| <= half (stance steps), footstep spacing limits
"""

import numpy as np


class RunMpc:
    def __init__(self, dt: float = 0.02, horizon: int = 25, foot_half=(0.02, 0.01),
                 w_vel: float = 1.0, w_zmp: float = 1e-2, w_foot: float = 1e-2, w_pos: float = 0.0) -> None:
        from misa_qp import Daqp

        self.dt = dt
        self.N = horizon
        self.half = np.asarray(foot_half, float)
        self.w_vel, self.w_zmp, self.w_foot, self.w_pos = w_vel, w_zmp, w_foot, w_pos
        self.qp = Daqp()
        self.exit = None
        self.iterations = 0
        self.qp_ns = 0
        self.P = None
        self.F = None
        self.X = None
        self.V = None

    def solve(self, x0, v0, w2, stance_of, footsteps_fixed, n_free, f_nom, v_ref, sep_bounds=None, sides=None, halves=None):
        """
        x0, v0: CoM (x, y) position and velocity.
        w2 (N,): omega^2 of each step (0 in flight).
        stance_of (N,): index j of the footstep the step stands on (-1 in flight);
            j < len(footsteps_fixed) are fixed footsteps, the next n_free are variables.
        footsteps_fixed: list of (x, y). f_nom (n_free, 2): nominal free footsteps.
        v_ref (N, 2): reference CoM velocity at samples 1..N.
        sep_bounds: (lat_min, lat_max) for |y_j - y_{j-1}| between consecutive footsteps, with
            sides[j] = +1 (left) / -1 (right) for all footsteps (fixed then free); a side of 0
            (both feet) has no spacing row.
        halves: per footstep half sizes (x, y) of the ZMP box (default foot_half).
        Returns (first-step ZMP (x, y), free footsteps (n_free, 2)).
        """
        N, dt = self.N, self.dt
        nf = len(footsteps_fixed)
        M = n_free
        nv = 2 * N + 2 * M
        # Per axis: state (x, v); X_{k+1} = A_k X_k + B_k p_k
        As, Bs = [], []
        for k in range(N):
            if w2[k] > 1e-9:
                w = np.sqrt(w2[k])
                ch, sh = np.cosh(w * dt), np.sinh(w * dt)
                As.append(np.array([[ch, sh / w], [w * sh, ch]]))
                Bs.append(np.array([1.0 - ch, -w * sh]))
            else:
                As.append(np.array([[1.0, dt], [0.0, 1.0]]))
                Bs.append(np.zeros(2))
        # Condensed: X_k = Phi_k x0 + sum_j G_kj p_j  (k = 1..N)
        Phi = np.zeros((N, 2, 2))
        Gm = np.zeros((N, 2, N))
        cur = np.eye(2)
        gcur = np.zeros((2, N))
        for k in range(N):
            cur = As[k] @ cur
            gcur = As[k] @ gcur
            gcur[:, k] += Bs[k]
            Phi[k] = cur
            Gm[k] = gcur
        Gv = Gm[:, 1, :]
        Gx = Gm[:, 0, :]
        H = np.zeros((nv, nv))
        f = np.zeros(nv)
        rows_a, rows_bu, rows_bl = [], [], []
        for ax in range(2):
            xs = np.array([x0[ax], v0[ax]])
            free = Phi @ xs  # (N, 2)
            sp = slice(ax * N, (ax + 1) * N)
            # Velocity tracking
            H[sp, sp] += self.w_vel * Gv.T @ Gv
            f[sp] += self.w_vel * Gv.T @ (free[:, 1] - v_ref[:, ax])
            # ZMP near its footstep (stance) / small (flight)
            for k in range(N):
                j = stance_of[k]
                ik = ax * N + k
                if j < 0:
                    H[ik, ik] += 1e-6
                    continue
                H[ik, ik] += self.w_zmp
                if j < nf:
                    f[ik] -= self.w_zmp * footsteps_fixed[j][ax]
                else:
                    jf = 2 * N + ax * M + (j - nf)
                    H[ik, jf] -= self.w_zmp
                    H[jf, ik] -= self.w_zmp
                    H[jf, jf] += self.w_zmp
                # Box: -half <= p_k - F_j <= half
                hj = self.half[ax] if halves is None else halves[j][ax]
                row = np.zeros(nv)
                row[ik] = 1.0
                if j < nf:
                    c = footsteps_fixed[j][ax]
                    rows_a.append(row)
                    rows_bu.append(c + hj)
                    rows_bl.append(c - hj)
                else:
                    row[2 * N + ax * M + (j - nf)] = -1.0
                    rows_a.append(row)
                    rows_bu.append(hj)
                    rows_bl.append(-hj)
            for jj in range(M):
                jf = 2 * N + ax * M + jj
                H[jf, jf] += self.w_foot
                f[jf] -= self.w_foot * f_nom[jj][ax]
        # Lateral spacing between consecutive footsteps: lat_min <= s_j (y_j - y_{j-1}) <= lat_max
        if sep_bounds is not None and M > 0:
            for jj in range(M):
                j = nf + jj
                row = np.zeros(nv)
                s = sides[j]
                if s == 0 or sides[j - 1] == 0:
                    continue
                row[2 * N + M + jj] = s
                if j - 1 >= nf:
                    row[2 * N + M + jj - 1] = -s
                    const = 0.0
                else:
                    const = -s * footsteps_fixed[j - 1][1]
                rows_a.append(row)
                rows_bu.append(sep_bounds[1] - const)
                rows_bl.append(sep_bounds[0] - const)
        a = np.array(rows_a) if rows_a else np.zeros((0, nv))
        bu = np.array(rows_bu)
        bl = np.array(rows_bl)
        rho = np.full(len(bu), 1e-3)
        wsoft = np.full(len(bu), 1e3)
        self.exit = self.qp.solve(H, f, a, bu, bl, rho, wsoft)
        self.iterations = self.qp.iterations
        self.qp_ns = self.qp.total_ns
        if self.exit not in ("optimal", "optimal_inexact"):
            raise RuntimeError(f"run MPC: {self.exit}")
        z = np.array(self.qp.x)
        px, py = z[:N], z[N:2 * N]
        F = np.stack([z[2 * N:2 * N + M], z[2 * N + M:]], axis=1) if M else np.zeros((0, 2))
        self.P = np.stack([px, py], axis=1)
        self.F = F
        self.X = np.stack([Phi[:, 0, :] @ np.array([x0[0], v0[0]]) + Gx @ px,
                           Phi[:, 0, :] @ np.array([x0[1], v0[1]]) + Gx @ py], axis=1)
        self.V = np.stack([Phi[:, 1, :] @ np.array([x0[0], v0[0]]) + Gv @ px,
                           Phi[:, 1, :] @ np.array([x0[1], v0[1]]) + Gv @ py], axis=1)
        self._A0, self._B0 = As[0], Bs[0]
        return self.P[0].copy(), F

    def step(self, x, v, p):
        """(x, y) state one dt later with ZMP p over the first step."""
        nx = np.zeros(2)
        nvv = np.zeros(2)
        for ax in range(2):
            s = self._A0 @ np.array([x[ax], v[ax]]) + self._B0 * p[ax]
            nx[ax], nvv[ax] = s
        return nx, nvv
