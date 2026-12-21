# SPDX-License-Identifier: GPL-3.0-or-later
"""Point-mass (centroidal) MPC with contact forces, for hopping and running.

The CoM is a point mass m driven by the ground reaction force f = (fx, fy, fz)
(the sum over the feet in contact) and gravity:

    v+ = v + (f / m + g) dt,   p+ = p + v dt + (f / m + g) dt^2 / 2

The contact schedule is given: in stance the force is unilateral and inside
the friction pyramid (0 <= fz <= fz_max, |fx|, |fy| <= mu fz), in flight it is
zero. Unlike the cart-table model this covers flight phases. Per step the
decision is the force (3 variables), condensed over the horizon:

    min  sum_k wp ||p_k - p_ref_k||^2 + wv ||v_k - v_ref_k||^2 + wf ||f_k - f_ref_k||^2
    s.t. contact / friction rows per step

and solved with daqp_rs (misa_qp.Daqp), hot-started from the previous tick.
"""

import numpy as np

G = 9.81


class CentroidalMpc:
    def __init__(
        self,
        mass: float,
        dt: float = 0.02,
        horizon: int = 25,
        mu: float = 0.6,
        fz_max_factor: float = 5.0,
        w_pos: tuple[float, float, float] = (1e3, 1e3, 1e4),
        w_vel: tuple[float, float, float] = (10.0, 10.0, 10.0),
        w_force: float = 1e-2,
    ) -> None:
        from misa_qp import Daqp

        self.m = mass
        self.dt = dt
        self.N = N = horizon
        self.mu = mu
        self.fz_max = fz_max_factor * mass * G
        # Per axis (double integrator): x = (p, v), input a = f / m (+ g on z)
        a = np.array([[1.0, dt], [0.0, 1.0]])
        b = np.array([dt * dt / 2, dt])
        pw = [np.eye(2)]
        for _ in range(N):
            pw.append(a @ pw[-1])
        # X_k (k = 1..N) = A^k x0 + sum_{j<k} A^(k-1-j) B u_j
        self.Sx = np.array([pw[k + 1] for k in range(N)])            # (N, 2, 2)
        self.Su = np.zeros((N, 2, N))
        for k in range(N):
            for j in range(k + 1):
                self.Su[k, :, j] = pw[k - j] @ b
        self.Pp = self.Su[:, 0, :] / mass   # position per unit force
        self.Pv = self.Su[:, 1, :] / mass   # velocity per unit force
        self.wp = np.asarray(w_pos, float)
        self.wv = np.asarray(w_vel, float)
        self.wf = w_force
        n = 3 * N
        # Variables ordered per axis: [fx_0..fx_N-1, fy_..., fz_...]
        self.H = np.zeros((n, n))
        for ax in range(3):
            blk = self.wp[ax] * self.Pp.T @ self.Pp + self.wv[ax] * self.Pv.T @ self.Pv + self.wf * np.eye(N)
            self.H[ax * N:(ax + 1) * N, ax * N:(ax + 1) * N] = blk
        # Constraint rows per step: fz bounds, fx +- mu fz, fy +- mu fz (5 rows)
        m_rows = 5 * N
        self._a = np.zeros((m_rows, n))
        for k in range(N):
            r = 5 * k
            self._a[r, 2 * N + k] = 1.0
            self._a[r + 1, k] = 1.0
            self._a[r + 1, 2 * N + k] = -mu
            self._a[r + 2, k] = 1.0
            self._a[r + 2, 2 * N + k] = mu
            self._a[r + 3, N + k] = 1.0
            self._a[r + 3, 2 * N + k] = -mu
            self._a[r + 4, N + k] = 1.0
            self._a[r + 4, 2 * N + k] = mu
        self._bu = np.zeros(m_rows)
        self._bl = np.zeros(m_rows)
        self._f = np.zeros(n)
        self.qp = Daqp()
        self.exit = None
        self.iterations = 0
        self.qp_ns = 0
        self.F = np.zeros((N, 3))
        self.P = np.zeros((N, 3))
        self.V = np.zeros((N, 3))

    def solve(self, p0, v0, contact, p_ref, v_ref, f_ref):
        """p0, v0: CoM state; contact (N,) bool for steps 0..N-1; p_ref, v_ref (N, 3) for
        samples 1..N; f_ref (N, 3). Returns the force for the first step."""
        N = self.N
        f = self._f
        g_acc = np.array([0.0, 0.0, -G])
        for ax in range(3):
            x0 = np.array([p0[ax], v0[ax]])
            free = self.Sx @ x0 + (self.Su.sum(axis=2) * g_acc[ax])  # (N, 2) with gravity
            ep = free[:, 0] - p_ref[:, ax]
            ev = free[:, 1] - v_ref[:, ax]
            f[ax * N:(ax + 1) * N] = (self.wp[ax] * self.Pp.T @ ep + self.wv[ax] * self.Pv.T @ ev
                                      - self.wf * f_ref[:, ax])
        inf = 1e30
        for k in range(N):
            r = 5 * k
            if contact[k]:
                self._bl[r], self._bu[r] = 0.0, self.fz_max
                self._bl[r + 1], self._bu[r + 1] = -inf, 0.0
                self._bl[r + 2], self._bu[r + 2] = 0.0, inf
                self._bl[r + 3], self._bu[r + 3] = -inf, 0.0
                self._bl[r + 4], self._bu[r + 4] = 0.0, inf
            else:
                # No force in flight: fz = 0 (then the friction rows give fx = fy = 0)
                self._bl[r], self._bu[r] = 0.0, 0.0
                self._bl[r + 1], self._bu[r + 1] = -inf, 0.0
                self._bl[r + 2], self._bu[r + 2] = 0.0, inf
                self._bl[r + 3], self._bu[r + 3] = -inf, 0.0
                self._bl[r + 4], self._bu[r + 4] = 0.0, inf
        self.exit = self.qp.solve(self.H, f, self._a, self._bu, self._bl)
        self.iterations = self.qp.iterations
        self.qp_ns = self.qp.total_ns
        if self.exit in ("optimal", "optimal_inexact"):
            x = np.array(self.qp.x)
            self.F = np.stack([x[:N], x[N:2 * N], x[2 * N:]], axis=1)
        else:
            self.F = np.vstack([self.F[1:], f_ref[-1:]])
        for ax in range(3):
            x0 = np.array([p0[ax], v0[ax]])
            free = self.Sx @ x0 + self.Su.sum(axis=2) * g_acc[ax]
            self.P[:, ax] = free[:, 0] + self.Pp @ self.F[:, ax]
            self.V[:, ax] = free[:, 1] + self.Pv @ self.F[:, ax]
        return self.F[0].copy()

    def step(self, p, v, force):
        """State one dt later under the force."""
        a = force / self.m + np.array([0.0, 0.0, -G])
        return p + v * self.dt + a * self.dt * self.dt / 2, v + a * self.dt
