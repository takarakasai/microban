# SPDX-License-Identifier: GPL-3.0-or-later
"""Linear MPC of the CoM on the cart-table (linear inverted pendulum) model.

Per axis the state is s = (c, dc, ddc) and the input is the CoM jerk, held for
dt (Kajita's preview control, Wieber's MPC form). The ZMP is
p = c - (h / g) ddc. Over the horizon of N steps the QP is (condensed):

    min_U  q/2 ||Z - Zref||^2 + r/2 ||U||^2 + qv/2 ||V - Vref||^2
    s.t.   the ZMP of step k lies in the support box k (rotated by its yaw)

with U = (Ux, Uy) the jerks of both axes (2N variables). The support boxes
couple x and y when a box is rotated (a turning footstep), so both axes go in
one QP. The box rows are soft constraints with an exact (L1) penalty: they
hold whenever they can and the solve never fails, e.g. after a push. The QP
is solved with daqp_rs (misa_qp.Daqp), hot-started from the previous tick.
"""

import numpy as np

G = 9.81


class LipmMpc:
    def __init__(
        self,
        com_height: float,
        dt: float = 0.02,
        horizon: int = 50,
        w_zmp: float = 1.0,
        w_jerk: float = 1e-6,
        w_vel: float = 1e-2,
        box_w: float = 1e3,
        box_rho: float = 1e-3,
    ) -> None:
        from misa_qp import Daqp

        self.dt = dt
        self.N = N = horizon
        self.h = com_height
        a = np.array([[1.0, dt, dt * dt / 2], [0.0, 1.0, dt], [0.0, 0.0, 1.0]])
        b = np.array([dt**3 / 6, dt * dt / 2, dt])
        self.A, self.B = a, b
        cz = np.array([1.0, 0.0, -com_height / G])
        cv = np.array([0.0, 1.0, 0.0])
        # Z = Pzs s0 + Pzu U, V = Pvs s0 + Pvu U   (samples k = 1..N)
        self.Pzs = np.zeros((N, 3))
        self.Pvs = np.zeros((N, 3))
        self.Pzu = np.zeros((N, N))
        self.Pvu = np.zeros((N, N))
        ak = np.eye(3)
        powers = []
        for k in range(N):
            powers.append(ak.copy())  # A^k
            ak = a @ ak
            self.Pzs[k] = cz @ ak
            self.Pvs[k] = cv @ ak
        for k in range(N):
            for j in range(k + 1):
                ab = powers[k - j] @ b
                self.Pzu[k, j] = cz @ ab
                self.Pvu[k, j] = cv @ ab
        self.w_zmp, self.w_jerk, self.w_vel = w_zmp, w_jerk, w_vel
        h1 = w_zmp * self.Pzu.T @ self.Pzu + w_vel * self.Pvu.T @ self.Pvu + w_jerk * np.eye(N)
        self.H = np.zeros((2 * N, 2 * N))
        self.H[:N, :N] = h1
        self.H[N:, N:] = h1
        self._a = np.zeros((2 * N, 2 * N))
        self._bu = np.zeros(2 * N)
        self._bl = np.zeros(2 * N)
        self._soft_rho = np.full(2 * N, box_rho)
        self._soft_w = np.full(2 * N, box_w)
        self._f = np.zeros(2 * N)
        self.qp = Daqp()

        # Latest solve
        self.exit = None
        self.iterations = 0
        self.qp_ns = 0
        self.U = np.zeros(2 * N)
        self.Z = np.zeros((N, 2))
        self.C = np.zeros((N, 2))

    def solve(self, sx, sy, center, yaw, half, vel_ref=None, ref=None):
        """One MPC solve.

        sx, sy: current state (c, dc, ddc) per axis.
        center (N, 2), yaw (N,), half (N, 2): support box of each sample k = 1..N.
        vel_ref (N, 2): reference CoM velocity (optional).
        Returns the jerks (ux, uy) of the first step.
        """
        N = self.N
        zs_x = self.Pzs @ sx
        zs_y = self.Pzs @ sy
        if vel_ref is None:
            vel_ref = np.zeros((N, 2))
        if ref is None:
            ref = center
        f = self._f
        pzt = self.Pzu.T
        pvt = self.Pvu.T
        f[:N] = self.w_zmp * pzt @ (zs_x - ref[:, 0]) + self.w_vel * pvt @ (self.Pvs @ sx - vel_ref[:, 0])
        f[N:] = self.w_zmp * pzt @ (zs_y - ref[:, 1]) + self.w_vel * pvt @ (self.Pvs @ sy - vel_ref[:, 1])

        # Box rows in the box frame: R(yaw)^T (Z - center) within +-half
        c, s = np.cos(yaw), np.sin(yaw)
        a = self._a
        a[:N, :N] = c[:, None] * self.Pzu
        a[:N, N:] = s[:, None] * self.Pzu
        a[N:, :N] = -s[:, None] * self.Pzu
        a[N:, N:] = c[:, None] * self.Pzu
        dx = zs_x - center[:, 0]
        dy = zs_y - center[:, 1]
        off_l = c * dx + s * dy   # local x of the free response
        off_t = -s * dx + c * dy  # local y
        self._bu[:N] = half[:, 0] - off_l
        self._bl[:N] = -half[:, 0] - off_l
        self._bu[N:] = half[:, 1] - off_t
        self._bl[N:] = -half[:, 1] - off_t

        self.exit = self.qp.solve(self.H, f, a, self._bu, self._bl, self._soft_rho, self._soft_w)
        self.iterations = self.qp.iterations
        self.qp_ns = self.qp.total_ns
        if self.exit in ("optimal", "optimal_inexact"):
            self.U = np.array(self.qp.x)
        else:
            # Keep the previous plan, shifted by one step
            self.U = np.concatenate([self.U[1:N], [0.0], self.U[N + 1:], [0.0]])
        ux, uy = self.U[:N], self.U[N:]
        self.Z[:, 0] = zs_x + self.Pzu @ ux
        self.Z[:, 1] = zs_y + self.Pzu @ uy
        return float(ux[0]), float(uy[0])

    def step(self, s, u):
        """The state one dt later under jerk u."""
        return self.A @ s + self.B * u

