# SPDX-License-Identifier: GPL-3.0-or-later
"""Single-rigid-body MPC with contact forces: CoM and body rotation, for running.

The point-mass MPC (centroidal_mpc.py) ignores how the contact force turns the
body: a push that does not pass through the CoM pitches the robot. Here the
robot is one rigid body (mass m, rotational inertia diag(Ixx, Iyy) about the
CoM) with small roll/pitch angles theta = (roll, pitch):

    m p''     = f + m g
    I theta'' = (c - p) x f + mc        (x and y components)

f is the ground reaction force at the contact point c (the stance foot, or the
midpoint of both feet), mc the moment the foot plate can add (centre of
pressure inside the foot: |mc_x| <= hy fz, |mc_y| <= hx fz). The lever arm is
taken along the reference CoM path (c - p_ref), which makes the dynamics linear
(time-varying), as in the convex MPC of Di Carlo et al. 2018. Per step the
decision is u = (fx, fy, fz, mc_x, mc_y); flight steps force u = 0. Condensed over
the horizon:

    min  sum_k ||W (x_k - x_ref_k)||^2 + wf ||u_k - u_ref_k||^2
    s.t. 0 <= fz <= fz_max, |fx|, |fy| <= mu fz, CoP rows, u = 0 in flight

with the state x = (p, v, theta, omega) (10), solved with daqp_rs
(misa_qp.Daqp), hot-started from the previous tick.
"""

import numpy as np

G = 9.81
NX = 10   # p(3) v(3) theta(2) omega(2)
NU = 5    # f(3) mc(2)


class SrbMpc:
    def __init__(
        self,
        mass: float,
        inertia: tuple[float, float] = (6.0e-3, 4.8e-3),
        dt: float = 0.02,
        horizon: int = 25,
        mu: float = 0.6,
        fz_max_factor: float = 5.0,
        w_pos: tuple[float, float, float] = (1e2, 1e2, 1e4),
        w_vel: tuple[float, float, float] = (10.0, 10.0, 10.0),
        w_theta: float = 1e3,
        w_omega: float = 1.0,
        w_force: float = 1e-2,
        w_moment: float = 10.0,
    ) -> None:
        from misa_qp import Daqp

        self.m = mass
        self.I = np.asarray(inertia, float)
        self.dt = dt
        self.N = horizon
        self.mu = mu
        self.fz_max = fz_max_factor * mass * G
        self.wx = np.concatenate([w_pos, w_vel, [w_theta] * 2, [w_omega] * 2])
        self.wu = np.array([w_force] * 3 + [w_moment] * 2)
        self.qp = Daqp()
        self.exit = None
        self.iterations = 0
        self.U = np.zeros((horizon, NU))
        self.X = np.zeros((horizon, NX))   # states 1..N

    def _matrices(self, lever):
        """A (NX x NX) and B_k (NX x NU) per step for the lever arms (N, 3) = c - p_ref."""
        dt, m, I = self.dt, self.m, self.I
        A = np.eye(NX)
        A[0:3, 3:6] = dt * np.eye(3)
        A[6:8, 8:10] = dt * np.eye(2)
        Bs = np.zeros((self.N, NX, NU))
        for k in range(self.N):
            rx, ry, rz = lever[k]
            # angular acceleration per input: tau_x = ry fz - rz fy + mcx, tau_y = rz fx - rx fz + mcy
            T = np.array([[0.0, -rz, ry, 1.0, 0.0],
                          [rz, 0.0, -rx, 0.0, 1.0]]) / I[:, None]
            L = np.zeros((3, NU))
            L[:, :3] = np.eye(3) / m
            B = np.zeros((NX, NU))
            B[0:3] = 0.5 * dt * dt * L
            B[3:6] = dt * L
            B[6:8] = 0.5 * dt * dt * T
            B[8:10] = dt * T
            Bs[k] = B
        d = np.zeros(NX)
        d[2] = -0.5 * G * dt * dt
        d[5] = -G * dt
        return A, Bs, d

    def solve(self, x0, contact, contact_point, half, x_ref, u_ref, p_ref):
        """x0 (NX,); contact (N,) bool for steps 0..N-1; contact_point (N, 3); half (N, 2)
        CoP half sizes (x, y); x_ref (N, NX) for states 1..N; u_ref (N, NU); p_ref (N, 3)
        reference CoM at steps 0..N-1 (for the lever arms). Returns u for the first step."""
        N = self.N
        A, Bs, d = self._matrices(np.asarray(contact_point) - np.asarray(p_ref))
        n = NU * N
        # X_{k+1} = A X_k + B_k u_k + d  ->  X = Sx x0 + Su U + Sd
        Su = np.zeros((N, NX, n))
        Sx = np.zeros((N, NX))
        x = np.asarray(x0, float)
        acc = np.zeros((NX, n))
        for k in range(N):
            x = A @ x + d
            acc = A @ acc
            acc[:, NU * k:NU * (k + 1)] += Bs[k]
            Sx[k] = x
            Su[k] = acc
        Su2 = Su.reshape(N * NX, n)
        w = np.tile(self.wx, N)
        e0 = Sx.reshape(-1) - np.asarray(x_ref).reshape(-1)
        wu = np.tile(self.wu, N)
        H = Su2.T @ (w[:, None] * Su2) + np.diag(wu)
        f = Su2.T @ (w * e0) - wu * np.asarray(u_ref).reshape(-1)
        # Rows per step: fz bounds, 4 friction, 4 CoP
        rows, bu, bl = [], [], []
        inf = 1e30
        for k in range(N):
            o = NU * k
            r = np.zeros((9, n))
            r[0, o + 2] = 1.0
            r[1, o + 0], r[1, o + 2] = 1.0, -self.mu
            r[2, o + 0], r[2, o + 2] = 1.0, self.mu
            r[3, o + 1], r[3, o + 2] = 1.0, -self.mu
            r[4, o + 1], r[4, o + 2] = 1.0, self.mu
            hx, hy = half[k]
            r[5, o + 3], r[5, o + 2] = 1.0, -hy
            r[6, o + 3], r[6, o + 2] = 1.0, hy
            r[7, o + 4], r[7, o + 2] = 1.0, -hx
            r[8, o + 4], r[8, o + 2] = 1.0, hx
            rows.append(r)
            top = self.fz_max if contact[k] else 0.0
            bu += [top, 0.0, inf, 0.0, inf, 0.0, inf, 0.0, inf]
            bl += [0.0, -inf, 0.0, -inf, 0.0, -inf, 0.0, -inf, 0.0]
        a = np.vstack(rows)
        self.exit = self.qp.solve(H, f, a, np.array(bu), np.array(bl))
        self.iterations = self.qp.iterations
        if self.exit in ("optimal", "optimal_inexact"):
            self.U = np.asarray(self.qp.x).reshape(N, NU)
        else:
            self.U = np.vstack([self.U[1:], np.asarray(u_ref)[-1:]])
        self.X = (Sx.reshape(-1) + Su2 @ self.U.reshape(-1)).reshape(N, NX)
        self._A, self._B0, self._d = A, Bs[0], d
        return self.U[0].copy()

    def step(self, x, u):
        """State one dt later under u (with the first step's lever arm)."""
        return self._A @ x + self._B0 @ u + self._d
