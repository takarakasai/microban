# SPDX-License-Identifier: GPL-3.0-or-later
"""Whole-body inverse-dynamics QP (torque control) on daqp_rs — simulation study.

Given the contact feet and task accelerations, solve for the joint
accelerations qdd and the contact wrenches lam (force + moment at each contact
foot site, world frame):

    min   sum_t w_t ||A_t qdd - b_t||^2 + w_lam ||lam - lam_ref||^2 + reg
    s.t.  M_b qdd + h_b = J_c,b^T lam                (floating base: no actuator)
          J_c qdd = -Jdot_c qd                        (contact feet do not move)
          fz >= 0, |fx|, |fy| <= mu fz, centre of pressure inside the foot
          tau_min <= M_j qdd + h_j - J_c,j^T lam <= tau_max

and return the joint torques tau = M_j qdd + h_j - J_c,j^T lam. Dynamics terms
come from a MuJoCo model of the robot (mass matrix, bias forces, Jacobians), so
this is the idealised setting (exact model and full state) used to test whether
force-based running works with torque-controlled joints.
"""

import mujoco
import numpy as np


class Wbc:
    def __init__(self, model: mujoco.MjModel, foot_sites=("left_foot", "right_foot"),
                 foot_half=(0.035, 0.018), mu: float = 0.6, w_lam: float = 1e-3) -> None:
        from misa_qp import Daqp

        self.m = model
        self.nv = model.nv
        self.sites = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, s) for s in foot_sites]
        self.site_body = [model.site_bodyid[s] for s in self.sites]
        self.act_dof = np.array([model.jnt_dofadr[model.actuator_trnid[i, 0]] for i in range(model.nu)])
        self.half = foot_half
        self.mu = mu
        self.w_lam = w_lam
        self._qps = {}
        self._Daqp = Daqp
        self.exit = None
        self.iterations = 0
        self.M = np.zeros((self.nv, self.nv))
        self.lam = None

    def site_jac(self, data, k):
        jp = np.zeros((3, self.nv))
        jr = np.zeros((3, self.nv))
        mujoco.mj_jacSite(self.m, data, jp, jr, self.sites[k])
        return np.vstack([jp, jr])

    def site_jacdot_qd(self, data, k):
        jp = np.zeros((3, self.nv))
        jr = np.zeros((3, self.nv))
        mujoco.mj_jacDot(self.m, data, jp, jr, data.site_xpos[self.sites[k]], self.site_body[k])
        return np.concatenate([jp @ data.qvel, jr @ data.qvel])

    def solve(self, data, contacts, tasks, lam_ref, tau_lim):
        """contacts: indices of the feet in contact; tasks: list of (A, b, w);
        lam_ref: (6 * len(contacts),); tau_lim: (lo, hi) per actuator. Returns tau (nu,)."""
        nv = self.nv
        mujoco.mj_fullM(self.m, data, self.M)
        h = data.qfrc_bias.copy()
        nc = len(contacts)
        nl = 6 * nc
        n = nv + nl
        Jc = np.vstack([self.site_jac(data, k) for k in contacts]) if nc else np.zeros((0, nv))
        H = np.zeros((n, n))
        f = np.zeros(n)
        for A, b, w in tasks:
            H[:nv, :nv] += w * A.T @ A
            f[:nv] -= w * A.T @ b
        H[:nv, :nv] += 1e-4 * np.eye(nv)
        if nc:
            H[nv:, nv:] += (self.w_lam + 1e-6) * np.eye(nl)
            f[nv:] -= self.w_lam * lam_ref
        rows, lo, hi = [], [], []
        # Floating base dynamics (equality)
        r = np.zeros((6, n))
        r[:, :nv] = self.M[:6]
        if nc:
            r[:, nv:] = -Jc[:, :6].T
        rows.append(r)
        lo.append(-h[:6])
        hi.append(-h[:6])
        # Contact feet: no acceleration (equality)
        for i, k in enumerate(contacts):
            r = np.zeros((6, n))
            r[:, :nv] = Jc[6 * i:6 * i + 6]
            rows.append(r)
            b = -self.site_jacdot_qd(data, k)
            lo.append(b)
            hi.append(b)
        # Unilateral contact, friction, centre of pressure
        inf = 1e30
        hx, hy = self.half
        for i in range(nc):
            o = nv + 6 * i
            fx, fy, fz, mx, my, mz = range(o, o + 6)
            spec = [({fz: 1.0}, 0.0, inf),
                    ({fx: 1.0, fz: -self.mu}, -inf, 0.0), ({fx: 1.0, fz: self.mu}, 0.0, inf),
                    ({fy: 1.0, fz: -self.mu}, -inf, 0.0), ({fy: 1.0, fz: self.mu}, 0.0, inf),
                    ({mx: 1.0, fz: -hy}, -inf, 0.0), ({mx: 1.0, fz: hy}, 0.0, inf),
                    ({my: 1.0, fz: -hx}, -inf, 0.0), ({my: 1.0, fz: hx}, 0.0, inf),
                    ({mz: 1.0, fz: -0.01}, -inf, 0.0), ({mz: 1.0, fz: 0.01}, 0.0, inf)]
            r = np.zeros((len(spec), n))
            for j, (coef, l_, u_) in enumerate(spec):
                for c, v in coef.items():
                    r[j, c] = v
                lo.append(np.array([l_]))
                hi.append(np.array([u_]))
            rows.append(r)
        # Torque limits
        ad = self.act_dof
        r = np.zeros((len(ad), n))
        r[:, :nv] = self.M[ad]
        if nc:
            r[:, nv:] = -Jc[:, ad].T
        rows.append(r)
        lo.append(tau_lim[0] - h[ad])
        hi.append(tau_lim[1] - h[ad])
        A = np.vstack(rows)
        bl = np.concatenate(lo)
        bu = np.concatenate(hi)
        qp = self._qps.setdefault(nc, self._Daqp())
        self.exit = qp.solve(H, f, A, bu, bl)
        self.iterations = qp.iterations
        if self.exit not in ("optimal", "optimal_inexact"):
            return None
        z = np.asarray(qp.x)
        qdd, lam = z[:nv], z[nv:]
        self.lam = lam
        self.qdd = qdd
        tau = self.M[ad] @ qdd + h[ad]
        if nc:
            tau -= Jc[:, ad].T @ lam
        return tau
