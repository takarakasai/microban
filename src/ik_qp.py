# SPDX-License-Identifier: GPL-3.0-or-later
"""Swappable QP backend for placo's KinematicsSolver.

placo builds and solves its IK QP internally (eiquadprog). DaqpKinematics
rebuilds the same QP from the placo tasks and solves it with daqp_rs (the
Rust DAQP port of misa-qp, via its Python bindings):

    min_dq  sum_soft w ||A dq - b||^2 + reg ||dq||^2
    s.t.    A dq = b                  for hard tasks
            q_min - q <= dq <= q_max - q   for every actuated joint (soft rows)

The joint limits are soft constraints with an exact (L1) penalty: they hold
whenever they can, and the solve cannot become infeasible when a hard task
pushes against a limit. The solver object is kept between ticks, so each
tick is hot-started from the previous tick's active set.

Select the backend with the environment variable MICROBAN_IK_BACKEND
("placo", the default, or "daqp").
"""

import os
import time

import numpy as np

_INF = 1e30


class DaqpKinematics:
    """Solves the IK QP of a placo KinematicsSolver's tasks with daqp_rs."""

    def __init__(
        self,
        robot,
        placo_solver=None,
        regularization: float = 1e-8,
        limit_rho: float = 1e-4,
        limit_w: float = 1e4,
    ) -> None:
        from misa_qp import Daqp

        self.robot = robot
        # Fallback when daqp_rs does not return a solution.
        self.placo_solver = placo_solver
        self.regularization = regularization
        self._hard: list = []
        self._soft: list = []
        self._sqrt_w: list[float] = []
        self._qp = Daqp()

        nv = robot.model.nv
        self.nv = nv
        names = list(robot.joint_names())
        self._q_idx = np.array([robot.get_joint_offset(n) for n in names])
        self._v_idx = np.array([robot.get_joint_v_offset(n) for n in names])
        lims = np.array([robot.get_joint_limits(n) for n in names])
        self._q_min = lims[:, 0].copy()
        self._q_max = lims[:, 1].copy()
        self._a_lim = np.zeros((len(names), nv))
        self._a_lim[np.arange(len(names)), self._v_idx] = 1.0
        self._limit_rho = limit_rho
        self._limit_w = limit_w
        self._soft_rho = None
        self._soft_w = None
        self._zero_qd = np.zeros(nv)

        # Statistics of the latest solve
        self.exit: str | None = None
        self.iterations = 0
        self.hot = False
        self.qp_ns = 0
        self.build_ns = 0
        self.fallbacks = 0

    def add_hard(self, task) -> None:
        """A placo task (or a frame task's position()/orientation()) as an equality."""
        self._hard.append(task)
        self._soft_rho = None

    def add_soft(self, task, weight: float) -> None:
        """A placo task in the objective with the weight given to configure()."""
        self._soft.append(task)
        self._sqrt_w.append(float(np.sqrt(weight)))
        self._soft_rho = None

    def _allocate(self) -> None:
        """Buffers sized from the tasks' row counts (first solve)."""
        nv = self.nv
        self._soft_rows = []
        r = 0
        for t in self._soft:
            k = t.A.shape[0]
            self._soft_rows.append((r, r + k))
            r += k
        self._js = np.zeros((r, nv))
        self._bs = np.zeros(r)
        self._hard_rows = []
        r = 0
        for t in self._hard:
            k = t.A.shape[0]
            self._hard_rows.append((r, r + k))
            r += k
        me = r
        nl = self._a_lim.shape[0]
        self._a = np.zeros((me + nl, nv))
        self._a[me:] = self._a_lim
        self._bu = np.zeros(me + nl)
        self._bl = np.zeros(me + nl)
        self._me = me
        self._soft_rho = np.concatenate([np.zeros(me), np.full(nl, self._limit_rho)])
        self._soft_w = np.concatenate([np.zeros(me), np.full(nl, self._limit_w)])
        self._diag = np.arange(nv) * (nv + 1)

    def solve(self, apply: bool) -> np.ndarray:
        t0 = time.perf_counter_ns()
        robot = self.robot
        if self._soft_rho is None:
            for t in self._hard + self._soft:
                t.update()
            self._allocate()

        # Objective: H = Js' Js + reg I, f = -Js' bs with Js = [sqrt(w) A]
        js, bs = self._js, self._bs
        for t, w, (r0, r1) in zip(self._soft, self._sqrt_w, self._soft_rows):
            t.update()
            np.multiply(t.A, w, out=js[r0:r1])
            np.multiply(t.b, w, out=bs[r0:r1])
        h = js.T @ js
        h.flat[self._diag] += self.regularization
        f = js.T @ bs
        np.negative(f, out=f)

        # Constraints: hard tasks (equalities) then joint limits
        a, bu, bl, me = self._a, self._bu, self._bl, self._me
        for t, (r0, r1) in zip(self._hard, self._hard_rows):
            t.update()
            a[r0:r1] = t.A
            bu[r0:r1] = t.b
        bl[:me] = bu[:me]
        q = robot.state.q[self._q_idx]
        np.subtract(self._q_max, q, out=bu[me:])
        np.subtract(self._q_min, q, out=bl[me:])
        t1 = time.perf_counter_ns()

        self.exit = self._qp.solve(h, f, a, bu, bl, self._soft_rho, self._soft_w)
        self.iterations = self._qp.iterations
        self.hot = self._qp.hot
        self.qp_ns = self._qp.total_ns
        self.build_ns = t1 - t0

        if self.exit in ("optimal", "optimal_inexact"):
            dq = self._qp.x
        elif self.placo_solver is not None:
            self.fallbacks += 1
            return self.placo_solver.solve(apply)
        else:
            self.fallbacks += 1
            dq = np.zeros(self.nv)

        if apply:
            # q <- q (+) dq on the configuration manifold (floating base incl.)
            robot.state.qd = dq
            robot.integrate(1.0)
            robot.state.qd = self._zero_qd
        return dq


def ik_backend_name(backend: str | None = None) -> str:
    """The backend to use: the argument, else MICROBAN_IK_BACKEND, else "placo"."""
    name = backend if backend is not None else os.environ.get("MICROBAN_IK_BACKEND", "placo")
    name = name.strip().lower()
    if name not in ("placo", "daqp"):
        raise ValueError(f"Unknown IK backend {name!r} (expected 'placo' or 'daqp')")
    return name


def make_ik_solver(robot, placo_solver, backend: str | None = None):
    """A DaqpKinematics for backend "daqp", or None to keep placo's own solver."""
    if ik_backend_name(backend) == "placo":
        return None
    return DaqpKinematics(robot, placo_solver=placo_solver)
