# SPDX-License-Identifier: GPL-3.0-or-later
"""Periodic hop / run reference (contact schedule, CoM height and force)."""

import numpy as np

G = 9.81


class HopSchedule:
    """Stance of stance_time then flight of flight_time, repeated, after a standing
    start_time. The vertical reference is the periodic hop with the stance force
    F (1 - cos(2 pi t / Ts)) that takes off and lands at the stance height."""

    def __init__(self, mass: float, height: float, stance_time: float = 0.16, flight_time: float = 0.06,
                 start_time: float = 0.6) -> None:
        self.m = mass
        self.h = height
        self.Ts = stance_time
        self.Tf = flight_time
        self.t0 = start_time
        self.period = stance_time + flight_time
        self.vz0 = G * flight_time / 2.0
        # Stance force F (1 - cos(2 pi t / Ts)): its impulse F Ts = m g period carries the
        # weight over the period and turns the landing speed -vz0 into the take-off +vz0
        self.F = mass * G * self.period / stance_time
        self._st = np.array([(t, *self._stance(t)) for t in np.linspace(0.0, stance_time, 201)])
        self.dip = float(-self._st[:, 1].min())
        self.stopping_at = None

    def _stance(self, tau: float):
        """(z - h, vz, fz) at tau into the stance (closed form)."""
        w = 2.0 * np.pi / self.Ts
        a = self.F / self.m
        fz = self.F * (1.0 - np.cos(w * tau))
        vz = -self.vz0 + a * (tau - np.sin(w * tau) / w) - G * tau
        z = -self.vz0 * tau + a * (tau * tau / 2.0 + (np.cos(w * tau) - 1.0) / (w * w)) - G * tau * tau / 2.0
        return z, vz, fz

    def phase(self, t: float):
        """(in_contact, time since the phase started, cycle index); standing before t0."""
        if t < self.t0 or (self.stopping_at is not None and t >= self.stopping_at):
            return True, None, -1
        tc = t - self.t0
        k = int(tc // self.period)
        tau = tc - k * self.period
        if tau < self.Ts:
            return True, tau, k
        return False, tau - self.Ts, k

    def stop(self, t: float) -> None:
        """Stop at the end of the next stance (land and stay)."""
        if t < self.t0:
            self.stopping_at = t
            return
        tc = t - self.t0
        k = int(tc // self.period) + 1
        self.stopping_at = self.t0 + k * self.period

    def reference(self, t: float):
        """(contact, z, vz, fz) at t."""
        contact, tau, _ = self.phase(t)
        if tau is None:
            return True, self.h, 0.0, self.m * G
        if contact:
            z, vz, fz = self._stance(tau)
            return True, self.h + z, vz, fz
        z = self.vz0 * tau - G * tau * tau / 2
        return False, self.h + z, self.vz0 - G * tau, 0.0
