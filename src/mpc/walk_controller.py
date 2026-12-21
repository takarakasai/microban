# SPDX-License-Identifier: GPL-3.0-or-later
"""QP-based walking: CoM MPC (cart-table model) + whole-body IK, both solved
with daqp_rs, closed with IMU / joint-encoder feedback.

Each 50 Hz tick:
1. the gait planner advances the footstep/contact timeline from the velocity
   command,
2. feedback (when measurements are given with set_measurement/set_imu):
   - the CoM is estimated from the joint encoders (stance foot flat on its
     foothold) plus the part of the IMU tilt the joints do not explain (the
     foot rolling on an edge); the error between the measured and the planned
     divergent component of motion (DCM = c + dc / omega) moves the footstep
     of the swinging foot (capture-step feedback), and the MPC replans the CoM
     for the new footholds,
   - the stance ankles damp the trunk roll/pitch rate measured by the gyro,
3. the CoM MPC (LipmMpc) plans the CoM jerk over the horizon so that the ZMP
   stays in the support boxes; its first step gives the planned CoM,
4. the whole-body IK (placo tasks, daqp_rs backend) turns the planned CoM,
   feet and trunk orientation into joint targets, and the static gravity
   torques are added as tau / K (the position servos sag under load).

The planned CoM state itself is not reset to the measurement: with position
servos the commanded CoM leads the actual one, and replacing the plan by the
lagging measurement removes that lead (tested: the robot falls within one
step at any feedback gain). The feedback acts through the footholds and the
ankles instead.
"""

import time

import numpy as np
import placo

from constants import NEUTRAL_POSE
from ik_qp import DaqpKinematics
from mpc.gait import GaitPlanner
from mpc.lipm_mpc import LipmMpc

LOWER_JOINTS = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch",
    "left_knee", "left_ankle_pitch", "left_ankle_roll",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch",
    "right_knee", "right_ankle_pitch", "right_ankle_roll",
]
UPPER_JOINTS = [
    "left_shoulder_pitch", "left_shoulder_roll", "left_elbow",
    "right_shoulder_pitch", "right_shoulder_roll", "right_elbow",
]
JOINTS = LOWER_JOINTS + UPPER_JOINTS


def _quat_mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _roll_pitch(r):
    return float(np.arctan2(r[2, 1], r[2, 2])), float(-np.arcsin(np.clip(r[2, 0], -1.0, 1.0)))


def imu_tilt(imu_quat, imu_gyro):
    """(roll, pitch, roll rate, pitch rate) of the trunk from the IMU quaternion and gyro
    (both in the IMU frame, as the observer reads them)."""
    from constants import IMU_MOUNT_QUAT
    from imu_reader import imu_quat_to_body

    roll, pitch = _roll_pitch(_quat_mat(imu_quat_to_body(tuple(imu_quat))))
    w = _quat_mat(IMU_MOUNT_QUAT) @ np.asarray(imu_gyro, float)
    return roll, pitch, float(w[0]), float(w[1])


def _frame(x, y, z, yaw, pitch=0.0):
    c, s = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    t = np.eye(4)
    t[:3, :3] = rz @ ry
    t[:3, 3] = (x, y, z)
    return t


class WalkController:
    def __init__(
        self,
        model_path: str = "src/model/urdf",
        dt: float = 0.02,
        com_height: float = 0.14,
        foot_sep: float = 0.093,
        step_time: float = 0.28,
        ds_time: float = 0.04,
        step_height: float = 0.015,
        zmp_inset: float = 0.02,
        trunk_pitch: float = 0.0,
        horizon: int = 50,
        ik_iterations: int = 1,
        compliance: float = 1.0 / 8.0,
        ankle_kd: tuple[float, float] = (0.05, 0.03),
        step_fb: tuple[float, float] = (0.3, 0.3),
        use_imu_tilt: bool = True,
        vel_filter: float = 0.5,
    ) -> None:
        """
        compliance: rad/Nm added per Nm of static gravity torque (the HD-1910 at the
            factory gain behaves like ~6 Nm/rad in the BAM model; 1/8 compensates most).
        ankle_kd: stance-ankle damping on the gyro (roll, pitch) [rad per rad/s].
        step_fb: footstep shift per metre of DCM error (sagittal, lateral).
        Feedback is active only when measurements are given each tick.
        """
        self.dt = dt
        self.h = com_height
        self.omega = np.sqrt(9.81 / com_height)
        self.step_height = step_height
        self.trunk_pitch = trunk_pitch
        self.ik_iterations = ik_iterations
        self.compliance = compliance
        self.ankle_kd = np.asarray(ankle_kd, float)
        self.step_fb = np.asarray(step_fb, float)
        self.use_imu_tilt = use_imu_tilt
        self.vel_filter = vel_filter

        self.robot = placo.RobotWrapper(model_path)
        self.solver = placo.KinematicsSolver(self.robot)
        for name, angle in NEUTRAL_POSE.items():
            self.robot.set_joint(name, angle)
        self.robot.set_T_world_frame("left_foot", _frame(0.0, foot_sep / 2, 0.0, 0.0))
        self.robot.update_kinematics()

        self.left = self.solver.add_frame_task("left_foot", _frame(0.0, foot_sep / 2, 0.0, 0.0))
        self.left.configure("left_foot", "hard", 1.0)
        self.right = self.solver.add_frame_task("right_foot", _frame(0.0, -foot_sep / 2, 0.0, 0.0))
        self.right.configure("right_foot", "hard", 1.0)
        self.com = self.solver.add_com_task(np.array([0.0, 0.0, com_height]))
        self.com.configure("com", "soft", 100.0)
        self.trunk = self.solver.add_orientation_task("trunk", np.eye(3))
        self.trunk.configure("trunk_orient", "soft", 1.0)
        upper = self.solver.add_joints_task()
        upper.set_joints({n: NEUTRAL_POSE[n] for n in UPPER_JOINTS})
        upper.configure("upper_body", "soft", 1.0)
        lower = self.solver.add_joints_task()
        lower.set_joints({n: NEUTRAL_POSE[n] for n in LOWER_JOINTS})
        lower.configure("lower_body", "soft", 1e-3)
        reg = self.solver.add_regularization_task(1e-6)

        # The IK QP is solved by daqp_rs (same tasks and weights as configured above)
        self.ik = DaqpKinematics(self.robot, placo_solver=None)
        for foot in (self.left, self.right):
            self.ik.add_hard(foot.position())
            self.ik.add_hard(foot.orientation())
        self.ik.add_soft(self.com, 100.0)
        self.ik.add_soft(self.trunk, 1.0)
        self.ik.add_soft(upper, 1.0)
        self.ik.add_soft(lower, 1e-3)
        self.ik.add_soft(reg, 1.0)

        self._set_trunk(0.0)
        for _ in range(100):
            self.ik.solve(True)
            self.robot.update_kinematics()
        self.start_angles = {n: self.robot.get_joint(n) for n in JOINTS}

        # Second model for the state estimate (measured joints)
        self.est = placo.RobotWrapper(model_path)
        self._ankle_gain = self._ankle_tilt_gains()
        self._meas = None
        self._imu = None
        self.com_est = None
        self.vel_est = np.zeros(2)
        self.dcm_err = np.zeros(2)

        c = self.robot.com_world()
        self.sx = np.array([c[0], 0.0, 0.0])
        self.sy = np.array([c[1], 0.0, 0.0])
        self.gait = GaitPlanner(
            np.array([0.0, foot_sep / 2, 0.0]),
            np.array([0.0, -foot_sep / 2, 0.0]),
            step_time=step_time,
            ds_time=ds_time,
            foot_sep=foot_sep,
            zmp_inset=zmp_inset,
        )
        self.mpc = LipmMpc(com_height, dt=dt, horizon=horizon)
        self.t = 0.0
        self._w_left = 0.5

        # Timing of the latest tick (ns)
        self.mpc_ns = 0
        self.ik_ns = 0
        self.tick_ns = 0

    # --- inputs ----------------------------------------------------------------
    def set_measurement(self, joints: dict[str, float], roll: float, pitch: float) -> None:
        """Measured joint positions [rad] and trunk roll/pitch [rad] for this tick."""
        self._meas = (joints, roll, pitch)

    def set_imu(self, roll: float, pitch: float, gyro_x: float, gyro_y: float) -> None:
        """Trunk roll/pitch [rad] and body rates [rad/s] for this tick (see imu_tilt)."""
        self._imu = np.array([roll, pitch, gyro_x, gyro_y])

    def stop(self) -> None:
        """Finish the current steps and stand with the feet side by side."""
        self.gait.stop_requested = True

    @property
    def standing(self) -> bool:
        return self.gait.standing

    # --- tick ------------------------------------------------------------------
    def tick(self, cmd) -> dict[str, float]:
        """One control tick with the velocity command (vx, vy, wz); returns joint targets."""
        t0 = time.perf_counter_ns()
        self.gait.update(self.t, cmd)
        now_feet = self.gait.foot_poses(self.t, self.step_height)
        self._w_left = self._left_share(now_feet)

        if self._meas is not None:
            self._estimate_com(now_feet)
            if self.step_fb.any():
                self._step_feedback()

        times = self.t + self.dt * np.arange(1, self.mpc.N + 1)
        center, yaw, half, ref = self.gait.support_boxes(times, return_ref=True)
        t1 = time.perf_counter_ns()
        ux, uy = self.mpc.solve(self.sx, self.sy, center, yaw, half, ref=ref)
        self.sx = self.mpc.step(self.sx, ux)
        self.sy = self.mpc.step(self.sy, uy)
        self.mpc_ns = time.perf_counter_ns() - t1
        self.t += self.dt

        feet = self.gait.foot_poses(self.t, self.step_height)
        for task, side in ((self.left, "left"), (self.right, "right")):
            x, y, z, fy = feet[side][0]
            task.T_world_frame = _frame(x, y, z, fy)
        fl, fr = feet["left"][0][3], feet["right"][0][3]
        self._set_trunk(fl + 0.5 * np.arctan2(np.sin(fr - fl), np.cos(fr - fl)))
        self.com.target_world = np.array([self.sx[0], self.sy[0], self.h])
        t2 = time.perf_counter_ns()
        for _ in range(self.ik_iterations):
            self.ik.solve(True)
            self.robot.update_kinematics()
        self.ik_ns = time.perf_counter_ns() - t2

        targets = {n: self.robot.get_joint(n) for n in JOINTS}
        if self.compliance:
            self._compensate(targets, feet)
        if self._imu is not None and self.ankle_kd.any():
            self._ankle_damping(targets)
        self.tick_ns = time.perf_counter_ns() - t0
        return targets

    def zmp(self) -> np.ndarray:
        """Planned ZMP now."""
        k = self.h / 9.81
        return np.array([self.sx[0] - k * self.sx[2], self.sy[0] - k * self.sy[2]])

    # --- internals ---------------------------------------------------------------
    def _set_trunk(self, yaw: float) -> None:
        self.trunk.R_world_frame = _frame(0, 0, 0, yaw, self.trunk_pitch)[:3, :3]

    def _estimate_com(self, feet) -> None:
        joints, roll, pitch = self._meas
        est = self.est
        for n, q in joints.items():
            est.set_joint(n, q)
        # Kinematics of the measured joints with the main stance foot flat on its
        # foothold (the encoders are read every tick: no delay) ...
        side = "left" if self._w_left >= 0.5 else "right"
        x, y, _, fy = feet[side][0]
        est.update_kinematics()
        est.set_T_world_frame(side + "_foot", _frame(x, y, 0.0, fy))
        est.update_kinematics()
        c = est.com_world()
        if self.use_imu_tilt:
            # ... tilted about the foot by the IMU tilt that the joints do not explain
            kin_roll, kin_pitch = _roll_pitch(est.get_T_world_frame("trunk")[:3, :3])
            dr, dp = roll - kin_roll, pitch - kin_pitch
            c = c + np.array([c[2] * np.sin(dp), -c[2] * np.sin(dr), 0.0])
        c = c[:2]
        if self.com_est is not None:
            v = (c - self.com_est) / self.dt
            # A change of stance foot moves the anchor: skip implausible jumps
            if np.linalg.norm(v) < 1.0:
                self.vel_est = self.vel_filter * self.vel_est + (1.0 - self.vel_filter) * v
        self.com_est = c

    def _step_feedback(self) -> None:
        """Capture step: shift the swinging foot by step_fb * DCM error (support frame)."""
        plan = np.array([self.sx[0] + self.sx[1] / self.omega, self.sy[0] + self.sy[1] / self.omega])
        meas = self.com_est + self.vel_est / self.omega
        self.dcm_err = meas - plan
        st = self.gait.current
        if st is not None:
            r = _frame(0, 0, 0, st.support[2])[:2, :2]
            self.gait.adjust_current(self.t, r @ (self.step_fb * (r.T @ self.dcm_err)))

    def _ankle_tilt_gains(self) -> dict[str, float]:
        """d(trunk roll)/d(ankle roll) and d(trunk pitch)/d(ankle pitch) with that foot
        fixed (finite differences at the start pose): the joint axes' signs."""
        est = self.est
        for n in JOINTS:
            est.set_joint(n, self.robot.get_joint(n))
        out = {}
        for side in ("left", "right"):
            for j, axis in (("ankle_roll", 0), ("ankle_pitch", 1)):
                name = f"{side}_{j}"
                q0 = self.robot.get_joint(name)
                vals = []
                for dq in (0.0, 1e-3):
                    est.set_joint(name, q0 + dq)
                    est.update_kinematics()
                    est.set_T_world_frame(side + "_foot", np.eye(4))
                    est.update_kinematics()
                    vals.append(_roll_pitch(est.get_T_world_frame("trunk")[:3, :3])[axis])
                est.set_joint(name, q0)
                out[name] = (vals[1] - vals[0]) / 1e-3
        return out

    def _ankle_damping(self, targets: dict[str, float]) -> None:
        """Stance ankles turn the robot against the measured roll/pitch rate."""
        _, _, wx, wy = self._imu
        for side, w in (("left", self._w_left), ("right", 1.0 - self._w_left)):
            if w <= 0.0:
                continue
            for j, u in (("ankle_roll", self.ankle_kd[0] * wx), ("ankle_pitch", self.ankle_kd[1] * wy)):
                name = f"{side}_{j}"
                targets[name] -= w * u / self._ankle_gain[name]

    def _left_share(self, feet) -> float:
        """Share of the weight on the left foot (planned contacts and ZMP)."""
        in_contact = [side for side in ("left", "right") if feet[side][1]]
        if len(in_contact) == 1:
            return 1.0 if in_contact[0] == "left" else 0.0
        pl = feet["left"][0][:2]
        pr = feet["right"][0][:2]
        d = pl - pr
        return float(np.clip(np.dot(self.zmp() - pr, d) / max(np.dot(d, d), 1e-9), 0.0, 1.0))

    def _compensate(self, targets: dict[str, float], feet) -> None:
        """Adds compliance * tau for the static gravity torques, feet sharing the weight."""
        w_left = self._left_share(feet)
        tl = self.robot.static_gravity_compensation_torques_dict("left_foot")
        tr = self.robot.static_gravity_compensation_torques_dict("right_foot")
        for n in JOINTS:
            targets[n] += self.compliance * (w_left * tl[n] + (1.0 - w_left) * tr[n])
