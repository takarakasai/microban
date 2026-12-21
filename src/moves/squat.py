# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright 2026 Marc Duclusaud

import math
import os
import time
import placo

import numpy as np

from observer import Observation
from moves.move import MotorCommand, Move, MoveState
from constants import NEUTRAL_POSE
from ik_qp import make_ik_solver

_LOWER_JOINTS = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch",
    "left_knee", "left_ankle_pitch", "left_ankle_roll",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch",
    "right_knee", "right_ankle_pitch", "right_ankle_roll",
]

_UPPER_JOINTS = [
    "left_shoulder_pitch", "left_shoulder_roll", "left_elbow",
    "right_shoulder_pitch", "right_shoulder_roll", "right_elbow",
]


# Set to True to log IMU and COM data during the squat move
LOGGING = False 


class SquatMove(Move):
    """Squat motion using placo IK."""

    def __init__(
        self,
        frequency: float = 0.3,
        amplitude: float = 0.02,
        lerp_duration: float = 1.0,
        ik_backend: str | None = None,
    ) -> None:
        super().__init__()
        self._model_path = "src/model/urdf"
        self.frequency = frequency
        self.amplitude = amplitude
        self.lerp_duration = lerp_duration

        self._start_lerp_time_s: float | None = None
        self._start_lerp_angles: list[float] = []
        self._stop_lerp_time_s: float | None = None
        self._stop_lerp_angles: list[float] = []
        self._active_start_time_s: float = 0.0

        self._placo_ready = False
        # "placo" or "daqp"; None reads MICROBAN_IK_BACKEND (default "placo")
        self._ik_backend = ik_backend

        # IK QP timing (MICROBAN_IK_LOG=path: per-tick step() durations, written on stop)
        self._ik_log_path = os.environ.get("MICROBAN_IK_LOG")
        self._ik_times_ns: list[int] = []
        self._ik_qp_ns: list[int] = []
        self._ik_iters: list[int] = []

        # Logging
        self._initialiation_delay_s = 5.0
        self._target_com_z: list[float] = []
        self._obs_projected_gravity_x: list[float] = []
        self._obs_projected_gravity_y: list[float] = []
        self._obs_projected_gravity_z: list[float] = []
        self._obs_gyro_roll: list[float] = []
        self._obs_gyro_pitch: list[float] = []
        self._obs_gyro_yaw: list[float] = []

    def preload(self) -> None:
        self._initialize()

    def _initialize(self) -> None:
        """Lazy initialization of placo model and IK solver (deferred to first activation)."""
        if self._placo_ready:
            return

        self._robot = placo.RobotWrapper(self._model_path)
        self._solver = placo.KinematicsSolver(self._robot)

        for name, angle in NEUTRAL_POSE.items():
            self._robot.set_joint(name, angle)
        self._T_left_foot = np.eye(4)
        self._robot.set_T_world_frame("left_foot", self._T_left_foot)
        self._robot.update_kinematics()

        self._com_initial = self._robot.com_world()
        T_right_foot = self._robot.get_T_world_frame("right_foot").copy()
        T_right_foot[2, 3] = 0.0

        self._left_foot_task = self._solver.add_frame_task("left_foot", self._T_left_foot)
        self._left_foot_task.configure("left_foot", "hard", 1.0)
        self._right_foot_task = self._solver.add_frame_task("right_foot", T_right_foot)
        self._right_foot_task.configure("right_foot", "hard", 1.0)

        self._com_task = self._solver.add_com_task(self._com_initial)
        self._com_task.configure("com", "soft", 100.0)

        trunk_task = self._solver.add_orientation_task("trunk", np.eye(3))
        trunk_task.configure("trunk_orient", "soft", 1.0)

        upper_task = self._solver.add_joints_task()
        upper_task.set_joints({name: NEUTRAL_POSE[name] for name in _UPPER_JOINTS})
        upper_task.configure("upper_body", "soft", 1.0)

        lower_task = self._solver.add_joints_task()
        lower_task.set_joints({name: NEUTRAL_POSE[name] for name in _LOWER_JOINTS})
        lower_task.configure("lower_body", "soft", 1e-3)

        regularization_task = self._solver.add_regularization_task(1e-6)

        # Optional QP backend other than placo's own (MICROBAN_IK_BACKEND=daqp): it is
        # given the same tasks, with the weights passed to configure() above.
        self._ik = make_ik_solver(self._robot, self._solver, self._ik_backend)
        if self._ik is not None:
            for foot in (self._left_foot_task, self._right_foot_task):
                self._ik.add_hard(foot.position())
                self._ik.add_hard(foot.orientation())
            self._ik.add_soft(self._com_task, 100.0)
            self._ik.add_soft(trunk_task, 1.0)
            self._ik.add_soft(upper_task, 1.0)
            self._ik.add_soft(lower_task, 1e-3)
            self._ik.add_soft(regularization_task, 1.0)

        for _ in range(50):
            self._solve_ik()
            self._robot.update_kinematics()

        self._start_target_angles = [self._robot.get_joint(name) for name in _LOWER_JOINTS + _UPPER_JOINTS]
        self._placo_ready = True

    def _solve_ik(self) -> None:
        if self._ik is None:
            self._solver.solve(True)
        else:
            self._ik.solve(True)

    def on_start(self, obs: Observation, command: MotorCommand) -> None:
        self._initialize()
        if self._start_lerp_time_s is None:
            self._start_lerp_time_s = obs.robot_state.time_s
            self._start_lerp_angles = [obs.robot_state.motor_positions.get(name, 0.0) for name in _LOWER_JOINTS + _UPPER_JOINTS]

        t = (obs.robot_state.time_s - self._start_lerp_time_s) / self.lerp_duration
        t = min(t, 1.0)
        for i, name in enumerate(_LOWER_JOINTS + _UPPER_JOINTS):
            command.target_angles[name] = self._start_lerp_angles[i] * (1.0 - t) + self._start_target_angles[i] * t

        if t >= 1.0:
            for i, name in enumerate(_LOWER_JOINTS + _UPPER_JOINTS):
                self._robot.set_joint(name, self._start_target_angles[i])
            self._robot.set_T_world_frame("left_foot", self._T_left_foot)
            self._robot.update_kinematics()
            self._com_task.target_world = self._com_initial.copy()

            
            if LOGGING and self._initialiation_delay_s > 0.0:
                self.save_state(obs)
                self._initialiation_delay_s -= 0.02
                return
            
            self._start_lerp_time_s = None
            self._active_start_time_s = obs.robot_state.time_s

            self.state = MoveState.ACTIVE

    def save_state(self, obs: Observation) -> None:
        self._obs_projected_gravity_x.append(obs.robot_state.projected_gravity[0])
        self._obs_projected_gravity_y.append(obs.robot_state.projected_gravity[1])
        self._obs_projected_gravity_z.append(obs.robot_state.projected_gravity[2])
        self._obs_gyro_roll.append(obs.robot_state.gyro[0])
        self._obs_gyro_pitch.append(obs.robot_state.gyro[1])
        self._obs_gyro_yaw.append(obs.robot_state.gyro[2])
        self._target_com_z.append(self._com_task.target_world[2])

    def step(self, obs: Observation, command: MotorCommand) -> None:
        t = obs.robot_state.time_s - self._active_start_time_s
        p_com = self._com_initial.copy()
        p_com[2] -= self.amplitude * (1.0 - math.cos(2.0 * math.pi * self.frequency * t))
        self._com_task.target_world = p_com

        t0 = time.perf_counter_ns()
        self._solve_ik()
        self._robot.update_kinematics()
        if self._ik_log_path:
            self._ik_times_ns.append(time.perf_counter_ns() - t0)
            if self._ik is not None:
                self._ik_qp_ns.append(self._ik.qp_ns)
                self._ik_iters.append(self._ik.iterations)

        for name in _LOWER_JOINTS + _UPPER_JOINTS:
            command.target_angles[name] = self._robot.get_joint(name)

        if LOGGING:
            self.save_state(obs)

    def _write_ik_log(self) -> None:
        if not self._ik_log_path or not self._ik_times_ns:
            return
        import json
        with open(self._ik_log_path, "w") as f:
            json.dump({
                "backend": "placo" if self._ik is None else "daqp",
                "step_ns": self._ik_times_ns,
                "qp_ns": self._ik_qp_ns,
                "iterations": self._ik_iters,
                "fallbacks": 0 if self._ik is None else self._ik.fallbacks,
            }, f)
        self._ik_times_ns, self._ik_qp_ns, self._ik_iters = [], [], []

    def on_stop(self, obs: Observation, command: MotorCommand) -> None:
        self._write_ik_log()
        if LOGGING:
            import json
            with open("squat_log.json", "w") as f:
                json.dump({
                    "obs_projected_gravity_x": self._obs_projected_gravity_x,
                    "obs_projected_gravity_y": self._obs_projected_gravity_y,
                    "obs_projected_gravity_z": self._obs_projected_gravity_z,
                    "obs_gyro_roll": self._obs_gyro_roll,
                    "obs_gyro_pitch": self._obs_gyro_pitch,
                    "obs_gyro_yaw": self._obs_gyro_yaw,
                    "target_com_z": self._target_com_z,
                }, f, indent=2)

        if self._stop_lerp_time_s is None:
            self._stop_lerp_time_s = obs.robot_state.time_s
            self._stop_lerp_angles = [obs.robot_state.motor_positions.get(name, 0.0) for name in _LOWER_JOINTS + _UPPER_JOINTS]

        t = (obs.robot_state.time_s - self._stop_lerp_time_s) / self.lerp_duration
        t = min(t, 1.0)
        for i, name in enumerate(_LOWER_JOINTS + _UPPER_JOINTS):
            command.target_angles[name] = self._stop_lerp_angles[i] * (1.0 - t) + NEUTRAL_POSE[name] * t

        if t >= 1.0:
            self._stop_lerp_time_s = None
            self._start_lerp_time_s = None
            self.state = MoveState.INACTIVE