# SPDX-License-Identifier: GPL-3.0-or-later
"""QP-based walking move (CoM MPC + whole-body IK on daqp_rs, with IMU and
joint-encoder feedback). Simulation only for now: tuned on the HD-1910
MuJoCo model, not yet tried on the robot.

Needs the misa_qp Python package (daqp_rs bindings).
"""

from observer import Observation
from moves.move import MotorCommand, Move, MoveState
from constants import NEUTRAL_POSE


class MpcWalkMove(Move):
    """Walk with mpc.walk_controller.WalkController, steered by the velocity command."""

    def __init__(self, lerp_duration: float = 1.0, feedback: bool = True, **controller_args) -> None:
        super().__init__()
        self.lerp_duration = lerp_duration
        self.feedback = feedback
        self._controller_args = controller_args
        self._wc = None
        self._lerp_start_s: float | None = None
        self._lerp_from: dict[str, float] = {}
        self._walk_stopped = False

    def preload(self) -> None:
        self._controller()

    def _controller(self):
        if self._wc is None:
            from mpc.walk_controller import WalkController

            self._wc = WalkController(**self._controller_args)
        return self._wc

    def _lerp(self, obs: Observation, command: MotorCommand, to: dict[str, float]) -> bool:
        if self._lerp_start_s is None:
            self._lerp_start_s = obs.robot_state.time_s
            self._lerp_from = {n: obs.robot_state.motor_positions.get(n, NEUTRAL_POSE[n]) for n in to}
        s = min(1.0, (obs.robot_state.time_s - self._lerp_start_s) / self.lerp_duration)
        for n, q in to.items():
            command.target_angles[n] = self._lerp_from[n] * (1.0 - s) + q * s
        if s >= 1.0:
            self._lerp_start_s = None
            return True
        return False

    def on_start(self, obs: Observation, command: MotorCommand) -> None:
        wc = self._controller()
        if self._lerp(obs, command, wc.start_angles):
            self.state = MoveState.ACTIVE

    def step(self, obs: Observation, command: MotorCommand) -> None:
        wc = self._controller()
        if self.feedback:
            from mpc.walk_controller import JOINTS, imu_tilt

            rs = obs.robot_state
            if rs.quat and rs.gyro:
                roll, pitch, wx, wy = imu_tilt(rs.quat, rs.gyro)
                wc.set_imu(roll, pitch, wx, wy)
                wc.set_measurement({n: rs.motor_positions[n] for n in JOINTS}, roll, pitch)
        v = obs.user_input.velocity
        command.target_angles.update(wc.tick((v["vx"], v["vy"], v["vtheta"])))

    def on_stop(self, obs: Observation, command: MotorCommand) -> None:
        wc = self._controller()
        if not self._walk_stopped and wc.t == 0.0:
            self._walk_stopped = True  # stopped before walking: just go back
            self._lerp_start_s = None
        if not self._walk_stopped:
            # Finish the steps in progress, stand, then go back to the neutral pose
            wc.stop()
            if not wc.standing:
                self.step(obs, command)
                return
            self._walk_stopped = True
        if self._lerp(obs, command, {n: NEUTRAL_POSE[n] for n in wc.start_angles}):
            self._wc = None  # a fresh plan for the next start
            self._walk_stopped = False
            self.state = MoveState.INACTIVE
