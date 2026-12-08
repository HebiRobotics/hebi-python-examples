"""Force feedback on a HEBI haptic arm's handle while it drives a robot arm.

``HapticForceFeedback`` attaches to a :class:`~kits.arms.pose_teleop.PoseTeleopController`
and, while it tracks the handle, renders a force (N, in the haptic's base frame) made of:

* ``PositionErrorForce``: a spring on how far the arm lags its commanded
  position, so contact and heavy loads are felt;
* the controller's workspace limits: the handle is pushed back inside;
* springs pushing the handle out of obstacles.
"""

from __future__ import annotations

from time import sleep
from typing import TYPE_CHECKING

import numpy as np
from hebi.experimental import ForceFeedbackFrame

from kits.arms.pose_teleop import PoseTeleopState

if TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi.experimental import HapticArm
    from numpy.typing import NDArray

    from kits.arms.pose_teleop import PoseTeleopController

    from .sdf import SDF3D


class PositionErrorForce:
    """Spring on the error between the arm's measured and commanded end-effector position.

    :param stiffness: N/m outside the deadzone.
    :param deadzone: Errors smaller than this (m) give no force, so tracking lag isn't felt.
    :param smoothing: Low-pass gain per sample (1.0 = no filtering).
    """

    def __init__(self, stiffness: float = 100.0, deadzone: float = 0.01, smoothing: float = 0.95):
        self.stiffness = stiffness
        self.deadzone = deadzone
        self.smoothing = smoothing
        self.filtered_force = np.zeros(3)

    def calculate_force(self, xyz_fbk, xyz_cmd):
        err = xyz_fbk - xyz_cmd
        err_mag = np.linalg.norm(err)
        # Linear in the error beyond the deadzone, with no step at its edge
        scaling = 0.0 if err_mag <= self.deadzone else (err_mag - self.deadzone) / err_mag
        raw_force = self.stiffness * scaling * err
        self.filtered_force += self.smoothing * (raw_force - self.filtered_force)
        return self.filtered_force

    def clear_force(self):
        self.filtered_force = np.zeros(3)


class HapticForceFeedback:
    """Renders force on the haptic handle while the controller tracks it, and none otherwise.

    Call :meth:`attach` once before the controller starts. Its handlers run on
    the controller's thread: the force is sent on every tick in teleop, and
    cleared on any transition out of it (including a disconnect).
    """

    def __init__(self, haptic: HapticArm, force_source: PositionErrorForce, obstacles: Sequence[SDF3D] = ()):
        self.haptic = haptic
        self.force_source = force_source
        self.obstacles = list(obstacles)

    def attach(self, controller: PoseTeleopController):
        controller.add_transition_handler(self._on_transition)
        controller.add_update_handler(self._on_update)

    def clear(self):
        self.force_source.clear_force()
        self.haptic.clear_force_feedback()

    def _on_transition(self, controller: PoseTeleopController, new_state):
        if not isinstance(new_state, PoseTeleopState):
            self.clear()

    def _on_update(self, controller: PoseTeleopController, state):
        # Update handlers don't run while disconnected, faulted or exiting
        if isinstance(state, PoseTeleopState):
            self.haptic.set_force_feedback(self.compute_force(controller), ForceFeedbackFrame.BASE)

    def compute_force(self, controller: PoseTeleopController) -> NDArray[np.float64]:
        """Force (N, base frame) for the handle: tracking error, workspace limits, obstacles."""
        arm = controller.arm
        fbk = arm.last_feedback
        xyz_fbk = arm.FK(fbk.position)
        position_command = fbk.position_command
        # No command (e.g. right after a fault): no tracking error to feel
        xyz_cmd = xyz_fbk if np.any(np.isnan(position_command)) else arm.FK(position_command)
        force = np.array(self.force_source.calculate_force(xyz_fbk, xyz_cmd), dtype=np.float64)

        workspace = controller.workspace
        if workspace is not None and workspace.raw_target is not None:
            dist, direction = workspace.limits(workspace.raw_target)
            if dist > -workspace.margin:
                limits = workspace.limits
                ee_vel = (arm.robot_model.get_jacobian_end_effector(fbk.position) @ fbk.velocity)[:3]
                force += -limits.stiffness * direction * (dist + workspace.margin) - limits.damping * ee_vel

        for obstacle in self.obstacles:
            force += obstacle_force(obstacle, xyz_fbk)
        return force


def obstacle_force(obstacle: SDF3D, xyz) -> NDArray[np.float64]:
    """Spring pushing ``xyz`` back out of ``obstacle`` along its surface normal; zero outside it."""
    dist, direction = obstacle(np.asarray(xyz, dtype=np.float64))
    if dist >= 0.0:
        return np.zeros(3)
    return obstacle.stiffness * direction * -dist


def stop_haptic(haptic: HapticArm) -> None:
    """Zero the handle's force, then stop the haptic's thread, if it's running."""
    if haptic.running:
        haptic.clear_force_feedback()
        sleep(0.1)  # let the haptic's thread send the zero force
        haptic.stop()
