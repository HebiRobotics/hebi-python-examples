"""Jog an arm's end effector with Mobile IO joysticks.

States: Startup -> Teleop, and Homing on the home button. The arm holds where
it is on startup and only moves on user input. Input loss holds position and
resumes in Teleop (re-seeded from the current pose).

If the arm config declares an ``OvertorqueFaultMonitor`` plugin and a joint
pushes harder than it allows, the arm holds where it is (LEDs yellow) until the
home button, which reads "Clear Fault" meanwhile, then resumes in Teleop.

The phone is a ``MobileIODevice`` showing ``LAYOUT_FILE`` and read by
:func:`parse_mobile_feedback`, run by ``kits.common.input_device.run``.

    python -m kits.arms.joystick_control_sm A-2580-06G.cfg.yaml [--no-gripper]
"""

from __future__ import annotations

from dataclasses import dataclass, field
from time import sleep
from typing import TYPE_CHECKING

import hebi
import numpy as np
from scipy.spatial.transform import Rotation as R

from kits.common.config import add_config_argument, config_arg_parser, load_config
from kits.common.input_device import run
from kits.common.mobile_io import MobileIODevice, wait_for_mobile_io
from kits.common.state_machine import ControllerState

from .arm_controller import CONFIG_DIR, ArmController, ArmHomingState, ArmInputs, create_arm, show_clear_fault

if TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi._internal.mobile_io import MobileIO
    from hebi.arm import Arm, Gripper
    from numpy.typing import NDArray


@dataclass(kw_only=True)
class ArmJoystickInputs(ArmInputs):
    delta_xyz: NDArray[np.float64]
    delta_rot_xyz: NDArray[np.float64]

    def __post_init__(self):
        self.delta_xyz = np.asarray(self.delta_xyz, dtype=np.float64)
        self.delta_rot_xyz = np.asarray(self.delta_rot_xyz, dtype=np.float64)

    @classmethod
    def idle(cls) -> ArmJoystickInputs:
        """No motion, and the gripper left as it is: used while the arm controls mustn't be used."""
        return cls(delta_xyz=np.zeros(3), delta_rot_xyz=np.zeros(3))


@dataclass(frozen=True)
class JogSpeeds:
    """How far the end effector moves per control cycle at full stick: ``xy`` and ``z`` in meters, ``rotate`` (tilt)
    and ``wrist`` (twist) in radians."""

    xy: float
    z: float
    rotate: float
    wrist: float


def jog_inputs(
    *,
    speeds: JogSpeeds,
    forward: float,
    right: float,
    up: float,
    tilt_up: float,
    tilt_right: float,
    twist: float,
    **arm_inputs,
) -> ArmJoystickInputs:
    """Arm inputs from controls in [-1, 1], each positive the way its name says, at ``speeds``.

    :param forward: Move the end effector forward (+x).
    :param right: Move it right (-y).
    :param up: Move it up (+z).
    :param tilt_up: The rotating stick pushed up: rotate about +x.
    :param tilt_right: The rotating stick pushed right: rotate about -y.
    :param twist: Turn the wrist (about +z).
    :param arm_inputs: The other ``ArmInputs`` fields, e.g. ``home`` and ``gripper_toggle``.
    """
    return ArmJoystickInputs(
        delta_xyz=[speeds.xy * forward, -speeds.xy * right, speeds.z * up],
        delta_rot_xyz=[speeds.rotate * tilt_up, -speeds.rotate * tilt_right, speeds.wrist * twist],
        **arm_inputs,
    )


@dataclass(eq=False)
class JoystickTeleopState(ControllerState["ArmJoystickController"]):
    joint_target: NDArray[np.float64] = field(init=False)

    def on_enter(self, from_state, **kwargs):
        # A copy, never a view of the feedback buffer.
        self.joint_target = self.controller.current_position()
        self.controller.hold_position()

    def receive_inputs(self, t_now, inputs: ArmJoystickInputs, **kwargs):
        self.controller.apply_gripper(inputs)
        if self.has_request:
            return

        if inputs.home:
            self.request(ArmHomingState(self.controller))
            return

        if (target := self.compute_target(inputs)) is not None:
            self.joint_target = target
            self.controller.move_to(self.joint_target, self.controller.goal_time)

    def compute_target(self, inputs: ArmJoystickInputs) -> NDArray[np.float64] | None:
        controller = self.controller
        pos_curr = controller.current_position()

        xyz_curr = np.empty(3)
        rot_curr = np.empty((3, 3))
        try:
            controller.arm.FK(pos_curr, xyz_out=xyz_curr, orientation_out=rot_curr)
        except ValueError:
            print(f'{controller.prefix}Cannot compute FK at {pos_curr}, skipping sample')
            return None

        xyz_target = xyz_curr + inputs.delta_xyz

        r_x = R.from_euler('x', inputs.delta_rot_xyz[0])
        r_y = R.from_euler('y', inputs.delta_rot_xyz[1])
        r_z = R.from_euler('z', inputs.delta_rot_xyz[2])
        wrist_rot = R.from_euler('z', -pos_curr[5])
        rot_target = R.from_matrix(rot_curr) * wrist_rot * r_x * r_y * r_z * wrist_rot.inv()

        target = controller.arm.ik_target_xyz_so3(self.joint_target, xyz_target, rot_target.as_matrix())

        limits = controller.joint_limits
        if np.any(target < limits[:, 0]) or np.any(target > limits[:, 1]):
            return None
        return target


class ArmJoystickController(ArmController[ArmJoystickInputs]):
    """Arm jogged in Cartesian space by joystick deltas.

    :param goal_time: Duration of each jog goal. Every input re-plans toward
        ``current pose + delta``, so this sets how aggressively the arm chases
        the joystick. Tune on hardware.
    """

    def __init__(
        self,
        arm: Arm,
        home_position: Sequence[float] | NDArray[np.float64],
        gripper: Gripper | None = None,
        *,
        homing_time: float = 5.0,
        goal_time: float = 0.5,
        joint_limits: NDArray[np.float64] | None = None,
        name: str = "Arm",
        input_timeout: float | None = 1.0,
    ):
        super().__init__(
            arm,
            home_position=home_position,
            homing_time=homing_time,
            gripper=gripper,
            name=name,
            input_timeout=input_timeout,
            ready_state=JoystickTeleopState,
        )
        self.goal_time = goal_time
        if joint_limits is None:
            joint_limits = np.column_stack([np.full(arm.size, -np.inf), np.full(arm.size, np.inf)])
        self.joint_limits = np.asarray(joint_limits, dtype=np.float64)


QUIT_BUTTON = 4


LAYOUT_FILE = CONFIG_DIR / "layouts" / "joystick_control_sm.json"


JOG_SPEEDS = JogSpeeds(xy=0.25, z=0.1, rotate=0.5, wrist=0.75)


def parse_mobile_feedback(m: MobileIO) -> ArmJoystickInputs:
    """The arm inputs from a Mobile IO sample (the controls of ``LAYOUT_FILE``)."""
    axis = m.get_axis_state
    # b6 raises, b8 lowers (b6 wins if both are held)
    up = 1.0 if m.get_button_state(6) else -1.0 if m.get_button_state(8) else 0.0
    return jog_inputs(
        speeds=JOG_SPEEDS,
        forward=axis(8),
        right=axis(7),
        up=up,
        tilt_up=axis(1),
        tilt_right=axis(2),
        twist=axis(3),
        home=bool(m.get_button_state(1)),
        gripper_closed=bool(m.get_button_state(7)),
    )


if __name__ == "__main__":
    parser = config_arg_parser('Control a HEBI arm with joystick inputs', CONFIG_DIR)
    add_config_argument(parser, "config", "Arm config, e.g. A-2580-06G.cfg.yaml")
    parser.add_argument('--no-gripper', action='store_true', help="Don't use the gripper the config declares")
    args = parser.parse_args()
    cfg = load_config(args.config, CONFIG_DIR)

    lookup = hebi.Lookup()
    sleep(2)

    # Find all hardware before anything starts moving
    arm, gripper = create_arm(cfg, lookup, with_gripper=not args.no_gripper)
    arm_control = ArmJoystickController.from_config(arm, cfg, gripper)

    m = wait_for_mobile_io(lookup, cfg.families[0])
    device = MobileIODevice(m, LAYOUT_FILE, parse_mobile_feedback, quit_button=QUIT_BUTTON)
    show_clear_fault(device, arm_control)
    run(arm_control, device)
