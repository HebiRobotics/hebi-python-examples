from __future__ import annotations

import argparse
import os
import sys
import typing
from enum import Enum, auto
from time import sleep, time

import hebi
import numpy as np
from hebi.util import create_mobile_io
from scipy.spatial.transform import Rotation as R

if typing.TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi._internal.mobile_io import MobileIO
    from numpy.typing import NDArray


class ArmControlState(Enum):
    STARTUP = auto()
    HOMING = auto()
    TELEOP = auto()
    DISCONNECTED = auto()
    EXIT = auto()


class ArmJoystickInputs:
    def __init__(self, home: bool, delta_xyz, delta_rot_xyz, gripper_closed: bool | None = None, gripper_toggle: bool = False):
        self.home = home
        self.delta_xyz: NDArray[np.float64] = np.array(delta_xyz, dtype=np.float64)
        self.delta_rot_xyz: NDArray[np.float64] = np.array(delta_rot_xyz, dtype=np.float64)
        # Send either: the wanted gripper state (None leaves it as it is), or one press that toggles it
        self.gripper_closed = gripper_closed
        self.gripper_toggle = gripper_toggle

    @staticmethod
    def idle() -> ArmJoystickInputs:
        """Inputs that cause no arm behavior, and leave the gripper as it is."""
        return ArmJoystickInputs(home=False, delta_xyz=[0, 0, 0], delta_rot_xyz=[0, 0, 0])


class ArmJoystickControl:
    def __init__(
        self,
        arm: hebi.arm.Arm,
        home_pose: Sequence[float] | NDArray[np.float64],
        homing_time: float = 5.0,
        shoulder_flip_angle=-np.pi / 2,
        joint_limits=None,
        use_gripper=False,
    ):

        self.namespace = ''

        self.state = ArmControlState.STARTUP
        self.arm = arm
        self.use_gripper = use_gripper

        self.arm_home = home_pose
        self.homing_time = homing_time
        # TODO: GENERALIZE THIS
        self.shoulder_flip_angle = shoulder_flip_angle
        if joint_limits is not None:
            self.joint_limits = joint_limits
        else:
            self.joint_limits = np.empty((arm.size, 2))
            self.joint_limits[:, 0] = -np.inf
            self.joint_limits[:, 1] = np.inf

        self.xyz_curr = np.empty(3)
        self.rot_curr = np.empty((3, 3))
        # Copies: joint_target is modified in place, and must not alias the feedback buffer
        self.joint_target = np.array(arm.last_feedback.position_command)
        if np.any(np.isnan(self.joint_target)):
            self.joint_target = np.array(arm.last_feedback.position)

        self.last_cmd_t = time()
        # Feedback buffers are empty (NaN or zeros) until the modules first answer: don't command from them
        self.have_feedback = False

    @property
    def running(self):
        return self.state is not self.state.EXIT

    def send(self):
        self.arm.send()

    def update(self, t_now: float, demo_input: ArmJoystickInputs | None = None):
        if self.arm.update():
            self.have_feedback = True

        if self.state is self.state.EXIT:
            return

        if demo_input is None:
            if t_now - self.last_cmd_t > 1.0 and self.state is not self.state.DISCONNECTED:
                print(self.namespace + "mobileIO timeout, disabling motion")
                self.transition_to(t_now, self.state.DISCONNECTED)
            return

        self.last_cmd_t = t_now

        if self.state is self.state.DISCONNECTED:
            self.last_cmd_t = t_now
            self.transition_to(t_now, self.state.TELEOP)

        elif self.state is self.state.HOMING:
            if self.arm.at_goal:
                self.joint_target = np.array(self.arm.last_feedback.position_command)
                self.transition_to(t_now, self.state.TELEOP)

        elif self.state is self.state.TELEOP:
            if demo_input.home:
                self.transition_to(t_now, self.state.HOMING)
                return

            arm_goal = self.compute_arm_goal(demo_input)
            if arm_goal is None:
                arm_goal = self.hold_position_goal()

            self.arm.set_goal(arm_goal)

            if self.use_gripper and demo_input.gripper_toggle:
                self.arm.end_effector.toggle()
            elif self.use_gripper and demo_input.gripper_closed is not None:
                gripper_closed = self.arm.end_effector.state == 1.0
                if demo_input.gripper_closed and not gripper_closed:
                    self.arm.end_effector.close()
                elif not demo_input.gripper_closed and gripper_closed:
                    self.arm.end_effector.open()

        elif self.state is self.state.STARTUP:
            # Wait for real feedback: holding at an empty buffer's position drives the arm somewhere else
            if not self.have_feedback:
                return

            # clear any existing color on the arm from before
            self.arm.pending_command.led.color = "transparent"
            # Hold where the arm is; homing only happens on the home input
            goal = self.hold_position_goal()
            self.joint_target = self._current_position()
            self.arm.set_goal(goal)
            self.transition_to(t_now, self.state.TELEOP)

    def transition_to(self, t_now: float, state: ArmControlState):
        # self transitions are noop
        if state == self.state:
            return

        if state is self.state.HOMING:
            print(self.namespace + "TRANSITIONING TO HOMING")
            self.arm.pending_command.led.color = "magenta"
            g = hebi.arm.Goal(self.arm.size)
            g.add_waypoint(t=self.homing_time, position=self.arm_home)
            self.arm.set_goal(g)

        elif state is self.state.TELEOP:
            print(self.namespace + "TRANSITIONING TO TELEOP")
            self.arm.pending_command.led.color = "transparent"

        elif state is self.state.DISCONNECTED:
            self.arm.set_goal(self.hold_position_goal())
            self.arm.pending_command.led.color = "blue"
            print(self.namespace + "TRANSITIONING TO DISCONNECTED")

        elif state is self.state.EXIT:
            print(self.namespace + "TRANSITIONING TO EXIT")

        self.state = state

    def _current_position(self):
        pos = np.array(self.arm.last_feedback.position_command)
        if np.any(np.isnan(pos)):
            pos = np.array(self.arm.last_feedback.position)
        return pos

    def hold_position_goal(self):
        hold = self._current_position()
        g = hebi.arm.Goal(self.arm.size)
        g.add_waypoint(t=0.25, position=hold, velocity=np.zeros(self.arm.size))
        return g

    def compute_arm_goal(self, arm_inputs: ArmJoystickInputs):
        arm_goal = hebi.arm.Goal(self.arm.size)
        pos_curr = self.arm.last_feedback.position_command

        if np.any(np.isnan(pos_curr)):
            print(self.namespace + 'No position command, skipping goal')
            return None

        if not np.all(np.isfinite(pos_curr)):
            print(self.namespace + 'No valid arm feedback yet, skipping goal')
            return None

        try:
            self.arm.FK(pos_curr, xyz_out=self.xyz_curr, orientation_out=self.rot_curr)
        except ValueError:
            print(self.namespace + f'ERROR: Cannot compute FK with input position: {pos_curr}')
            sys.exit()

        # joint_target can be invalid if it was read before the first feedback arrived: resync it
        if not np.all(np.isfinite(self.joint_target)):
            self.joint_target = np.array(pos_curr)

        arm_xyz_target = self.xyz_curr + arm_inputs.delta_xyz
        if not (np.all(np.isfinite(arm_xyz_target)) and np.all(np.isfinite(arm_inputs.delta_rot_xyz))):
            print(self.namespace + f'Non-finite target (xyz={arm_xyz_target}, rot={arm_inputs.delta_rot_xyz}), skipping goal')
            return None

        r_x = R.from_euler('x', arm_inputs.delta_rot_xyz[0])
        r_y = R.from_euler('y', arm_inputs.delta_rot_xyz[1])
        r_z = R.from_euler('z', arm_inputs.delta_rot_xyz[2])
        wrist_rot = R.from_euler('z', -pos_curr[5])
        arm_rot_target = R.from_matrix(self.rot_curr) * wrist_rot * r_x * r_y * r_z * wrist_rot.inv()

        # curr_seed_ik = pos_curr
        # curr_seed_ik[2] = abs(curr_seed_ik[2])

        if self.joint_target[2] < self.shoulder_flip_angle:
            diff = abs(self.joint_target[2] - self.shoulder_flip_angle)
            self.joint_target[2] = self.shoulder_flip_angle + diff

        try:
            joint_target = self.arm.ik_target_xyz_so3(self.joint_target, arm_xyz_target, arm_rot_target.as_matrix())
        except Exception as e:  # noqa: BLE001 - any IK failure: hold position
            print(self.namespace + f'IK failed ({e}), holding position')
            return None

        out_of_bounds = False
        for idx, joint in enumerate(joint_target):
            if joint < self.joint_limits[idx, 0] or joint > self.joint_limits[idx, 1]:
                out_of_bounds = True

        if not out_of_bounds:
            self.joint_target = joint_target

        arm_goal.add_waypoint(t=0.5, position=self.joint_target)
        return arm_goal

    def stop(self):
        self.transition_to(time(), self.state.EXIT)


def setup_mobile_io(m: MobileIO):
    m.resetUI()
    m.set_button_label(1, '⟲', blocking=False)
    m.set_button_label(2, '', blocking=False)
    m.set_button_label(3, '', blocking=False)
    m.set_button_label(4, 'Quit', blocking=False)
    m.set_button_label(6, '\u21e7', blocking=False)
    m.set_button_label(7, 'grip', blocking=False)
    m.set_button_mode(7, 1)
    m.set_button_label(8, '\u21e9', blocking=False)

    m.set_axis_label(3, '', blocking=False)
    m.set_axis_label(4, '', blocking=False)
    m.set_axis_label(5, '', blocking=False)
    m.set_axis_label(6, '', blocking=False)

    m.set_axis_label(1, '')
    m.set_axis_label(7, '')
    m.set_axis_label(2, 'rotate')
    m.set_axis_label(8, 'translate')
    m.set_axis_label(3, 'wrist', blocking=False)
    m.set_snap(3, 0)


def parse_mobile_feedback(m: MobileIO):
    if not m.update(0.0):
        return None

    home = m.get_button_state(1)

    arm_dx = 0.25 * m.get_axis_state(8)
    arm_dy = -0.25 * m.get_axis_state(7)

    arm_dz = 0.0
    if m.get_button_state(6):
        arm_dz = 0.1
    elif m.get_button_state(8):
        arm_dz = -0.1

    arm_drx = 0.5 * m.get_axis_state(1)
    arm_dry = -0.5 * m.get_axis_state(2)
    arm_drz = 0.75 * m.get_axis_state(3)

    gripper_closed = m.get_button_state(7)

    arm_inputs = ArmJoystickInputs(home, [arm_dx, arm_dy, arm_dz], [arm_drx, arm_dry, arm_drz], gripper_closed=gripper_closed)

    return arm_inputs


if __name__ == "__main__":
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='Control a HEBI arm with joystick inputs')
    parser.add_argument('--no-gripper', action='store_true', help='Disable gripper control')
    args = parser.parse_args()

    lookup = hebi.Lookup()
    sleep(2)

    # Arm setup
    cfg = hebi.config.load_config('./config/A-2580-06.cfg.yaml')
    arm = hebi.arm.create_from_config(cfg, lookup)
    arm_family = cfg.families[0]

    # Check if the gripper is disabled
    use_gripper = not args.no_gripper
    if use_gripper:
        root_dir = os.path.abspath(os.path.dirname(__file__))
        gripper_family = arm_family
        gripper_name = 'gripperSpool'

        gripper_group = lookup.get_group_from_names([gripper_family], [gripper_name])
        while gripper_group is None:
            print(f"Looking for gripper module {gripper_family} / {gripper_name} ...")
            sleep(1)
            gripper_group = lookup.get_group_from_names([gripper_family], [gripper_name])

        gripper = hebi.arm.Gripper(gripper_group, -5, 1)
        gripper_gains = os.path.join(root_dir, "config/gains/gripper_spool_gains.xml")
        gripper.load_gains(gripper_gains)
        arm.set_end_effector(gripper)

    joint_limits = np.empty((7, 2))
    joint_limits[:, 0] = -np.inf
    joint_limits[:, 1] = np.inf

    # base limits [-2, 2] (radians)
    # joint_limits[0, :] = [-2.0, 2.0]
    # shoulder limits [-2, inf]
    # joint_limits[1, 0] = -2.0

    arm_control = ArmJoystickControl(
        arm, [0.0, 2.09, 2.09, 0.0, 1.57, 0.0], homing_time=3.0, joint_limits=joint_limits, use_gripper=use_gripper
    )

    # Setup MobileIO
    print('Looking for Mobile IO...')
    m = create_mobile_io(lookup, arm_family)
    while m is None:
        print('Waiting for Mobile IO device to come online...')
        sleep(1)
        m = create_mobile_io(lookup, arm_family)

    m.update()
    setup_mobile_io(m)

    #######################
    ## Main Control Loop ##
    #######################

    while arm_control.running:
        t = time()
        try:
            arm_inputs = parse_mobile_feedback(m)
            arm_control.update(t, arm_inputs)

            arm_control.send()
        except KeyboardInterrupt:
            arm_control.transition_to(t, ArmControlState.EXIT)
            m.set_led_color('red')

        if m.get_button_state(4):
            arm_control.transition_to(t, ArmControlState.EXIT)
            m.set_led_color('red')
