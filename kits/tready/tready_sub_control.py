"""Tready-Sub: a Tready base with optional leader/follower arms and an optional pan/tilt mast.

    python -m kits.tready.tready_sub_control tready_sub.cfg.yaml \
        --arms tready_sub_leader_arm.cfg.yaml tready_sub_follower_arm.cfg.yaml \
        --mast tready_sub_mast.cfg.yaml

The Mobile IO shows the shared Tready startup layout, then
``TreadwardSubDriveController.json`` while driving. The arms
and the camera mast are optional: leave out ``--arms`` / ``--mast`` to run
without them. Systems that are given must be present.

Buttons: 1 reset (homes base and mast; overrides base startup while starting
up), 2 torque mode, 3 follow, 4 haptic feedback, 5/7 flipper height,
6 recenter flippers, 8 quit. Left stick drives, right stick pans/tilts.
Each press of follow or haptic turns it on or off, and its button's ring is
lit while it is on.
"""

from __future__ import annotations

import typing

import hebi

from kits.arms.leader_follower import LeaderFollowerController, LeaderFollowerInputs
from kits.camera.pan_tilt_mast import MastInputs, create_mast_controller
from kits.common.config import add_config_argument, required_user_data
from kits.common.input_device import run
from kits.common.mobile_io import LayoutConfig, wait_for_mobile_io

from .demo_runner import LAYOUT_DIR, create_base_controller, demo_arg_parser, load_config, log_dir
from .treaded_base import TreadyStartupState, TreadyTeleopState
from .treaded_base_core import ChassisVelocity, TreadyInputs
from .tready_mobile_io import TreadyMobileIO, handle_torque_toggle, parse_flippers, torque_inputs

if typing.TYPE_CHECKING:
    from collections.abc import Callable

    from hebi._internal.mobile_io import MobileIO

BUTTONS = {"reset": 1, "torque": 2, "follow": 3, "haptic": 4, "height_up": 5, "recenter": 6, "height_down": 7, "quit": 8}
AXES = {"turn": 1, "forward": 2, "pan": 7, "tilt": 8}

STARTUP_LAYOUT = LAYOUT_DIR / "TreadwardStartupController.json"
DRIVE_LAYOUT = LAYOUT_DIR / "TreadwardSubDriveController.json"

MAST_IDLE = MastInputs(v_pan=0.0, v_tilt=0.0, home=False, zoom=1.0, light_enable=False, light_pwm=0.0)
ARM_IDLE = LeaderFollowerInputs()


def parse_drive(m: MobileIO) -> TreadyInputs:
    handle_torque_toggle(m, BUTTONS["torque"])
    torque = torque_inputs(m, BUTTONS["torque"])

    if m.get_button_state(BUTTONS["reset"]):
        return TreadyInputs(home=True, **torque)
    if m.get_button_state(BUTTONS["recenter"]):
        return TreadyInputs(align_flippers=True, **torque)
    return TreadyInputs(
        base_motion=ChassisVelocity(m.get_axis_state(AXES["forward"]), m.get_axis_state(AXES["turn"])),
        flippers=parse_flippers(m, BUTTONS["height_up"], BUTTONS["height_down"]),
        **torque,
    )


def make_parsers(has_arms: bool, has_mast: bool) -> tuple[Callable, Callable, Callable]:
    """Startup and drive parsers returning one input per controller present (base, [arms], [mast]), and the button rings
    to light.

    Follow and haptic are momentary buttons: each press turns the mode on or off, and the rings show which are on. The
    drive layout is sent again each time the base re-enters Teleop, which would turn toggle buttons off.
    """
    arm_modes = {"follow": False, "haptic": False}

    def others(arm_in: LeaderFollowerInputs, mast_in: MastInputs) -> tuple:
        return (*([arm_in] if has_arms else []), *([mast_in] if has_mast else []))

    def parse_startup(m: MobileIO):
        base_in = TreadyInputs(override_startup=bool(m.get_button_state(BUTTONS["reset"])))
        return (base_in, *others(ARM_IDLE, MAST_IDLE))

    def parse_drive_mode(m: MobileIO):
        for name, on in arm_modes.items():
            if m.get_button_diff(BUTTONS[name]) == 1:
                arm_modes[name] = not on
        arm_in = LeaderFollowerInputs(follow=arm_modes["follow"], haptic_fbk=arm_modes["haptic"])
        mast_in = MastInputs(
            v_pan=-m.get_axis_state(AXES["pan"]),
            v_tilt=-m.get_axis_state(AXES["tilt"]),
            home=bool(m.get_button_state(BUTTONS["reset"])),
            zoom=1.0,
            light_enable=False,
            light_pwm=0.0,
        )
        return (parse_drive(m), *others(arm_in, mast_in))

    def button_rings() -> dict[int, bool]:
        return {BUTTONS[name]: on for name, on in arm_modes.items()}

    return parse_startup, parse_drive_mode, button_rings


if __name__ == "__main__":
    parser = demo_arg_parser("Tready-Sub: base with optional leader/follower arms and camera mast")
    add_config_argument(
        parser,
        "arms",
        "Leader and follower arm configs, e.g. tready_sub_leader_arm.cfg.yaml tready_sub_follower_arm.cfg.yaml",
        option=True,
        nargs=2,
    )
    add_config_argument(parser, "mast", "Camera mast config, e.g. tready_sub_mast.cfg.yaml", option=True)
    args = parser.parse_args()
    cfg = load_config(args.base_config)
    leader_cfg, follower_cfg = (load_config(name) for name in args.arms) if args.arms else (None, None)
    mast_cfg = load_config(args.mast) if args.mast else None
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving. Systems named on the command line are required.
    m = wait_for_mobile_io(lookup, cfg.families[0])

    base_control = create_base_controller(cfg, lookup)
    arm_control = None
    if leader_cfg is not None:
        leader = hebi.arm.create_from_config(leader_cfg, lookup)
        follower = hebi.arm.create_from_config(follower_cfg, lookup)
        arm_control = LeaderFollowerController(follower, leader, home_position=required_user_data(follower_cfg, "home_position"))
    mast_control = create_mast_controller(mast_cfg, lookup) if mast_cfg is not None else None

    parse_startup, parse_drive_mode, button_rings = make_parsers(arm_control is not None, mast_control is not None)
    device = TreadyMobileIO(
        m,
        {
            TreadyStartupState: LayoutConfig(STARTUP_LAYOUT, parse_startup),
            TreadyTeleopState: LayoutConfig(
                DRIVE_LAYOUT, parse_drive_mode, button_outputs=button_rings if arm_control is not None else None
            ),
        },
        quit_button=BUTTONS["quit"],
        other_idle_inputs=(*([ARM_IDLE] if arm_control is not None else []), *([MAST_IDLE] if mast_control is not None else [])),
    )

    controllers = [c for c in (base_control, arm_control, mast_control) if c is not None]
    run(controllers, device, log_dir=log_dir(args))
