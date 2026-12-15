"""Tready tablet + gamepad arm demo (kits/tready/treaded_base_arm_gamepad_control.py)."""

from types import SimpleNamespace

import numpy as np
from tready_support import CONFIG_DIR, FakeTablet


def test_gamepad_mapping(fake_mobile_io):
    from kits.tready import treaded_base_arm_gamepad_control as demo
    from kits.tready.arm_jog import ARM_ROTATE_SCALE, ARM_WRIST_SCALE, ARM_XY_SCALE, ARM_Z_SCALE

    m = fake_mobile_io
    inputs = demo.parse_gamepad(m)
    assert not inputs.home and not inputs.gripper_toggle
    assert not inputs.delta_xyz.any() and not inputs.delta_rot_xyz.any(), "nothing touched: no motion"

    m.axes.update({demo.LEFT_Y: 1.0, demo.LEFT_X: 1.0, demo.RIGHT_TRIGGER: 1.0, demo.RIGHT_Y: -1.0, demo.RIGHT_X: -1.0})
    m.press(**{f"b{demo.RIGHT_BUMPER}": 1, f"b{demo.HOME_BTN}": 1})
    inputs = demo.parse_gamepad(m)
    xy, z, rot, wrist = ARM_XY_SCALE, ARM_Z_SCALE, ARM_ROTATE_SCALE, ARM_WRIST_SCALE
    np.testing.assert_allclose(inputs.delta_xyz, [xy, -xy, z], err_msg="left stick up/right, right trigger")
    np.testing.assert_allclose(inputs.delta_rot_xyz, [-rot, rot, wrist], err_msg="right stick down/left, right bumper")
    assert inputs.home

    m.axes.update({demo.RIGHT_TRIGGER: 0.0, demo.LEFT_TRIGGER: 1.0})
    m.press(**{f"b{demo.RIGHT_BUMPER}": 0, f"b{demo.LEFT_BUMPER}": 1})
    inputs = demo.parse_gamepad(m)
    assert inputs.delta_xyz[2] == -z and inputs.delta_rot_xyz[2] == -wrist, "left trigger and bumper: the other way"


def test_gamepad_is_found_in_the_robots_family_unless_the_arm_config_overrides_it():
    """The gamepad is in the robot's family, as the tablet is, so the shipped configs don't name it."""
    import hebi

    from kits.tready import treaded_base_arm_gamepad_control as demo

    base_cfg = hebi.config.load_config(str(CONFIG_DIR / "tready.cfg.yaml"))
    arm_cfg = hebi.config.load_config(str(CONFIG_DIR / "tready-arm-A-2240-06G.cfg.yaml"))
    assert demo.gamepad_address(base_cfg, arm_cfg) == ("Tready", "gamepadIO")

    arm_cfg.user_data.update(gamepad_family="Bench", gamepad_name="pad2")
    assert demo.gamepad_address(base_cfg, arm_cfg) == ("Bench", "pad2")


def test_gamepad_gripper_toggles_once_per_press(fake_mobile_io):
    from kits.tready import treaded_base_arm_gamepad_control as demo

    m = fake_mobile_io
    m.press(**{f"b{demo.GRIPPER_BTN}": 1})
    assert demo.parse_gamepad(m).gripper_toggle
    m.press(**{f"b{demo.GRIPPER_BTN}": 1})
    assert not demo.parse_gamepad(m).gripper_toggle, "held: no second toggle"
    m.press(**{f"b{demo.GRIPPER_BTN}": 0})
    assert not demo.parse_gamepad(m).gripper_toggle, "released: no toggle"


def test_deadzone():
    from kits.tready.treaded_base_arm_gamepad_control import DEADZONE, deadzone

    assert deadzone(DEADZONE / 2) == 0.0 and deadzone(-DEADZONE) == 0.0 and deadzone(float("nan")) == 0.0
    assert deadzone(1.0) == 1.0 and deadzone(-1.0) == -1.0
    assert 0.0 < deadzone(DEADZONE + 0.01) < 0.02, "rescaled to start from 0, so there's no jump at the edge"


def test_gamepad_device_returns_nothing_without_a_sample_and_never_quits(fake_mobile_io):
    from kits.common.gamepad import GamepadDevice

    online = True
    fake_mobile_io.update = lambda timeout_ms=0: online
    device = GamepadDevice(fake_mobile_io, lambda m: "inputs")
    assert device.poll() == "inputs"
    online = False
    assert device.poll() is None
    fake_mobile_io.press(**{f"b{i}": 1 for i in range(1, 9)})
    online = True
    device.poll()
    assert not device.quit_requested
    assert fake_mobile_io.calls == [], "nothing is sent to a gamepad"


def gamepad_demo_devices(fake_mobile_io):
    """The demo's devices, grouped as its main does, with the tablet on its drive layout."""
    from kits.common.gamepad import GamepadDevice
    from kits.common.input_device import DeviceGroup
    from kits.tready.demo_runner import drive_mobile_io
    from kits.tready.treaded_base_core import TreadyTeleopState
    from kits.tready.treaded_base_arm_gamepad_control import parse_gamepad

    tablet = FakeTablet()
    tablet_device = drive_mobile_io(tablet.m)
    tablet_device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    gamepad = SimpleNamespace(online=True)
    fake_mobile_io.update = lambda timeout_ms=0: gamepad.online
    group = DeviceGroup((tablet_device, 1), GamepadDevice(fake_mobile_io, parse_gamepad), required=tablet_device)
    return tablet, gamepad, group


def test_without_the_tablet_the_arm_holds_too(fake_mobile_io):
    from kits.arms.joystick_control import ArmJoystickInputs
    from kits.tready.treaded_base_core import TreadyInputs

    tablet, gamepad, group = gamepad_demo_devices(fake_mobile_io)
    base, arm = group.poll()
    assert isinstance(base, TreadyInputs) and isinstance(arm, ArmJoystickInputs)

    gamepad.online = False
    base, arm = group.poll()
    assert isinstance(base, TreadyInputs) and arm is None, "gamepad gone: only the arm gets nothing, and holds"

    gamepad.online, tablet.online = True, False
    assert group.poll() is None, "tablet gone: no controller gets inputs, so the arm holds too"

    tablet.online = True
    assert group.poll() is not None, "both resume when the tablet is back"


def test_the_tablet_shows_the_arm_state(fake_mobile_io):
    from kits.arms.arm_controller import ArmOvertorqueState
    from kits.common.state_machine import DisconnectedState
    from kits.tready.treaded_base_arm_gamepad_control import show_arm_status

    _, _, group = gamepad_demo_devices(fake_mobile_io)
    tablet_device = group.devices[0][0]
    arm = SimpleNamespace(handlers=[])
    arm.add_transition_handler = arm.handlers.append
    show_arm_status(tablet_device, arm)
    (on_transition,) = arm.handlers

    on_transition(arm, object.__new__(ArmOvertorqueState))
    assert "Arm: Torque limit exceeded: press Y to clear" in tablet_device._status()[0]
    on_transition(arm, object.__new__(DisconnectedState))
    assert "Arm: No gamepad input: holding" in tablet_device._status()[0]
