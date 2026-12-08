"""Tready AR arm demo (kits/tready/treaded_base_arm_io_control.py)."""

from types import SimpleNamespace

import numpy as np
from tready_support import FakeTablet, copy_layout, fake_gripper, poll_updater


def test_ar_gripper_toggles_per_press_and_a_new_layout_leaves_it(monkeypatch, tmp_path):
    """The AR layout's Gripper was a toggle: a layout sent again reset it, and the demo then opened the gripper."""
    from kits.arms.arm_controller import ArmController
    from kits.arms.pose_teleop import PoseInputs
    from kits.common import mobile_io
    from kits.tready import treaded_base_arm_io_control as demo
    from kits.tready import tready_mobile_io as mm
    from kits.tready.treaded_base import TreadyTeleopState

    now = [1000.0]
    monkeypatch.setattr(mobile_io, "monotonic", lambda: now[0])
    tablet = FakeTablet()
    # The fake tablet reports no phone pose: give it one at the origin
    monkeypatch.setattr(type(tablet.m), "position", property(lambda self: np.zeros(3)), raising=False)
    monkeypatch.setattr(type(tablet.m), "orientation", property(lambda self: np.array([1.0, 0.0, 0.0, 0.0])), raising=False)
    gripper = fake_gripper(0.0)
    gripper.close = lambda: setattr(gripper, "state", 1.0)
    ring = demo.BUTTONS["gripper"]
    updater = mm.TreadyMobileIO(
        tablet.m,
        {
            TreadyTeleopState: mobile_io.LayoutConfig(
                copy_layout(tmp_path, "ar.json", "TreadwardARArmController.json"),
                demo.parse_drive_mode,
                button_outputs=lambda: {ring: gripper.state == 1.0},
            )
        },
        quit_button=demo.BUTTONS["quit"],
        other_idle_inputs=(PoseInputs.idle(),),
    )
    controller = SimpleNamespace(gripper=gripper, prefix="")
    for name in ("set_gripper", "toggle_gripper", "apply_gripper"):
        setattr(controller, name, getattr(ArmController, name).__get__(controller))

    def poll(**buttons):
        tablet.press(**buttons)
        now[0] += 0.01
        result = poll_updater(updater, tablet.m)
        tablet.prev = dict(tablet.buttons)
        if result is not None:
            controller.apply_gripper(result[1])
        return result

    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    poll()
    poll(b4=1)
    assert gripper.state == 1.0
    poll()  # still held: not a new press
    poll(b4=0)
    assert gripper.state == 1.0 and (ring, 1) in tablet.rings
    # A layout sent again resets every button: the gripper stays closed, and its ring is lit again
    tablet.rings.clear()
    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    poll()
    poll()
    assert gripper.state == 1.0 and tablet.rings == [(ring, 1)]
    poll(b4=1)
    assert gripper.state == 0.0
