"""Fakes and helpers shared by the Tready test files (test_tready*.py)."""

import json
from types import SimpleNamespace

import numpy as np
from conftest import REPO_ROOT

CONFIG_DIR = REPO_ROOT / "kits" / "tready" / "config"


def disconnected_state():
    from kits.tready.treaded_base_core_legacy import TreadyDisconnectedState

    return TreadyDisconnectedState


def poll_updater(updater, m):
    from kits.common.mobile_io import MobileIODevice

    if isinstance(updater, MobileIODevice):
        return updater.poll(0.0)
    return updater.parse_mobile_io_feedback(m)  # the legacy updater, until the joystick arm demo is migrated


class FakeTablet:
    """A tablet behind hebi's real MobileIO class: records what is sent, and can refuse layouts or stop responding."""

    def __init__(self):
        import hebi
        from hebi._internal.mobile_io import MobileIO

        self.sent = []  # ("layout", name), ("led", color), or ("cmd", None)
        self.confirms, self.online = True, True
        self.axes, self.buttons, self.prev = {}, {}, {}
        self.rings = []  # (button, value) for each ring the tablet was told to set
        self.acks_rings = True
        self.texts = []  # the text display's contents in each layout sent
        self.colors = []  # the LED widgets' colors in each layout sent
        tablet = self

        class Group:
            def send_command(self, cmd, *args):
                tablet.sent.append(("cmd", None))
                return True

            def send_command_with_acknowledgement(self, cmd, *args):
                self.send_command(cmd)
                rings = [(i, int(cmd.io.e.get_int(i)[0])) for i in range(1, 9) if cmd.io.e.has_int(i)[0]]
                tablet.rings.extend(rings)
                return tablet.acks_rings or not rings

            def send_layout(self, layout_file=None, layout=None, timeout_ms=None):
                display = next(w for w in layout if w["type"] == "text display")
                tablet.sent.append(("layout", display["id"]))
                tablet.texts.append(display["parameters"]["text"][0])
                tablet.colors.append([w["parameters"]["color"] for w in layout if w["type"] == "led"])
                return tablet.confirms

        class RecordingMobileIO(MobileIO):
            def update(self, timeout_ms=None):
                return tablet.online

            def get_axis_state(self, i):
                return tablet.axes.get(i, 0.0)

            def get_button_state(self, i):
                return bool(tablet.buttons.get(i, 0))

            def get_button_diff(self, i):
                return tablet.buttons.get(i, 0) - tablet.prev.get(i, 0)

            def set_led_color(self, color, blocking=True):
                tablet.sent.append(("led", color))
                return super().set_led_color(color, blocking)

        self.m = object.__new__(RecordingMobileIO)
        self.m._group, self.m._cmd = Group(), hebi.GroupCommand(1)

    def press(self, **buttons):
        self.prev = dict(self.buttons)
        self.buttons.update({int(k[1:]): v for k, v in buttons.items()})

    def layouts(self):
        return [v for kind, v in self.sent if kind == "layout"]


def copy_layout(directory, name, source):
    """A copy of a real layout whose text display is renamed ``name``, so tests can tell the layouts apart."""
    widgets = json.loads((CONFIG_DIR / "layouts" / source).read_text(encoding="utf-8"))
    next(w for w in widgets if w["type"] == "text display")["id"] = name
    path = directory / name
    path.write_text(json.dumps(widgets), encoding="utf-8")
    return path


class ArmDemo:
    """The demo's device and layout configs, stepped one poll at a time on a fake clock."""

    def __init__(self, monkeypatch, directory, use_gripper=False):
        from kits.tready import mobile_io_manager_legacy as mm
        from kits.tready.treaded_base_arm_joystick_control import ArmJoystickInputs, make_teleop_layout_configs
        from kits.tready.treaded_base_legacy import TreadyTeleopState

        self.now = 1000.0
        monkeypatch.setattr(mm, "monotonic", lambda: self.now)
        self.tablet = FakeTablet()
        self.ARM = mm.MobileIOModes.ARM
        self.gripper = fake_gripper(0.0)  # stands in for the arm controller's, which applies each toggle
        self.device = mm.MobileIOUpdater(
            self.tablet.m,
            make_teleop_layout_configs(
                copy_layout(directory, "drive.json", "TreadwardJoystickArmController.json"),
                copy_layout(directory, "arm.json", f"TreadwardJoystickArmControls{'Gripper' if use_gripper else ''}Controller.json"),
                (lambda: {4: self.gripper.state == 1.0}) if use_gripper else None,
            ),
            quit_button=8,
            other_idle_inputs=(ArmJoystickInputs.idle(),),
            alternates={TreadyTeleopState: (self.ARM,)},
        )
        self.enter("TreadyTeleopState")
        self.poll()
        assert self.showing == "drive.json"

    def enter(self, state):
        from kits.tready import treaded_base_legacy as treaded_base

        cls = disconnected_state() if state == "Disconnected" else getattr(treaded_base, state)
        self.device.base_transition_handler(SimpleNamespace(), object.__new__(cls))

    def poll(self, dt=0.01):
        self.now += dt
        result = poll_updater(self.device, self.tablet.m)
        if result is not None and result[1].gripper_toggle:
            self.gripper.toggle()
        self.tablet.prev = dict(self.tablet.buttons)
        return result

    def tap_switch(self):
        """Press and release the Arm / Drive button, then give the new layout a poll to be sent."""
        self.tablet.press(b3=1)
        self.poll()
        self.tablet.press(b3=0)
        self.poll()
        return self.poll()

    def to_arm(self):
        self.tap_switch()
        assert self.showing == "arm.json"
        self.tablet.sent.clear()

    @property
    def showing(self):
        return self.device.layout_configs[self.device.active_key].layout_path.name


def assert_no_motion(inputs):
    base, arm = inputs
    assert base.flippers == [0.0] * 4 and base.base_motion.x == 0 and base.base_motion.rz == 0
    assert not (base.home or base.align_flippers or base.torque_mode or arm.home)
    assert not arm.gripper_toggle and arm.gripper_closed is None, "the gripper is left alone"
    assert not np.any(arm.delta_xyz) and not np.any(arm.delta_rot_xyz)


def fake_ar_arm(targets, goals):
    """Enough of a hebi arm for ArmMobileIOControl: records the IK targets and goals it is asked for."""
    return SimpleNamespace(
        size=6,
        update=lambda: True,
        ik_target_xyz_so3=lambda seed, xyz, rot: targets.append(np.array(xyz)) or np.zeros(6),
        set_goal=goals.append,
        last_feedback=SimpleNamespace(position_command=np.zeros(6), position=np.zeros(6)),
        pending_command=SimpleNamespace(led=SimpleNamespace(color=None)),
    )


def fake_gripper(state):
    gripper = SimpleNamespace(state=state)
    gripper.close = lambda: setattr(gripper, "state", 1.0)
    gripper.open = lambda: setattr(gripper, "state", 0.0)
    gripper.toggle = lambda: setattr(gripper, "state", 1.0 - gripper.state)
    return gripper
