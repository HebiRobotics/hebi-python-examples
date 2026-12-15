"""Helpers shared across kits: kits/common/utils.py, the config helpers in kits/common/config.py,
the Mobile IO helpers in kits/common/mobile_io.py, load_gains in kits/common/gains.py and the device
main loop in kits/common/input_device.py."""

import argparse
import math
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

from kits.common.config import add_log_argument, log_dir, user_data
from kits.common.input_device import DeviceGroup, InputDevice, run
from kits.common.utils import (
    clear_led,
    deadzone,
    roll_pitch_yaw,
    rotation_from_wxyz,
    rotation_x,
    rotation_y,
    rotation_z,
    set_led_color,
    timestamped_log_name,
)


def test_rotation_from_wxyz_matches_scipy():
    q = R.from_euler("xyz", [0.3, -0.2, 1.1])
    x, y, z, w = q.as_quat()
    assert np.allclose(rotation_from_wxyz([w, x, y, z]), q.as_matrix())
    # Not normalized: same rotation
    assert np.allclose(rotation_from_wxyz(np.array([w, x, y, z]) * 3.0), q.as_matrix())


def test_rotation_from_wxyz_is_nan_for_invalid_quaternions():
    """Callers skip a NaN pose, so an invalid orientation must not raise or become the identity."""
    assert np.all(np.isnan(rotation_from_wxyz(np.zeros(4))))
    assert np.all(np.isnan(rotation_from_wxyz(np.full(4, np.nan))))


def test_timestamped_log_name_has_no_colons():
    name = timestamped_log_name("arm")
    assert re.fullmatch(r"arm_\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}", name)


def test_no_log_option_turns_off_the_log_directory():
    parser = argparse.ArgumentParser()
    add_log_argument(parser, "some/logs")
    assert log_dir(parser.parse_args([]), "some/logs") == Path("some/logs")
    assert log_dir(parser.parse_args(["--no-log"]), "some/logs") is None
    assert "some/logs" in parser.format_help()


def test_user_data_takes_the_first_key_present():
    cfg = SimpleNamespace(user_data={"homing_duration": 3.0, "homing_time": None})
    # A key that is present wins even if its value is None, like dict.get
    assert user_data(cfg, "homing_time", "homing_duration", default=5.0) is None
    assert user_data(cfg, "missing", "homing_duration", default=5.0) == 3.0
    assert user_data(cfg, "missing", default=5.0) == 5.0
    assert user_data(SimpleNamespace(user_data=None), "missing") is None


def test_wait_for_mobile_io_retries_and_resets_the_lookup(monkeypatch):
    from kits.common import mobile_io

    found = object()
    results = [None] * 5 + [found]
    calls = []
    monkeypatch.setattr(mobile_io, "create_mobile_io", lambda lookup, family, name: calls.append((family, name)) or results.pop(0))
    monkeypatch.setattr(mobile_io, "sleep", lambda s: None)
    resets = []
    lookup = SimpleNamespace(reset=lambda: resets.append(len(calls)))

    assert mobile_io.wait_for_mobile_io(lookup, "Arm", reset_every=2) is found
    assert calls == [("Arm", "mobileIO")] * 6
    assert resets == [2, 4], "the lookup is reset every reset_every failed tries"


def test_wait_for_retries_until_found_or_out_of_attempts(capsys):
    from kits.common.state_machine import wait_for

    results = [None, None, "arm"]
    assert wait_for(lambda: results.pop(0), "the arm", period=0.0) == "arm"
    assert capsys.readouterr().out == "Looking for the arm...\n" * 2
    tries = []
    assert wait_for(lambda: tries.append(1), "the arm", attempts=3, period=0.0) is None
    assert len(tries) == 3 and capsys.readouterr().out.count("Looking for") == 2, "no message or wait after the last try"


def test_set_mobile_io_instructions(fake_mobile_io, capsys):
    from kits.common.mobile_io import set_mobile_io_instructions

    set_mobile_io_instructions(fake_mobile_io, "Ready", color="green")
    assert [name for name, _ in fake_mobile_io.calls] == ["set_led_color", "clear_text", "add_text"]
    assert fake_mobile_io.calls[-1][1] == ("Ready",)
    set_mobile_io_instructions(fake_mobile_io, "Stopped")
    assert "set_led_color" not in [name for name, _ in fake_mobile_io.calls[3:]], "no color: the LED is left as it is"
    assert "[mobileIO] Ready" in capsys.readouterr().out


def test_load_gains_sends_several_times_and_only_warns_on_a_bad_file(monkeypatch, tmp_path, capsys):
    from kits.common import gains

    monkeypatch.setattr(gains, "sleep", lambda s: None)
    sent = []
    group = SimpleNamespace(size=2, send_command=sent.append)

    gains.load_gains(group, tmp_path / "missing.xml")
    assert sent == [] and "Could not load gains" in capsys.readouterr().out

    monkeypatch.setattr(gains.hebi, "GroupCommand", lambda size: SimpleNamespace(read_gains=lambda path: None))
    gains.load_gains(group, "gains.xml", sends=3)
    assert len(sent) == 3


class FakeController:
    def __init__(self, stop_after=None, name="", events=None):
        self.events = [] if events is None else events
        self.inputs = []
        self.stop_after = stop_after
        self.name = name
        self._running = False

    def start(self):
        self.events.append(f"{self.name or 'controller'}.start")
        self._running = True

    def stop(self):
        self.events.append(f"{self.name or 'controller'}.stop")
        self._running = False

    def start_logging(self, directory, prefix):
        self.events.append(f"log {prefix} in {directory}")

    @property
    def running(self):
        return self._running and (self.stop_after is None or len(self.inputs) < self.stop_after)

    def receive_inputs(self, inputs):
        self.inputs.append(inputs)


class FakeDevice:
    def __init__(self, samples, fail_on_start=False):
        self.samples = list(samples)
        self.events = None
        self.quit_requested = False
        self.fail_on_start = fail_on_start

    def attach(self, controllers):
        self.attached = controllers
        self.events = (controllers[0] if isinstance(controllers, list) else controllers).events
        self.events.append("device.attach")

    def start(self):
        self.events.append("device.start")
        if self.fail_on_start:
            raise RuntimeError("no device")

    def poll(self):
        self.events.append("device.poll")
        if not self.samples or self.samples[0] == "quit":
            self.quit_requested = True
        return self.samples.pop(0) if self.samples else None

    def flush(self):
        self.events.append("device.flush")

    def close(self):
        self.events.append("device.close")


def test_mobile_io_device_with_one_layout(fake_mobile_io, tmp_path, monkeypatch):
    """Sends its layout until acknowledged, parses samples, skips samples missing an axis, quits on the quit button,
    sends labels and status only from flush(), and says when the demo stops."""
    import json

    from kits.common import mobile_io
    from kits.common.input_device import InputDevice

    layout_file = tmp_path / "layout.json"
    widgets = [
        {"id": "j", "type": "joystick", "channels": ["a1", "a2"], "parameters": {}},
        {"id": "t", "type": "text display", "channels": [], "parameters": {"text": ["from the file"]}},
    ]
    layout_file.write_text(json.dumps(widgets))
    m = fake_mobile_io
    acks = [False, True]
    layouts = []
    m.send_layout = lambda layout: layouts.append(layout) or acks.pop(0)
    monkeypatch.setattr(mobile_io, "sleep", lambda s: None)

    device = mobile_io.MobileIODevice(m, layout_file, lambda m: m.get_axis_state(1), quit_button=8, idle_inputs="idle")
    assert isinstance(device, InputDevice)
    handlers = []
    device.attach(SimpleNamespace(add_transition_handler=handlers.append))
    assert handlers == [], "one layout: nothing to follow"

    device.start()
    assert len(layouts) == 2, "sent again until acknowledged"
    assert layouts[1] == mobile_io.compose_layout(widgets, "", "transparent")

    m.axes[1] = 0.5
    assert device.poll() == 0.5
    m.axes[2] = float("nan")
    assert device.poll() == "idle", "a sample missing one of the layout's axes isn't parsed"
    m.axes[2] = 0.0

    m.calls.clear()
    device.set_button_label(1, "Clear")
    device.set_status("Ready", "green")
    assert m.calls == []
    device.flush()
    assert [name for name, _ in m.calls] == ["set_button_label", "set_led_color", "clear_text", "add_text"]
    m.calls.clear()
    device.flush()
    assert m.calls == [], "nothing new to send"
    device.set_status("Homing", line="Arm")
    device.set_status("Driving", line="Base")
    device.set_status("Done", line="Arm")
    assert device._status() == ("Ready\nArm: Done\nBase: Driving", "green"), "lines keep their order; color is kept"
    device.set_status("", line="Arm")
    assert device._status()[0] == "Ready\nBase: Driving", "an empty line is hidden"
    assert not device.quit_requested

    m.press(b8=1)
    assert device.poll() is None
    assert device.quit_requested

    device.close()
    assert ("add_text", ("Demo stopped.",)) in m.calls, "in place of every line"


def test_run_feeds_samples_until_the_device_quits():
    controller, device = FakeController(), FakeDevice([1, None, 2])
    assert isinstance(device, InputDevice)
    run(controller, device)
    assert controller.inputs == [1, 2], "None (no sample) isn't passed on"
    ev = controller.events
    assert ev[:3] == ["device.attach", "device.start", "controller.start"]
    assert ev[-2:] == ["controller.stop", "device.close"], "the controller stops before the device closes"
    assert ev.count("device.flush") == 4, "flushed after every poll"


def test_run_stops_when_the_controller_stops():
    controller, device = FakeController(stop_after=2), FakeDevice([1, 2, 3, 4])
    run(controller, device)
    assert controller.inputs == [1, 2] and not device.quit_requested
    assert controller.events[-1] == "device.close"


def test_run_closes_the_device_if_starting_fails():
    controller, device = FakeController(), FakeDevice([], fail_on_start=True)
    try:
        run(controller, device)
    except RuntimeError:
        pass
    else:
        raise AssertionError("the start error propagates")
    assert "controller.start" not in controller.events and "controller.stop" not in controller.events
    assert controller.events[-1] == "device.close"


def test_run_feeds_each_controller_its_own_input(tmp_path):
    events = []
    base, arm = FakeController(name="Base", events=events), FakeController(name="Arm", events=events)
    device = FakeDevice([(1, "a"), (None, "b"), None, (2, None)])
    run([base, arm], device, log_dir=tmp_path)
    assert device.attached == [base, arm]
    assert base.inputs == [1, 2] and arm.inputs == ["a", "b"], "a None entry isn't passed on"
    assert events[:6] == ["device.attach", "device.start", f"log base in {tmp_path}", "Base.start", f"log arm in {tmp_path}", "Arm.start"]
    assert events[-3:] == ["Arm.stop", "Base.stop", "device.close"], "stopped in reverse order, then closed"


def test_run_rejects_a_sample_with_the_wrong_number_of_inputs():
    events = []
    base, arm = FakeController(name="Base", events=events), FakeController(name="Arm", events=events)
    try:
        run([base, arm], FakeDevice([(1,)]))
    except ValueError:
        pass
    else:
        raise AssertionError("a 1-tuple for 2 controllers is an error")
    assert events[-3:] == ["Arm.stop", "Base.stop", "device.close"]


def test_run_does_not_feed_the_sample_that_quits():
    controller, device = FakeController(), FakeDevice([1, "quit"])
    run(controller, device)
    assert controller.inputs == [1]


def test_device_group_gives_each_device_its_controllers():
    events = []
    base, arm, mast = (FakeController(name=n, events=events) for n in ("Base", "Arm", "Mast"))
    base_device, arm_device = FakeDevice([1, None, None]), FakeDevice([("a", "m"), None, ("b", None)])
    run([base, arm, mast], DeviceGroup(base_device, (arm_device, 2)))
    assert base_device.attached is base, "a device on its own gets its controller alone"
    assert arm_device.attached == [arm, mast]
    assert base.inputs == [1] and arm.inputs == ["a", "b"] and mast.inputs == ["m"]
    assert events.count("device.close") == 2


def test_device_group_gives_a_device_with_a_count_of_one_a_list():
    """As run([controller], device): the device is attached to a list and returns a 1-tuple, which is unpacked."""
    base, arm = FakeController(name="Base"), FakeController(name="Arm")
    base_device, arm_device = FakeDevice([(1,), None, (2,)]), FakeDevice(["a", "b", None])
    run([base, arm], DeviceGroup((base_device, 1), arm_device))
    assert base_device.attached == [base] and arm_device.attached is arm
    assert base.inputs == [1, 2] and arm.inputs == ["a", "b"]


def test_device_group_rejects_a_sample_with_the_wrong_number_of_inputs():
    try:
        device = FakeDevice([(1, 2)])
        device.events = []
        DeviceGroup((device, 1)).poll()
    except ValueError:
        pass
    else:
        raise AssertionError("a 2-tuple from a device for 1 controller is an error")


def test_device_group_gives_no_inputs_without_its_required_device():
    base, arm = FakeController(name="Base"), FakeController(name="Arm")
    base_device, arm_device = FakeDevice([1, None, 2]), FakeDevice(["a", "b", "c"])
    run([base, arm], DeviceGroup(base_device, arm_device, required=base_device))
    assert base.inputs == [1, 2] and arm.inputs == ["a", "c"], "the arm's sample is dropped while the base has none"
    assert arm_device.samples == [], "the arm device was still polled"


def test_device_group_required_must_be_one_of_its_devices():
    try:
        DeviceGroup(FakeDevice([]), required=FakeDevice([]))
    except ValueError:
        pass
    else:
        raise AssertionError("a required device outside the group is an error")


def test_device_group_closes_every_device_if_one_fails():
    closed = []

    class Failing(FakeDevice):
        def close(self):
            raise RuntimeError("gone")

    class Recording(FakeDevice):
        def close(self):
            closed.append(self)

    last = Recording([])
    try:
        DeviceGroup(Failing([]), last).close()
    except RuntimeError:
        pass
    else:
        raise AssertionError("the close error propagates")
    assert closed == [last]


def test_axis_rotations_match_scipy():
    for axis, rotation in (("x", rotation_x), ("y", rotation_y), ("z", rotation_z)):
        expected = R.from_euler(axis, 0.7).as_matrix()
        assert np.allclose(rotation(0.7), expected)
        out = np.zeros((3, 3))
        assert rotation(0.7, out) is out and np.allclose(out, expected), "fills the given output"


def test_roll_pitch_yaw_matches_scipy():
    rpy = [0.3, -0.4, 2.0]
    assert np.allclose(roll_pitch_yaw(R.from_euler("xyz", rpy).as_matrix()), rpy)
    out = np.zeros((3, 2))
    roll_pitch_yaw(rotation_x(0.3), out[:, 1])
    assert np.allclose(out[:, 1], [0.3, 0.0, 0.0]), "fills the given output, a column of a larger array"
    assert np.isnan(roll_pitch_yaw(rotation_y(np.pi / 2))).all(), "NaN at gimbal lock"


def test_deadzone_zeroes_the_band_and_otherwise_passes_the_value_through():
    assert deadzone(0.05, 0.1) == 0.0 and deadzone(-0.1, 0.1) == 0.0, "within the band, edge included"
    assert deadzone(0.5, 0.1) == 0.5 and deadzone(-0.5, 0.1) == -0.5, "outside it: unchanged, so there is a jump at the edge"


def test_deadzone_can_rescale_so_the_output_starts_from_zero():
    assert deadzone(0.1 + 1e-9, 0.1, rescale=True) == pytest.approx(0.0, abs=1e-6)
    assert deadzone(1.0, 0.1, rescale=True) == 1.0 and deadzone(-1.0, 0.1, rescale=True) == -1.0
    assert deadzone(0.55, 0.1, rescale=True) == pytest.approx(0.5)


def test_deadzone_returns_nan_unless_told_what_to_return():
    assert math.isnan(deadzone(float("nan"), 0.1))
    assert deadzone(float("nan"), 0.1, nan=0.0) == 0.0


def test_led_helpers_send_one_command_to_the_whole_group():
    sent = []
    group = SimpleNamespace(size=3, send_command=sent.append)
    set_led_color(group, "red")
    clear_led(group)
    assert [len(cmd.led.color) for cmd in sent] == [3, 3]
    assert str(sent[0].led.color[0]) == "Color(R:255, G:0, B:0, A:255)"
    assert str(sent[1].led.color[0]) == "Color(R:0, G:0, B:0, A:0)", "transparent: the module's own LED color shows again"
