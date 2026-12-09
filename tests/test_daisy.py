import json
from types import SimpleNamespace

import pytest

from kits.daisy.components import joystick_interface as ji


def test_daisy_layout_has_what_the_handler_reads():
    with open(ji.LAYOUT_FILE) as f:
        widgets = {channel: widget for widget in json.load(f) for channel in widget["channels"]}

    axes = {ji.ROTATE_AXIS, ji.HEIGHT_AXIS, ji.TRANSLATE_X_AXIS, ji.TRANSLATE_Y_AXIS}
    for axis in axes:
        assert f"a{axis}" in widgets
    assert widgets[f"b{ji.STANCE_BUTTON}"]["parameters"]["mode"] == "toggle"
    assert widgets[f"b{ji.QUIT_BUTTON}"]["parameters"]["mode"] == "momentary"
    assert widgets[f"a{ji.HEIGHT_AXIS}"]["parameters"]["snap"] == 0


class FakeHexapod:
    joystick_dead_zone = 0.05

    def __init__(self, mobile_io):
        self.mobile_io = mobile_io
        self.on_stop = []
        self.velocities = {}
        self.toggles = 0
        self.stop_requested = False

    def add_on_stop_callback(self, callback):
        self.on_stop.append(callback)

    def request_stop(self):
        self.stop_requested = True

    def toggle_mode(self):
        self.toggles += 1

    def __getattr__(self, name):
        if name.startswith("set_"):
            return lambda value: self.velocities.__setitem__(name[4:], value)
        raise AttributeError(name)


class FakeMobileIO:
    def __init__(self):
        self.layouts = []
        self.acks = [False, True]
        self.reset = False
        self.handlers = []
        self._group = SimpleNamespace(add_feedback_handler=self.handlers.append)

    def send_layout(self, layout_file):
        self.layouts.append(layout_file)
        return self.acks.pop(0)

    def resetUI(self):
        self.reset = True


def feedback(buttons=None, axes=None):
    buttons = buttons or {}
    axes = axes or {}
    io = SimpleNamespace(
        b=SimpleNamespace(get_int=lambda i: buttons.get(i, 0)),
        a=SimpleNamespace(get_float=lambda i: axes.get(i, 0.0)),
    )
    return [SimpleNamespace(io=io)]


@pytest.fixture
def daisy():
    hexapod = FakeHexapod(FakeMobileIO())
    ji.register_hexapod_event_handlers(hexapod)
    return hexapod


def test_daisy_sends_its_layout_until_acknowledged_and_resets_on_stop(daisy):
    assert daisy.mobile_io.layouts == [ji.LAYOUT_FILE, ji.LAYOUT_FILE]
    for callback in daisy.on_stop:
        callback()
    assert daisy.mobile_io.reset


def test_daisy_feedback_drives_the_hexapod(daisy):
    (handler,) = daisy.mobile_io.handlers

    handler(feedback(axes={ji.TRANSLATE_X_AXIS: 1.0, ji.TRANSLATE_Y_AXIS: 0.5, ji.HEIGHT_AXIS: -1.0, ji.ROTATE_AXIS: 0.02}))
    assert daisy.velocities == {
        "translation_velocity_x": pytest.approx(0.175),
        "translation_velocity_y": pytest.approx(-0.0875),
        "translation_velocity_z": pytest.approx(-0.175),
        "rotation_velocity_z": 0.0,  # inside the dead zone
    }

    handler(feedback(buttons={ji.STANCE_BUTTON: 1}))
    handler(feedback(buttons={ji.STANCE_BUTTON: 1}))
    assert daisy.toggles == 1
    handler(feedback())
    assert daisy.toggles == 2

    assert not daisy.stop_requested
    handler(feedback(buttons={ji.QUIT_BUTTON: 1}))
    assert daisy.stop_requested
