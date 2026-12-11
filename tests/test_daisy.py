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


def test_daisy_startup_layout_has_stand_up_and_quit():
    with open(ji.STARTUP_LAYOUT_FILE) as f:
        widgets = {channel: widget for widget in json.load(f) for channel in widget["channels"]}

    assert set(widgets) == {f"b{ji.STAND_UP_BUTTON}", f"b{ji.QUIT_BUTTON}"}
    assert widgets[f"b{ji.STAND_UP_BUTTON}"]["parameters"] == {"text": ["Stand Up"], "mode": "momentary"}
    assert ji.STAND_UP_BUTTON != ji.STANCE_BUTTON, "a press can't carry into the drive layout's stance toggle"


class StartupMobileIO:
    """A Mobile IO for wait_for_stand_up: each update reads the next of samples, {button: state}; None is no feedback."""

    def __init__(self, *samples):
        self.samples = list(samples)
        self.buttons = {}
        self.layouts = []
        self.reset = False

    def send_layout(self, layout_file):
        self.layouts.append(layout_file)
        return True

    def set_led_color(self, color, blocking=True):
        pass

    def clear_text(self, blocking=True):
        pass

    def add_text(self, message, blocking=True):
        pass

    def update(self, timeout_ms=None):
        sample = self.samples.pop(0)
        if sample is None:
            return False
        self.buttons = sample
        return True

    def get_button_state(self, index):
        return self.buttons.get(index, 0)

    def resetUI(self):
        self.reset = True


def until_samples_run_out(mio):
    return lambda: bool(mio.samples)


def test_stand_up_waits_for_a_press_on_the_startup_layout():
    up = {ji.STAND_UP_BUTTON: 1}
    mio = StartupMobileIO({}, None, {}, up)

    assert ji.wait_for_stand_up(mio, until_samples_run_out(mio))
    assert mio.layouts == [ji.STARTUP_LAYOUT_FILE]
    assert not mio.samples, "it waited, through lost feedback, until Stand Up was pressed"


def test_stand_up_held_from_before_the_layout_does_not_count():
    up = {ji.STAND_UP_BUTTON: 1}
    mio = StartupMobileIO(up, up, {}, {}, up)

    assert ji.wait_for_stand_up(mio, until_samples_run_out(mio))
    assert not mio.samples, "only the press after the release counted"

    mio = StartupMobileIO(up, up)
    assert not ji.wait_for_stand_up(mio, until_samples_run_out(mio)), "never released, so never started"


def test_quit_on_the_startup_layout_ends_the_wait():
    mio = StartupMobileIO({}, {ji.QUIT_BUTTON: 1}, {ji.STAND_UP_BUTTON: 1})

    assert not ji.wait_for_stand_up(mio, until_samples_run_out(mio))


def test_daisy_does_not_move_if_quit_before_standing_up(monkeypatch):
    """Hexapod._start: Quit on the startup layout stops the demo before the stand-up sequence."""
    from kits.daisy.components.hexapod import Hexapod

    hexapod = Hexapod(config=None, params=None)
    hexapod._mobile_io = StartupMobileIO({}, {ji.QUIT_BUTTON: 1})
    stood_up, stopped = [], []
    monkeypatch.setattr(Hexapod, "_soft_startup", lambda self, *args: stood_up.append(args))
    hexapod.add_on_stop_callback(lambda: stopped.append(True))

    hexapod._start()

    assert not stood_up, "no stand-up motion"
    assert stopped and hexapod._mobile_io.reset, "the demo stopped and the Mobile IO got its default layout back"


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


def test_daisy_config_file():
    """resources/daisy.cfg.yaml gives Daisy's modules, gains, rates and gait parameters, as daisy.py used to hard-code."""
    import os

    from kits.common.config import load_config
    from kits.daisy import daisy
    from kits.daisy.components.configuration import HexapodConfig, Parameters

    args = daisy.parse_args(["daisy.cfg.yaml", "--imitation"])
    cfg = load_config(args.config, daisy.CONFIG_DIR)
    config, params = HexapodConfig(cfg, args.imitation), Parameters(cfg)
    assert config.family == "Daisy" and config.is_imitation
    assert config.module_names == [f"L{leg}_J{j}_{part}" for leg in range(1, 7) for j, part in ((1, "base"), (2, "shoulder"), (3, "elbow"))]
    assert (config.robot_feedback_frequency, config.robot_command_lifetime) == (200, 500)
    assert os.path.exists(config.gains_file)
    assert all(os.path.exists(os.path.join(params.resource_directory, f"{side}.hrdf")) for side in ("left", "right"))
    assert (params.stance_radius, params.default_body_height, params.joystick_dead_zone) == (0.55, 0.21, 0.05)
    assert daisy.parse_args(["daisy.cfg.yaml"]).mobile_io_name == "mobileIO"


def test_daisy_finds_all_its_modules(imitation, lookup):
    """create_group waits until all of Daisy's modules are found."""
    from conftest import unique_family

    from kits.common.config import load_config
    from kits.daisy import daisy
    from kits.daisy.components.configuration import HexapodConfig
    from kits.daisy.components.hexapod import create_group

    cfg = load_config("daisy.cfg.yaml", daisy.CONFIG_DIR)
    cfg.families = [unique_family("daisy")]
    imitation([(cfg.families[0], name) for name in cfg.names])
    assert create_group(HexapodConfig(cfg)).size == 18


def test_daisy_sets_the_mobile_io_feedback_rate(monkeypatch):
    """--mobile-io-frequency reaches the Mobile IO's group."""
    import kits.common.mobile_io
    from kits.daisy.components import configuration

    phone = SimpleNamespace(_group=SimpleNamespace(feedback_frequency=None))
    monkeypatch.setattr("time.sleep", lambda s: None)
    monkeypatch.setattr("hebi.Lookup", lambda: "lookup")
    monkeypatch.setattr(kits.common.mobile_io, "wait_for_mobile_io", lambda lookup, family, name: phone)
    assert configuration._controller_by_mobile_io_selector("Daisy", "mobileIO", 120.0) is phone
    assert phone._group.feedback_frequency == 120.0
