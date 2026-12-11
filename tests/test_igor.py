"""Igor II's Mobile IO handler and layouts (kits/igor2/components/joystick_interface.py), with fakes instead of hardware."""

import json
import math
from types import SimpleNamespace

from kits.igor2.components import joystick_interface as ji


def widgets(layout_file):
    with open(layout_file) as f:
        return {channel: widget for widget in json.load(f) for channel in widget["channels"]}


def test_igor_layouts_have_what_the_handlers_read():
    idle, run = widgets(ji.IDLE_LAYOUT_FILE), widgets(ji.RUN_LAYOUT_FILE)

    assert idle[f"b{ji.QUIT_BUTTON}"]["parameters"]["mode"] == "momentary"
    assert idle[f"b{ji.START_BUTTON}"]["parameters"]["mode"] == "momentary"
    axes = (ji.ARM_X_AXIS, ji.ARM_Y_AXIS, ji.STANCE_HEIGHT_AXIS, ji.I_TERM_AXIS, ji.WRIST_AXIS, ji.CHASSIS_YAW_AXIS, ji.CHASSIS_VEL_AXIS)
    for axis in axes:
        assert f"a{axis}" in run
    assert run[f"b{ji.BALANCE_TOGGLE_BUTTON}"]["parameters"]["mode"] == "toggle"
    for button in (ji.SOFT_SHUTDOWN_BUTTON, ji.RAISE_ARM_BUTTON, ji.LOWER_ARM_BUTTON):
        assert run[f"b{button}"]["parameters"]["mode"] == "momentary"


class Recorder:
    """Records each method call as ``calls[name] = args``."""

    def __init__(self):
        self.calls = {}

    def __getattr__(self, name):
        return lambda *args: self.calls.__setitem__(name, args)


class FakeIgor(Recorder):
    _joy_dead_zone = 0.05
    wheel_radius = 0.1
    wheel_base = 0.5
    started = True

    def __init__(self):
        super().__init__()
        self.left_arm, self.right_arm = Recorder(), Recorder()
        self.left_leg, self.right_leg = Recorder(), Recorder()
        self.chassis = Recorder()
        handlers = []
        self._mobile_io = SimpleNamespace(_group=SimpleNamespace(add_feedback_handler=handlers.append))
        self.handlers = handlers


def sample(axes=None, buttons=None):
    axes, buttons = axes or {}, buttons or {}
    io = SimpleNamespace(
        a=SimpleNamespace(get_float=lambda i: axes.get(i, 0.0)),
        b=SimpleNamespace(get_int=lambda i: buttons.get(i, 0)),
    )
    return [SimpleNamespace(io=io)]


def test_igor_handler_reads_the_run_layout():
    igor = FakeIgor()
    ji.register_igor_event_handlers(igor)
    (handler,) = igor.handlers

    handler(
        sample({ji.ARM_X_AXIS: 0.5, ji.CHASSIS_VEL_AXIS: 1.0, ji.I_TERM_AXIS: 0.3}, {ji.BALANCE_TOGGLE_BUTTON: 1, ji.RAISE_ARM_BUTTON: 1})
    )
    assert igor.left_arm.calls["set_x_velocity"] == (0.25,) and igor.right_arm.calls["set_x_velocity"] == (0.25,)
    assert igor.left_arm.calls["set_z_velocity"] == (0.2,)
    assert igor.chassis.calls["set_directional_velocity"] == (0.4,)
    assert igor.chassis.calls["set_i_term_adjustment"] == (0.3,)
    assert igor.calls["set_balance_controller_state"] == (False,), "the toggle turns balancing off"
    assert "request_stop" not in igor.calls

    handler(sample({ji.I_TERM_AXIS: math.nan}, {ji.QUIT_BUTTON: 1}))
    assert igor.chassis.calls["set_i_term_adjustment"] == (-1,), "no I-term slider on screen: no I term"
    assert igor.calls["request_stop"] == ()


def test_igor_finds_its_mobile_io_in_its_family():
    """Igor's configs don't name the Mobile IO: it is looked for in Igor's family, named mobileIO."""
    from pathlib import Path

    from kits.igor2.components.configuration import Igor2Config

    for config in sorted((Path(ji.__file__).parent.parent / "resources").glob("config*.yml")):
        cfg = Igor2Config(str(config))
        assert (cfg._mobile_io_family, cfg._mobile_io_name) == (cfg.family, "mobileIO"), config.name
