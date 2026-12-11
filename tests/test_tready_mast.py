"""Tready mast demo (kits/tready/tready_mast_demo.py)."""

from types import SimpleNamespace


def make_teleop(camera):
    from kits.camera.pan_tilt_mast import CameraMastTeleopState, MastController

    velocities = []
    controller = SimpleNamespace(
        camera=camera,
        mast=SimpleNamespace(set_velocity=lambda t, v: velocities.append(v)),
    )
    controller.set_camera = MastController.set_camera.__get__(controller)
    return CameraMastTeleopState(controller), velocities


def test_mast_idle_input_stops_the_mast_and_leaves_the_camera_as_it_is():
    """Idle inputs fill the gap while a layout is sent; they mustn't make the light flicker."""
    from contextlib import nullcontext

    from kits.camera.pan_tilt_mast import MastInputs

    for light_enable, light_pwm in [(True, 0.4), (False, 0.2)]:
        camera = SimpleNamespace(lock=nullcontext(), light_enable=light_enable, light_pwm=light_pwm, zoom_level=2.0)
        teleop, velocities = make_teleop(camera)
        teleop.receive_inputs(0.0, MastInputs.idle())
        assert velocities == [[0.0, 0.0]] and teleop.update(0.0) is None
        assert (camera.light_enable, camera.light_pwm, camera.zoom_level) == (light_enable, light_pwm, 2.0)


def test_light_stays_on_while_the_drive_layout_is_sent_again():
    """Drive, then idle (a layout being sent), then drive again: the light is on throughout."""
    from contextlib import nullcontext

    from kits.camera.pan_tilt_mast import MastInputs
    from kits.tready.tready_mast_demo import MAST_IDLE

    light = []

    class Camera:
        lock = nullcontext()
        zoom_level = light_pwm = None

        @property
        def light_enable(self):
            return light[-1]

        @light_enable.setter
        def light_enable(self, value):
            light.append(value)

    teleop, _ = make_teleop(Camera())
    drive = MastInputs(0.0, 0.0, False, 1.0, True, 0.4)
    for inputs in [MAST_IDLE, MastInputs.idle(), drive, MastInputs.idle(), MastInputs.idle(), drive]:
        teleop.receive_inputs(0.0, inputs)
    assert light == [False, True, True], "off at startup, then on, and never off in between"
