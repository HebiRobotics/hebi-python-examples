"""Tready mast demo (kits/tready/tready_mast_demo.py)."""

from types import SimpleNamespace


def test_mast_idle_input_stops_the_mast_and_leaves_the_light_on():
    from contextlib import nullcontext

    from kits.camera.pan_tilt_mast import (
        CameraMastTeleopState,
        MastController,
        MastInputs,
    )

    velocities = []
    camera = SimpleNamespace(lock=nullcontext())
    controller = SimpleNamespace(
        camera=camera,
        mast=SimpleNamespace(set_velocity=lambda t, v: velocities.append(v)),
    )
    controller.set_camera = MastController.set_camera.__get__(controller)
    teleop = CameraMastTeleopState(controller)
    teleop.receive_inputs(0.0, MastInputs.idle())
    assert velocities == [[0.0, 0.0]] and teleop.update(0.0) is None
    assert camera.light_enable and camera.light_pwm == 0.4 and camera.zoom_level == 1.0
