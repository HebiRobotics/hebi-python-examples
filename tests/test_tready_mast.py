"""Tready mast demo (kits/tready/tready_mast_demo.py)."""

from types import SimpleNamespace


def test_mast_held_input_stops_the_mast_and_leaves_the_light_on():
    from contextlib import nullcontext

    from kits.camera.pan_tilt_mast import CameraMastTeleopState, MastInputs

    velocities, transitions = [], []
    camera = SimpleNamespace(lock=nullcontext())
    controller = SimpleNamespace(
        camera=camera,
        mast=SimpleNamespace(set_velocity=lambda t, v: velocities.append(v)),
        transition_to=transitions.append,
    )
    CameraMastTeleopState(controller).receive_inputs(0.0, MastInputs.idle())
    assert velocities == [[0.0, 0.0]] and transitions == []
    assert camera.light_enable and camera.light_pwm == 0.4 and camera.zoom_level == 1.0
