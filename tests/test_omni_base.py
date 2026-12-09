"""The omni base (kits/bases/omni_base.py) on its own thread, against imitated wheels."""

import time

import numpy as np
import pytest
from conftest import unique_family

from kits.bases.omni_base import OmniBase

WHEELS = ["W1", "W2", "W3"]


@pytest.fixture
def base(imitation):
    family = unique_family("omni")
    group = imitation([(family, name) for name in WHEELS])[family]
    base = OmniBase(group)
    yield base
    if base.running:
        base.stop()


def wheel_velocity(base):
    with base.lock:
        return np.array(base.pending_command.velocity)


def test_wheels_are_stopped_until_the_first_trajectory(base):
    base.start()
    time.sleep(0.2)
    assert np.all(wheel_velocity(base) == 0.0), "nothing moves on startup"


def test_trajectory_drives_the_wheels_then_ramps_to_a_stop(base):
    base.start()
    base.build_smooth_velocity_trajectory(0.5, 0.0, 0.0, time.time())
    time.sleep(0.5)  # between the ramp up (0.15 s) and the ramp down (0.9 s)
    expected = base.vels_base_to_wheel @ np.array([0.5, 0.0, 0.0])
    assert np.allclose(wheel_velocity(base), expected)

    time.sleep(1.0)  # past the trajectory's end (1.2 s)
    assert np.allclose(wheel_velocity(base), 0.0)


def test_clear_motion_stops_the_wheels(base):
    base.start()
    base.build_smooth_velocity_trajectory(0.0, 0.0, 1.0, time.time())
    time.sleep(0.5)
    assert not np.allclose(wheel_velocity(base), 0.0)

    base.clear_motion()
    time.sleep(0.1)
    assert np.all(wheel_velocity(base) == 0.0)


def test_stop_ends_the_thread_and_stops_the_wheels(base):
    base.start()
    base.build_smooth_velocity_trajectory(0.5, 0.0, 0.0, time.time())
    time.sleep(0.3)
    assert not np.allclose(base.group.get_next_feedback().velocity_command, 0.0)

    base.stop()
    assert not base.running
    time.sleep(0.1)
    assert np.allclose(base.group.get_next_feedback().velocity_command, 0.0), "the last command sent stops the wheels"
