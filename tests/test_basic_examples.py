"""Unit tests for basic actuator examples without hardware."""

import runpy
import sys
import types

import numpy as np

from conftest import REPO_ROOT


def test_command_vel_w_feedback_counters_gyro_z(monkeypatch):
    """Issue #28: commanded velocity should negate gyro z to counter measured rotation."""
    sent_velocities = []

    class FakeGroupCommand:
        def __init__(self, size):
            self.velocity = np.zeros(size)

    class FakeGroupFeedback:
        def __init__(self, size):
            self.gyro = np.array([[0.1, -0.2, 1.5]])

    class FakeGroup:
        size = 1

        def start_log(self, *args, **kwargs):
            return None

        def get_next_feedback(self, reuse_fbk=None):
            return reuse_fbk

        def send_command(self, cmd):
            sent_velocities.append(np.array(cmd.velocity, copy=True))

        def stop_log(self):
            return None

    class FakeLookup:
        def get_group_from_names(self, families, names):
            return FakeGroup()

    fake_hebi = types.ModuleType("hebi")
    fake_hebi.Lookup = FakeLookup
    fake_hebi.GroupCommand = FakeGroupCommand
    fake_hebi.GroupFeedback = FakeGroupFeedback
    fake_hebi.util = types.SimpleNamespace(plot_logs=lambda *args, **kwargs: None)

    fake_pyplot = types.ModuleType("matplotlib.pyplot")
    fake_matplotlib = types.ModuleType("matplotlib")
    fake_matplotlib.pyplot = fake_pyplot

    timestamps = iter([0.0, 0.0, 5.0])
    fake_time = types.ModuleType("time")
    fake_time.sleep = lambda _s: None
    fake_time.time = lambda: next(timestamps)

    monkeypatch.setitem(sys.modules, "hebi", fake_hebi)
    monkeypatch.setitem(sys.modules, "matplotlib", fake_matplotlib)
    monkeypatch.setitem(sys.modules, "matplotlib.pyplot", fake_pyplot)
    monkeypatch.setitem(sys.modules, "time", fake_time)

    script_path = REPO_ROOT / "basic" / "actuator" / "03f_command_vel_w_feedback.py"
    runpy.run_path(str(script_path), run_name="__main__")

    assert len(sent_velocities) == 1
    np.testing.assert_allclose(sent_velocities[0], np.array([-1.5]))
