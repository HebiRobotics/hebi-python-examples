"""Shared fixtures: simulated HEBI modules via the ``hebi imitation`` CLI.

Run from the repo root:  python -m pytest tests

Safety: every simulated device gets a unique ``pytest-<id>`` family, so tests
never look up (or command) real robots that may be on the same network.

Only one ``hebi imitation`` process can run at a time (it binds UDP port
16665), so each test starts a single process holding all the devices it needs.

NOTE: tests that use ``imitation`` must never run at the same time as each other
or as another copy of the suite (no pytest-xdist, no overlapping runs): it is
like running two programs on the same robot. Running them one at a time (each
test in its own pytest process) is the most reliable way to run them.
"""

from __future__ import annotations

import gc
import shutil
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

HEBI_CLI = shutil.which("hebi")


def unique_family(tag: str = "") -> str:
    return f"pytest-{tag}{'-' if tag else ''}{uuid.uuid4().hex[:8]}"


@pytest.fixture(scope="session")
def lookup():
    import hebi

    lookup = hebi.Lookup()
    time.sleep(1.0)
    return lookup


@pytest.fixture
def imitation(lookup):
    """Start simulated modules: ``imitation([(family, name), ...])`` returns ``{family: group}``.

    Waits until every family's group is visible to ``lookup``. The process is
    stopped at the end of the test.
    """
    if HEBI_CLI is None:
        pytest.skip("`hebi` CLI (HEBI Scope tools) not on PATH")

    procs: list[subprocess.Popen] = []

    def start(devices: list[tuple[str, str]], timeout_s: float = 15.0):
        families = ",".join(f for f, _ in devices)
        names = ",".join(n for _, n in devices)
        proc = subprocess.Popen(
            [HEBI_CLI, "imitation", "-f", families, "-n", names],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        procs.append(proc)

        by_family: dict[str, list[str]] = {}
        for family, name in devices:
            by_family.setdefault(family, []).append(name)

        groups = {}
        deadline = time.time() + timeout_s
        for family, fam_names in by_family.items():
            while (group := lookup.get_group_from_names([family], fam_names, timeout_ms=500)) is None:
                if proc.poll() is not None:
                    pytest.fail(f"`hebi imitation` exited early (code {proc.returncode})")
                if time.time() > deadline:
                    pytest.fail(f"imitated devices {family}/{fam_names} never appeared")
            groups[family] = group
        return groups

    yield start

    # Free the test's Groups while their modules still exist. Otherwise a later
    # test's garbage collection releases them, which blocks for seconds once the
    # imitation is gone (and can stall a control loop or input thread mid-test).
    gc.collect()
    for proc in procs:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
    # Let the UDP port free up before the next test starts another process.
    time.sleep(0.5)


class FakeMobileIO:
    """Stands in for a phone: settable buttons/axes, records every call made to it."""

    def __init__(self):
        self.buttons = {i: 0 for i in range(1, 9)}
        self.prev_buttons = dict(self.buttons)
        self.axes = {i: 0.0 for i in range(1, 9)}
        self.position = [0.0, 0.0, 0.0]
        self.orientation = [1.0, 0.0, 0.0, 0.0]
        self.calls: list[tuple] = []
        self.call_threads: list[str] = []  # thread name of each call in self.calls

    def press(self, **buttons):
        """Set button states, e.g. ``press(b1=1, b2=1)``; diffs are relative to the previous sample."""
        self.prev_buttons = dict(self.buttons)
        for key, value in buttons.items():
            self.buttons[int(key[1:])] = value

    def update(self, timeout_ms=0):
        return True

    def get_button_state(self, i):
        return self.buttons[i]

    def get_button_diff(self, i):
        return self.buttons[i] - self.prev_buttons[i]

    def get_axis_state(self, i):
        return self.axes[i]

    def __getattr__(self, name):
        # set_axis_label, set_snap, send_layout, add_text, ...: record and succeed
        def call(*args, **kwargs):
            self.calls.append((name, args))
            self.call_threads.append(threading.current_thread().name)
            return True

        return call


@pytest.fixture
def fake_mobile_io():
    return FakeMobileIO()


class FakeHaptic:
    """Stands in for ``hebi.experimental.HapticArm``: feedback freshness, pose, handle state, force commands.

    The handle starts floating, with every button up and every axis at 0 V.
    """

    def __init__(self):
        from hebi.experimental import ButtonState, HapticHandleState

        self.fbk = [SimpleNamespace(receive_time=0)]  # μs, as one module's Feedback: the reader checks it for new feedback
        self.position = np.zeros(3, dtype=np.float32)
        self.orientation = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
        up = ButtonState.UP
        self.handle = HapticHandleState(True, up, up, up, up, a1=0.0, a2=0.0, a3=0.0, a4=0.0, a5=0.0)
        self.forces = []
        self.cleared = 0

    def sample(self, h=None, xyz=None):
        """A new feedback packet, optionally with a new handle state ``h`` and position ``xyz``."""
        self.fbk[0].receive_time += 1000
        if h is not None:
            self.handle = h
        if xyz is not None:
            self.position = np.asarray(xyz, dtype=np.float32)

    def get_handle_state(self):
        return self.handle

    def set_force_feedback(self, force, frame=None):
        self.forces.append(np.array(force))

    def clear_force_feedback(self):
        self.cleared += 1


@pytest.fixture
def haptic():
    return FakeHaptic()


# Fixtures shared by the Tready test files


@pytest.fixture
def demo(monkeypatch, tmp_path):
    from tready_support import ArmDemo

    return ArmDemo(monkeypatch, tmp_path)
