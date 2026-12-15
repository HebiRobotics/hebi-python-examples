"""Regression tests for Issue #32: use numpy.ndarray instead of numpy.matrix."""

import ast
import importlib.util
import runpy
import sys
import types

import numpy as np

from conftest import REPO_ROOT


def test_no_numpy_matrix_in_repo():
    """No Python file in the repository should call numpy.matrix or np.matrix."""
    offenders = []
    for path in sorted(REPO_ROOT.rglob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Attribute)
                and node.attr in ("matrix", "asmatrix")
                and isinstance(node.value, ast.Name)
                and node.value.id in ("numpy", "np")
            ):
                offenders.append(f"{path.relative_to(REPO_ROOT)}:{node.lineno}")
    assert not offenders, f"Deprecated numpy.matrix usage found: {offenders}"


def test_python_gui_generate_3d_mesh_with_ndarrays(monkeypatch):
    """Robot.generate_3d_mesh should work with ndarray transforms and produce ndarray vertices."""
    fake_hebi = types.ModuleType("hebi")
    fake_tkinter = types.ModuleType("tkinter")
    fake_pyquaternion = types.ModuleType("pyquaternion")

    class FakeQuaternion:
        def __init__(self, q):
            self.transformation_matrix = np.eye(4)

    fake_pyquaternion.Quaternion = FakeQuaternion

    monkeypatch.setitem(sys.modules, "hebi", fake_hebi)
    monkeypatch.setitem(sys.modules, "tkinter", fake_tkinter)
    monkeypatch.setitem(sys.modules, "pyquaternion", fake_pyquaternion)

    gui_path = REPO_ROOT / "advanced" / "demos" / "python_GUI.py"
    spec = importlib.util.spec_from_file_location("python_GUI", gui_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    robot = module.Robot.__new__(module.Robot)
    robot.components = [
        ["actuator", "X5-1"],
        ["bracket", "X5-LightBracket", "right"],
        ["link", "X5", 5.0, 0],
        ["actuator", "X5-1"],
        ["link", "X5", 5.0, 0],
    ]

    class FakeModel:
        def get_forward_kinematics(self, frame_type, angles):
            return [np.eye(4) for _ in range(4)]

    robot.model = FakeModel()
    robot.mesh = []

    # Test with valid quaternion orientation
    fbk = module.VirtualFeedback([0.0, 0.0], [1.0, 0.0, 0.0, 0.0])
    robot.generate_3d_mesh(fbk)
    assert len(robot.mesh) == 4
    for mesh in robot.mesh:
        assert all(type(v) is np.ndarray and v.shape == (3,) for v in mesh.vertices)
        assert all(type(n) is np.ndarray and n.shape == (3,) for n in mesh.face_vectors)

    # Test with NaN orientation (takes the transforms[0] identity path directly)
    fbk_nan = module.VirtualFeedback([0.0, 0.0], [np.nan, np.nan, np.nan, np.nan])
    robot.generate_3d_mesh(fbk_nan)
    assert len(robot.mesh) == 4
    for mesh in robot.mesh:
        assert all(type(v) is np.ndarray and v.shape == (3,) for v in mesh.vertices)
        assert all(type(n) is np.ndarray and n.shape == (3,) for n in mesh.face_vectors)


def test_random_waypoints_and_trajectories_uses_ndarray(monkeypatch):
    """random-waypoints-and-trajectories.py should use ndarrays for rigid body, waypoints, and efforts."""
    recorded_rigid_body_transforms = []
    recorded_waypoints = []
    recorded_efforts = []

    class FakeGroupCommand:
        def __init__(self, size):
            self.position = None
            self.velocity = None
            self.effort = None

    class FakeFeedback:
        def __init__(self):
            self.position = np.zeros(6)

    class FakeGroup:
        def get_next_feedback(self):
            return FakeFeedback()

        def send_command(self, cmd):
            recorded_efforts.append(cmd.effort)

        def start_log(self):
            return None

        def stop_log(self):
            return None

    class FakeLookup:
        def get_group_from_names(self, families, names):
            return FakeGroup()

    class FakeRobotModel:
        dof_count = 6
        masses = [0.5] * 6

        def add_actuator(self, *args):
            pass

        def add_bracket(self, *args):
            pass

        def add_link(self, *args):
            pass

        def add_rigid_body(self, com, inertia, mass, output_frame, is_end_effector):
            recorded_rigid_body_transforms.append(output_frame)

        def get_frame_count(self, frame_type):
            return 6

        def get_jacobians(self, frame_type, positions):
            return [np.eye(6) for _ in range(6)]

    class FakeTrajectory:
        duration = 0.02

        def get_state(self, t):
            return np.zeros(6), np.zeros(6), np.zeros(6)

    def fake_create_trajectory(t, waypoints, vel, acc):
        recorded_waypoints.append(waypoints)
        return FakeTrajectory()

    fake_hebi = types.ModuleType("hebi")
    fake_hebi.Lookup = FakeLookup
    fake_hebi.GroupCommand = FakeGroupCommand
    fake_hebi.robot_model = types.SimpleNamespace(RobotModel=FakeRobotModel)
    fake_hebi.trajectory = types.SimpleNamespace(create_trajectory=fake_create_trajectory)

    fake_time = types.ModuleType("time")
    fake_time.sleep = lambda _s: None

    monkeypatch.setitem(sys.modules, "hebi", fake_hebi)
    monkeypatch.setitem(sys.modules, "time", fake_time)

    script_path = REPO_ROOT / "advanced" / "demos" / "random-waypoints-and-trajectories.py"
    runpy.run_path(str(script_path), run_name="__main__")

    assert len(recorded_rigid_body_transforms) == 1
    assert type(recorded_rigid_body_transforms[0]) is np.ndarray
    assert recorded_rigid_body_transforms[0].shape == (4, 4)

    assert len(recorded_waypoints) > 0
    assert all(type(wp) is np.ndarray for wp in recorded_waypoints)

    assert len(recorded_efforts) > 0
    assert all(type(eff) is np.ndarray and eff.shape == (6,) for eff in recorded_efforts)
