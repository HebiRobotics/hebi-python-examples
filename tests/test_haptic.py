"""Haptic arm teleop (kits/haptic) and the pose teleop it shares with the AR demo (kits/arms/pose_teleop.py)."""

import time
from types import SimpleNamespace

import numpy as np
import pytest
from hebi.experimental import ButtonState, HapticHandleState
from scipy.spatial.transform import Rotation as R
from test_arms import ARMS_CONFIG, check_overtorque_holds_until_cleared, imitated_arm, no_mstop, started, wait_for  # noqa: F401 - fixtures

from kits.arms.pose_teleop import EngageReference, PoseInputs, base_frame_mapping, device_frame_mapping
from kits.haptic.haptic_input import Binding, HandleAxis, HapticBindings, HapticInputReader
from kits.haptic.sdf import Box, Sphere

UP, PRESS, DOWN, RELEASE = ButtonState.UP, ButtonState.PRESS, ButtonState.DOWN, ButtonState.RELEASE


def handle(floating=True, **controls):
    """Handle state with the given buttons (default up) and axes in volts (default 0)."""
    b = {f"b{i}": controls.get(f"b{i}", UP) for i in range(1, 5)}
    a = {f"a{i}": controls.get(f"a{i}", 0.0) for i in range(1, 6)}
    return HapticHandleState(floating, **b, **a)


# ---------------------------------------------------------------- bindings and reader


def test_binding_events():
    def run(event, states):
        binding = Binding.from_config(f"b2:{event}")
        return [binding.update(handle(b2=s)) for s in states]

    states = [UP, PRESS, DOWN, RELEASE, UP, PRESS, RELEASE]
    assert run("press", states) == [False, True, False, False, False, True, False]
    assert run("release", states) == [False, False, False, True, False, False, True]
    assert run("hold", states) == [False, True, True, False, False, True, False]
    assert run("toggle", states) == [False, True, True, True, True, False, False]


@pytest.mark.parametrize("bad", ["b5:press", "b1:click", "b1", "teleop"])
def test_bad_bindings_are_rejected(bad):
    with pytest.raises(ValueError):
        Binding.from_config(bad)


def test_unknown_action_is_rejected():
    with pytest.raises(ValueError):
        HapticBindings.from_config({"stow": "b1:press"})


def test_handle_axes_read_volts_from_the_centre_reversed_clamped_and_nan_as_zero():
    h = handle(a1=5.0, a2=0.0, a3=float("nan"), a4=7.0, a5=2.5)
    assert HandleAxis.from_config("a1").read(h) == 1.0
    assert HandleAxis.from_config("-a1").read(h) == -1.0
    assert HandleAxis.from_config("a2").read(h) == -1.0
    assert HandleAxis.from_config("-a3").read(h) == 0.0, "a handle without that axis reports NaN"
    assert HandleAxis.from_config("a4").read(h) == 1.0, "clamped to [-1, 1]"
    assert HandleAxis.from_config("a5").read(h) == 0.0, "at rest"
    for bad in ("a6", "b1", "--a1", "a"):
        with pytest.raises(ValueError):
            HandleAxis.from_config(bad)


def test_handle_axes_ignore_a_stick_resting_off_centre_and_start_from_zero_past_the_deadzone():
    axis = HandleAxis.from_config("a1")
    assert axis.read(handle(a1=2.7)) == 0.0 and axis.read(handle(a1=2.3)) == 0.0, "within 10% of the centre"
    assert axis.read(handle(a1=2.5 + 0.55 * 2.5)) == pytest.approx(0.5), "halfway between the deadzone and the end"
    assert axis.read(handle(a1=2.5 - 0.55 * 2.5)) == pytest.approx(-0.5)
    assert HandleAxis.from_config("a1", center=1.65, span=1.65, deadzone=0.0).read(handle(a1=3.3)) == 1.0, "a 3.3 V pin"
    for bad in ({"span": 0.0}, {"span": -1.0}, {"deadzone": 1.0}, {"deadzone": -0.1}):
        with pytest.raises(ValueError):
            HandleAxis.from_config("a1", **bad)


def test_reader_skips_stale_feedback(haptic):
    reader = HapticInputReader(haptic, HapticBindings())
    assert reader.read() is None, "no feedback yet"
    haptic.sample()
    assert reader.read() is not None
    assert reader.read() is None, "same packet again"


def test_reader_tracks_only_while_held_and_floating(haptic):
    reader = HapticInputReader(haptic, HapticBindings.from_config({"teleop": "b1:hold"}))

    def read(**kw):
        haptic.sample(handle(**kw))
        inputs = reader.read()
        return inputs.active

    assert not read()
    assert not read(b1=PRESS, floating=False), "docked handle doesn't track"
    assert read(b1=DOWN), "held and floating: track"
    assert read(b1=DOWN)
    assert not read(b1=DOWN, floating=False), "handle docked: stop"
    assert read(b1=DOWN)
    assert not read(b1=RELEASE), "let go: stop"
    assert not read()


def test_reader_playback_only_while_docked_so_it_can_share_the_teleop_button(haptic):
    reader = HapticInputReader(haptic, HapticBindings.from_config({"teleop": "b1:hold", "playback": "b1:hold"}))

    def read(**kw):
        haptic.sample(handle(**kw))
        inputs = reader.read()
        return inputs.playback, inputs.active

    assert read(b1=PRESS, floating=False) == (True, False), "docked: playback, no tracking"
    assert read(b1=DOWN, floating=False) == (True, False)
    assert read(b1=DOWN) == (False, True), "picked up: playback stops, tracking starts"
    assert read(b1=RELEASE) == (False, False)
    assert read(floating=False) == (False, False)


def test_reader_gripper_and_actions(haptic):
    reader = HapticInputReader(haptic, HapticBindings.from_config({"gripper": "b2:toggle", "home": "b3:press", "clear_fault": "b4:press"}))
    haptic.sample(handle(b2=PRESS, b3=PRESS))
    inputs = reader.read()
    assert inputs.gripper_closed is True and not inputs.gripper_toggle and inputs.home and not inputs.clear_fault
    haptic.sample(handle(b4=PRESS))
    inputs = reader.read()
    assert inputs.gripper_closed is True and not inputs.home and inputs.clear_fault

    press_reader = HapticInputReader(haptic, HapticBindings.from_config({"gripper": "b2:press"}))
    haptic.sample(handle(b2=PRESS))
    inputs = press_reader.read()
    assert inputs.gripper_toggle and inputs.gripper_closed is None, "a press binding toggles"

    haptic.sample(handle(b1=PRESS, b2=PRESS, b3=PRESS, b4=PRESS))
    unbound = HapticInputReader(haptic, HapticBindings()).read()
    assert not unbound.active and unbound.gripper_closed is None and not unbound.home and not unbound.clear_fault


def test_reader_quit_binding(haptic):
    reader = HapticInputReader(haptic, HapticBindings.from_config({"quit": "b4:hold"}))
    haptic.sample(handle(b3=DOWN))
    reader.read()
    assert not reader.quit_requested
    haptic.sample(handle(b4=PRESS))
    reader.read()
    assert reader.quit_requested
    haptic.sample(handle())
    reader.read()
    assert reader.quit_requested, "stays set once asked"


# ---------------------------------------------------------------- mappings


@pytest.fixture
def ref():
    return EngageReference(
        device_xyz=np.array([0.1, -0.2, 0.3]),
        device_rot=R.from_euler("xyz", [0.4, 0.1, -0.7]).as_matrix(),
        arm_xyz=np.array([0.5, 0.0, 0.2]),
        arm_rot=R.from_euler("xyz", [np.pi, 0.0, 0.3]).as_matrix(),
        arm_joints=np.zeros(6),
    )


def sample_inputs():
    return PoseInputs(xyz=np.array([0.15, -0.1, 0.25]), rot=R.from_euler("xyz", [0.5, 0.2, -0.4]).as_matrix())


def test_device_frame_mapping_is_the_ar_formula(ref):
    inputs = sample_inputs()
    inputs.xyz_scaling = np.array([1.0, 0.5, 2.0])
    xyz, rot = device_frame_mapping(ref, inputs)
    # ar_control_sm before the pose teleop refactor
    rot_mat = ref.device_rot
    assert np.allclose(xyz, ref.arm_xyz + inputs.xyz_scaling * (rot_mat.T @ (inputs.xyz - ref.device_xyz)))
    assert np.allclose(rot, rot_mat.T @ inputs.rot @ ref.arm_rot)


def test_base_frame_mapping_is_the_haptic_formula(ref):
    inputs = sample_inputs()
    xyz, rot = base_frame_mapping(ref, inputs)
    # update_target_pose_global_frame_relative_rotation in the original haptic demo
    orientation = R.from_matrix(inputs.rot)
    home_inv = R.from_matrix(ref.device_rot).inv()
    assert np.allclose(xyz, ref.arm_xyz + (inputs.xyz - ref.device_xyz))
    assert np.allclose(rot, (orientation * home_inv).as_matrix() @ ref.arm_rot)


def test_the_two_mappings_differ_unless_the_reference_is_identity(ref):
    inputs = sample_inputs()
    assert not np.allclose(device_frame_mapping(ref, inputs)[1], base_frame_mapping(ref, inputs)[1])
    identity_ref = EngageReference(ref.device_xyz, np.eye(3), ref.arm_xyz, ref.arm_rot, ref.arm_joints)
    for a, b in zip(device_frame_mapping(identity_ref, inputs), base_frame_mapping(identity_ref, inputs)):
        assert np.allclose(a, b)


# ---------------------------------------------------------------- haptic controller pieces (no hardware)


def clutch_controller(limits, home=(0.0, 1.0, 2.0, 0.0, 0.0, 0.0), position=None):
    """Just enough of a PoseTeleopController for limit_to_workspace and the IK seeds."""
    from kits.arms.pose_teleop import PoseTeleopController, WorkspaceClutch

    ctrl = SimpleNamespace(
        workspace=WorkspaceClutch(limits),
        arm_home=np.asarray(home, dtype=np.float64),
        arm=SimpleNamespace(pending_command=SimpleNamespace(led=SimpleNamespace(color="transparent"))),
        current_position=lambda: np.array(position if position is not None else np.zeros(6), dtype=np.float64),
    )
    ctrl.limit_to_workspace = PoseTeleopController.limit_to_workspace.__get__(ctrl)
    return ctrl


def test_workspace_clutch_holds_at_the_limit_until_the_handle_comes_back():
    limits = Box([0.1, 0.1, 0.1])
    ctrl = clutch_controller(limits)
    raw = [0.0, 0.05, 0.09, 0.12, 0.2, 0.3, 0.2, 0.12, 0.05, 0.0]
    commanded = [ctrl.limit_to_workspace(np.array([x, 0.0, 0.0]))[0] for x in raw]

    assert all(limits(np.array([x, 0, 0]))[0] <= 0.0 for x in commanded), commanded
    assert np.allclose(commanded[3:8], commanded[2]), "held at the limit while the target is outside, both ways"
    # Back inside: the arm follows the handle's motion again
    assert np.isclose(commanded[9] - commanded[8], raw[9] - raw[8])


def test_workspace_clutch_lights_the_arm_near_the_limit():
    ctrl = clutch_controller(Box([0.1, 0.1, 0.1]))
    ctrl.limit_to_workspace(np.array([0.09, 0.0, 0.0]))
    assert ctrl.arm.pending_command.led.color == "magenta"
    ctrl.limit_to_workspace(np.array([0.0, 0.0, 0.0]))
    assert ctrl.arm.pending_command.led.color == "transparent"


def test_no_workspace_leaves_the_target_alone():
    from kits.arms.pose_teleop import PoseTeleopController

    ctrl = SimpleNamespace(workspace=None)
    xyz = np.array([5.0, 0.0, 0.0])
    assert PoseTeleopController.limit_to_workspace(ctrl, xyz) is xyz


def test_ik_seeds():
    from kits.arms.pose_teleop import engage_seed, home_elbow_seed

    ctrl = clutch_controller(Box([1, 1, 1]), position=[0.1, 0.2, -1.5, 0.4, 0.5, 0.6])
    assert np.allclose(home_elbow_seed(ctrl, None), [0.1, 0.2, 2.0, 0.4, 0.5, 0.6])
    ref = SimpleNamespace(arm_joints=np.arange(6.0))
    assert engage_seed(ctrl, ref) is ref.arm_joints


def force_feedback(arm_xyz, limits=None, obstacles=(), raw_target=None):
    """``(feedback, controller)`` with an arm whose joint positions are the end-effector xyz (FK is the identity)."""
    from kits.arms.pose_teleop import WorkspaceClutch
    from kits.haptic.force_feedback import HapticForceFeedback, PositionErrorForce

    fbk = SimpleNamespace(position=np.array(arm_xyz, dtype=float), position_command=np.array(arm_xyz, dtype=float), velocity=np.zeros(3))
    ctrl = SimpleNamespace(
        arm=SimpleNamespace(
            last_feedback=fbk,
            FK=lambda p: np.array(p, dtype=float),
            robot_model=SimpleNamespace(get_jacobian_end_effector=lambda p: np.eye(6, 3)),
        ),
        workspace=None if limits is None else WorkspaceClutch(limits),
    )
    if raw_target is not None:
        ctrl.workspace.raw_target = np.array(raw_target, dtype=float)
    return HapticForceFeedback(None, PositionErrorForce(stiffness=100.0), obstacles), ctrl


def test_obstacles_push_the_handle_out():
    # The original demo crashed on any obstacle (it unpacked them as (sdf, stiffness)) and its force pointed inward
    ffbk, ctrl = force_feedback([0.05, 0.0, 0.0], obstacles=[Sphere(0.1, stiffness=200.0)])
    force = ffbk.compute_force(ctrl)
    assert force[0] > 0 and np.isclose(force[0], 200.0 * 0.05)
    ffbk, ctrl = force_feedback([0.2, 0.0, 0.0], obstacles=[Sphere(0.1, stiffness=200.0)])
    assert np.allclose(ffbk.compute_force(ctrl), 0.0)


def test_workspace_limits_push_the_handle_back_inside():
    limits = Box([0.1, 0.1, 0.1], stiffness=300.0)
    ffbk, ctrl = force_feedback([0.1, 0, 0], limits=limits, raw_target=[0.12, 0, 0])
    assert ffbk.compute_force(ctrl)[0] < 0
    ffbk, ctrl = force_feedback([0, 0, 0], limits=limits, raw_target=[0.0, 0, 0])
    assert np.allclose(ffbk.compute_force(ctrl), 0.0)


def test_combined_workspace_shapes_keep_their_stiffness(tmp_path):
    from kits.haptic.sdf import load_workspace

    path = tmp_path / "ws.yaml"
    path.write_text(
        "limits:\n  type: intersection\n  stiffness: 250\n  damping: 3\n  children:\n"
        "    - {type: box, center: [0, 0, 0], size: [1, 1, 1]}\n    - {type: sphere, center: [0, 0, 0], radius: 1}\n"
    )
    limits, obstacles = load_workspace(str(path))
    assert (limits.stiffness, limits.damping) == (250.0, 3.0) and obstacles == []


def test_example_workspace_loads():
    from kits.haptic.haptic_teleop import CONFIG_DIR
    from kits.haptic.sdf import load_workspace

    limits, obstacles = load_workspace(str(CONFIG_DIR / "workspace_example.yaml"))
    assert limits.stiffness > 0 and len(obstacles) == 1


def test_placeholder_haptic_config_bindings_parse():
    import yaml

    from kits.haptic.haptic_teleop import CONFIG_DIR

    cfg = yaml.safe_load((CONFIG_DIR / "haptic.cfg.yaml").read_text())
    bindings = HapticBindings.from_config(cfg["buttons"])
    assert bindings.teleop.event == "hold" and {"family", "name", "teleop_frequency", "ffbk_stiffness_N_per_m"} <= set(cfg)


def test_teleop_state_swaps_gains_and_resets_the_workspace():
    from kits.arms.pose_teleop import PoseTeleopController, PoseTeleopState, WorkspaceClutch

    sent = []
    ctrl = SimpleNamespace(
        teleop_gains=("impedance", "default"),
        impedance=SimpleNamespace(enabled=False),
        arm=SimpleNamespace(group=SimpleNamespace(send_command=sent.append)),
        workspace=WorkspaceClutch(Box([0.1, 0.1, 0.1])),
    )
    ctrl.set_teleop_gains = PoseTeleopController.set_teleop_gains.__get__(ctrl)
    ctrl.workspace.raw_target = np.ones(3)
    ctrl.workspace.at_limits = True

    state = PoseTeleopState(ctrl)
    state.on_enter(None)
    assert sent == ["impedance"] and ctrl.impedance.enabled
    assert ctrl.workspace.raw_target is None and not ctrl.workspace.at_limits

    state.on_exit(None)
    assert sent == ["impedance", "default"] and not ctrl.impedance.enabled


def test_force_feedback_clears_on_leaving_teleop(haptic):
    from kits.arms.pose_teleop import PoseIdleState, PoseTeleopState
    from kits.common.state_machine import DisconnectedState
    from kits.haptic.force_feedback import HapticForceFeedback, PositionErrorForce

    ffbk = HapticForceFeedback(haptic, PositionErrorForce())
    ffbk._on_transition(None, object.__new__(PoseTeleopState))
    assert haptic.cleared == 0
    ffbk._on_transition(None, object.__new__(PoseIdleState))
    ffbk._on_transition(None, object.__new__(DisconnectedState))
    assert haptic.cleared == 2


def test_haptic_pose_device(haptic):
    from kits.arms.pose_teleop import PoseIdleState
    from kits.common.input_device import InputDevice
    from kits.haptic.force_feedback import HapticForceFeedback, PositionErrorForce
    from kits.haptic.haptic_teleop import HapticPoseDevice

    haptic.running = False
    haptic.start = lambda: setattr(haptic, "running", True)
    haptic.stop = lambda: setattr(haptic, "running", False)
    device = HapticPoseDevice(
        haptic,
        HapticBindings.from_config({"teleop": "b1:hold", "quit": "b4:press"}),
        HapticForceFeedback(haptic, PositionErrorForce()),
        period=0.0,
    )
    assert isinstance(device, InputDevice)

    handlers = []
    device.attach(SimpleNamespace(add_transition_handler=handlers.append, add_update_handler=handlers.append))
    assert len(handlers) == 3, "attach connects the force feedback, and resets a teleop toggle"

    device.start()
    assert haptic.running
    assert device.poll() is None, "no feedback yet"
    haptic.sample(handle(b1=DOWN))
    inputs = device.poll()
    assert inputs.active and not device.quit_requested
    haptic.sample(handle(b4=PRESS))
    device.poll()
    assert device.quit_requested, "the quit binding ends run"

    handlers[0](None, object.__new__(PoseIdleState))
    cleared = haptic.cleared
    device.close()
    assert haptic.cleared == cleared + 1 and not haptic.running, "close zeroes the force, then stops the haptic"


def test_a_teleop_toggle_turns_off_when_the_arm_leaves_teleop(haptic):
    """After homing, a fault or a dropout, one press starts tracking again (not two: one to clear a stale toggle)."""
    from kits.arms.pose_teleop import PoseIdleState, PoseTeleopState
    from kits.haptic.force_feedback import HapticForceFeedback, PositionErrorForce
    from kits.haptic.haptic_teleop import HapticPoseDevice

    device = HapticPoseDevice(
        haptic, HapticBindings.from_config({"teleop": "b1:toggle"}), HapticForceFeedback(haptic, PositionErrorForce()), period=0.0
    )
    transition_handlers = []
    device.attach(SimpleNamespace(add_transition_handler=transition_handlers.append, add_update_handler=lambda handler: None))

    def enter(state_type):
        for handler in transition_handlers:
            handler(None, object.__new__(state_type))

    def tracking(**buttons):
        haptic.sample(handle(**buttons))
        return device.poll().active

    assert tracking(b1=PRESS) and tracking(b1=DOWN) and tracking()
    enter(PoseTeleopState)
    assert tracking(), "entering teleop leaves the toggle on"
    enter(PoseIdleState)
    assert not tracking(), "leaving teleop turns it off"
    assert tracking(b1=PRESS), "so one press starts tracking again"


# ---------------------------------------------------------------- imitated arm


def feed_haptic(haptic, reader, ctrl, **handle_kwargs):
    def feed():
        haptic.sample(handle(**handle_kwargs))
        return reader.read()

    return feed


def test_haptic_engage_tracks_through_the_given_mapping_and_disconnect_clears_force(imitation, lookup, started, haptic):  # noqa: F811
    from kits.arms.pose_teleop import PoseIdleState, PoseTeleopState
    from kits.common.state_machine import DisconnectedState
    from kits.haptic.haptic_teleop import create_arm_controller, create_force_feedback

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml", tag="haptic")
    calls = []

    def mapping(ref, inputs):
        calls.append(ref)
        return base_frame_mapping(ref, inputs)

    ctrl = create_arm_controller(arm, cfg, mapping=mapping)
    create_force_feedback(haptic).attach(ctrl)
    started(ctrl)
    reader = HapticInputReader(haptic, HapticBindings.from_config({"teleop": "b1:hold"}))

    assert wait_for(ctrl, PoseIdleState, feed=feed_haptic(haptic, reader, ctrl))
    ctrl.receive_inputs(feed_haptic(haptic, reader, ctrl)())  # Idle starts tracking once it has seen active off
    moves = []
    move_to = ctrl.move_to
    ctrl.move_to = lambda target, duration: (moves.append(np.array(target)), move_to(target, duration))
    assert wait_for(ctrl, PoseTeleopState, feed=feed_haptic(haptic, reader, ctrl, b1=DOWN))

    deadline = time.time() + 2.0
    while time.time() < deadline and not (moves and haptic.forces):
        haptic.sample(handle(b1=DOWN), xyz=[0.01, 0.0, 0.0])
        ctrl.receive_inputs(reader.read())
        time.sleep(0.02)
    assert calls and isinstance(calls[0], EngageReference), "the controller used the mapping it was given"
    assert moves, "tracking moved the arm"
    assert haptic.forces, "force feedback was rendered while tracking"

    cleared = haptic.cleared
    assert wait_for(ctrl, DisconnectedState, timeout_s=3.0)
    assert haptic.cleared > cleared, "disconnect zeroes the handle force"


def test_overtorque_holds_until_the_clear_fault_button(imitation, lookup, started, haptic):  # noqa: F811
    from kits.haptic.haptic_teleop import create_arm_controller, create_force_feedback

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml", tag="haptic")
    ctrl = create_arm_controller(arm, cfg, mapping=base_frame_mapping)
    create_force_feedback(haptic).attach(ctrl)
    reader = HapticInputReader(haptic, HapticBindings.from_config({"teleop": "b1:hold", "clear_fault": "b4:press"}))

    def press_clear():
        haptic.sample(handle(b4=PRESS))
        inputs = reader.read()
        haptic.sample(handle())  # next packet: released
        return inputs

    def no_force():
        assert haptic.cleared, "no force on the handle while faulted"

    check_overtorque_holds_until_cleared(
        started,
        ctrl,
        idle=feed_haptic(haptic, reader, ctrl),
        busy=feed_haptic(haptic, reader, ctrl, b1=DOWN),  # holding the teleop button
        clear=press_clear,
        while_faulted=no_force,
    )


def test_open_haptic_device_reads_its_settings_from_the_haptic_config(monkeypatch, tmp_path, haptic):
    from kits.haptic import haptic_teleop

    path = tmp_path / "haptic.cfg.yaml"
    path.write_text("family: F\nname: h\nteleop_frequency: 200\nffbk_stiffness_N_per_m: 50\nbuttons:\n  teleop: b1:hold\n")
    monkeypatch.setattr(haptic_teleop.HapticArm, "from_config", staticmethod(lambda p, lookup: haptic))
    device = haptic_teleop.open_haptic_device(path, lookup=None)
    assert device.period == 1 / 200 and device.force_feedback.force_source.stiffness == 50
    assert device.reader.bindings.teleop.event == "hold"

    path.write_text("family: F\nname: h\n")
    device = haptic_teleop.open_haptic_device(path, lookup=None)
    assert device.period == 1 / 100 and device.force_feedback.force_source.stiffness == 100
