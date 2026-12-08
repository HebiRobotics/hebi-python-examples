"""Tready MAPS follower demo (kits/tready/tready_leader_follower_control.py)."""

import json
from pathlib import Path
from types import SimpleNamespace

import hebi
import numpy as np
from conftest import unique_family
from tready_support import CONFIG_DIR


def test_maps_follower_parser_follows_only_with_fresh_maps_feedback(fake_mobile_io):
    from kits.tready import tready_leader_follower_control as demo

    handlers = []
    group = SimpleNamespace(feedback_frequency=0.0, add_feedback_handler=handlers.append)
    maps_cfg = hebi.config.load_config(str(CONFIG_DIR / "maps-input-arm.cfg.yaml"))
    maps = demo.MapsArm(group, maps_cfg.hrdf)
    parse = demo.maps_parser(maps)
    m = fake_mobile_io
    m.press(**{f"b{demo.FOLLOW_BTN}": 1, f"b{demo.GRIP_BTN}": 1})

    inputs = parse(m)
    assert not inputs.active, "no MAPS feedback yet: don't follow"
    assert inputs.gripper_closed and not inputs.home, "the arm's buttons still work"

    position = np.array([0.1, 0.5, -0.2, 0.3, 0.0, 0.4, 0.0])
    handlers[0](SimpleNamespace(position=position))
    inputs = parse(m)
    frame = maps.model.get_end_effector(position)
    assert inputs.active
    np.testing.assert_allclose(inputs.xyz, frame[:3, 3])
    np.testing.assert_allclose(inputs.rot, frame[:3, :3])

    maps._received -= demo.MapsArm.STALE_S + 0.1
    assert not parse(m).active, "stale MAPS feedback: stop following"


def test_maps_follower_layout_has_its_buttons():
    from kits.tready import tready_leader_follower_control as demo

    ids = {widget["id"] for widget in json.loads(demo.ARM_LAYOUT.read_text())}
    assert {f"b{b}" for b in (demo.HOME_BTN, demo.FOLLOW_BTN, demo.GRIP_BTN, demo.QUIT_BTN)} <= ids


def test_maps_follower_arm_has_compensation_and_the_double_shoulder(imitation, lookup, monkeypatch):
    """The follower arm's config gives it gravity and dynamics compensation and the mirrored second shoulder.

    hebi.arm.create (which the old demo used) adds the compensation plugins itself; create_from_config adds only the
    config's plugins. hebi-py doesn't send the mirror module gains, so the demo sends the config's mirror_gains.
    """
    from kits.tready import tready_leader_follower_control as demo

    cfg = hebi.config.load_config(str(CONFIG_DIR / "tready-maps-follower-arm.cfg.yaml"))
    (mirror,) = [p for p in cfg.plugins if p["type"] == "DoubledJoint"]
    family = unique_family("maps-follower")
    imitation([(family, name) for name in [*cfg.names, *mirror["group_name"]]])
    cfg.families = [family]
    mirror["group_family"] = [family]
    sent = []
    monkeypatch.setattr(demo, "load_gains", lambda group, gains_file: sent.append((group.size, Path(gains_file))))

    arm = demo.find_follower_arm(cfg, lookup)

    for plugin_type in (hebi.arm.GravCompEffortPlugin, hebi.arm.DynamicCompEffortPlugin, hebi.arm.DoubledJoint):
        assert arm.get_plugin_by_type(plugin_type) is not None, plugin_type.__name__
    assert mirror.get("mirror") is True, "the two shoulder modules face each other"
    assert len(sent) == 1
    size, gains_file = sent[0]
    assert size == 1 and gains_file.name == "mirror_shoulder.xml" and gains_file.is_file()


def test_maps_follower_arm_mobile_io_is_in_the_arms_family_unless_the_config_overrides_it():
    """The arm's Mobile IO is in the follower arm's family, so the shipped config doesn't name it."""
    from kits.tready import tready_leader_follower_control as demo

    cfg = hebi.config.load_config(str(CONFIG_DIR / "tready-maps-follower-arm.cfg.yaml"))
    assert "mobile_io_family" not in cfg.user_data
    assert demo.arm_mobile_io_family(cfg) == "Arm"

    cfg.user_data["mobile_io_family"] = "Bench"
    assert demo.arm_mobile_io_family(cfg) == "Bench"
