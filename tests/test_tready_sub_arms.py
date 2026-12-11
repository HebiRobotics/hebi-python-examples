"""The Tready sub demo's arm configs (kits/tready/config/tready_sub_*_arm.cfg.yaml)."""

import hebi
import pytest
from conftest import unique_family
from tready_support import CONFIG_DIR


@pytest.mark.parametrize("config", ["tready_sub_leader_arm.cfg.yaml", "tready_sub_follower_arm.cfg.yaml"])
def test_tready_sub_arms_mirror_their_second_shoulder(config, imitation):
    """Each arm config's second shoulder module is a DoubledJoint plugin that mirrors joint index 1.

    Builds the plugin alone: the configs' hrdf and gains files aren't in the repo (docs/missing-gains-files.md).
    """
    cfg = hebi.config.load_config(str(CONFIG_DIR / config))
    (double,) = [p for p in cfg.plugins if p["type"] == "DoubledJoint"]
    assert double["mirror"] is True and double["index"] == 1
    family = unique_family("tready-sub-arm")
    imitation([(family, name) for name in double["group_name"]])

    plugin = hebi.arm.ArmPlugin.from_config({**double, "group_family": [family]})
    assert type(plugin) is hebi.arm.DoubledJoint
