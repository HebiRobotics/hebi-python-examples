import typing

from kits.arms.arm_controller import create_arm
from kits.common.state_machine import wait_for

if typing.TYPE_CHECKING:
    from hebi import Lookup
    from hebi.arm import Arm, Gripper
    from hebi.config import HebiConfig


def setup_base(lookup: "Lookup", base_family: str):
    from ..bases.omni_base import OmniBase

    wheel_names = ["W1", "W2", "W3"]

    # Create base group
    group = lookup.get_group_from_names([base_family], wheel_names)
    if group is None:
        raise RuntimeError(f"Could not find modules: {wheel_names} in family '{base_family}'")

    # root_dir, _ = os.path.split(__file__)
    # load_gains(group, os.path.join(root_dir, "gains/rosie-wheel-gains.xml"))

    return OmniBase(group)


def setup_arm(cfg: "HebiConfig", lookup: "Lookup", attempts: int = 4) -> "tuple[Arm | None, Gripper | None]":
    """Rosie's arm and the gripper its config declares (see ``create_arm``).

    Returns ``(None, None)`` if the arm's modules aren't found after
    ``attempts`` tries, a second apart: Rosie then drives the base alone.
    """
    arm_group = wait_for(
        lambda: lookup.get_group_from_names(cfg.families, cfg.names), f"the arm in family {cfg.families[0]}", attempts=attempts
    )
    if arm_group is None:
        return None, None
    return create_arm(cfg, lookup)
