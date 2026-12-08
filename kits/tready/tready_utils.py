import os
import typing

from kits.common.gains import load_gains

if typing.TYPE_CHECKING:
    from hebi import Lookup


def setup_base(lookup: "Lookup", base_family: str):
    from .treaded_base import TreadedBase

    flipper_names = [f"T{n + 1}_J1_flipper" for n in range(4)]
    wheel_names = [f"T{n + 1}_J2_track" for n in range(4)]

    # Create base group
    group = lookup.get_group_from_names([base_family], wheel_names + flipper_names)
    if group is None:
        raise RuntimeError(f"Could not find modules: {wheel_names + flipper_names} in family '{base_family}'")

    root_dir, _ = os.path.split(__file__)
    load_gains(group, os.path.join(root_dir, "gains/r-tready-gains.xml"))

    return TreadedBase(group, 0.25, 0.33)
