"""Treadward base with a core sampler payload, driven from one Mobile IO.

    python -m kits.tready.treadward_sampler_control [--no-log]

The configs are fixed, config/treadward.cfg.yaml and
config/treadward-core-sampler.cfg.yaml: the sampler only fits on a Treadward.

Drive layout: "Deploy" stops the base and deploys the mast. Deployed layout:
the chain slider drives the sampler, "Wiggle" toggles the wiggler, and the
base may drive only while the chain is retracted. "Stow" retracts the chain,
stows the mast, then returns to driving.

Base and payload gate each other. ``couple()`` fills in each side's safety
inputs from the other controller's current state on every Mobile IO sample.
"""

from __future__ import annotations

import argparse
import typing

import hebi

from kits.common.gains import load_gains
from kits.common.input_device import run
from kits.common.mobile_io import LayoutConfig, wait_for_mobile_io
from kits.common.state_machine import wait_for_group

from .demo_runner import CONFIG_DIR, LAYOUT_DIR, create_base_controller, load_config, log_dir
from .treaded_base import (
    TreadyDeployedState,
    TreadyDeployingState,
    TreadyInitialState,
    TreadyStartupState,
    TreadyStowingState,
    TreadyTeleopState,
)
from .treaded_base_core import ChassisVelocity, TreadedBaseController, TreadyInputs
from .treadward_sampler import (
    CoreSampler,
    CoreSamplerController,
    CoreSamplerInputs,
    SamplerDeployedState,
    SamplerDeployingState,
    SamplerFaultState,
    SamplerStartupState,
    SamplerStowedState,
    SamplerStowingState,
)
from .tready_mobile_io import TreadyMobileIO, drive_inputs, startup_inputs, with_payloads

if typing.TYPE_CHECKING:
    from hebi._internal.mobile_io import MobileIO

# The sampler only fits on a Treadward, so its configs aren't on the command line
BASE_CONFIG = CONFIG_DIR / "treadward.cfg.yaml"
PAYLOAD_CONFIG = CONFIG_DIR / "treadward-core-sampler.cfg.yaml"


def couple(
    base_control: TreadedBaseController, payload_control: CoreSamplerController, base_in: TreadyInputs, payload_in: CoreSamplerInputs
):
    """Fill in the safety inputs each side needs from the other's current state."""
    base_state = base_control.state
    if isinstance(base_state, TreadyInitialState):
        base_allows_startup = False
    elif isinstance(base_state, TreadyStartupState):
        base_allows_startup = base_state.allow_payload_startup
    else:
        base_allows_startup = True

    payload_in.deploy_safe = isinstance(base_state, TreadyDeployedState)
    payload_in.stow_safe = isinstance(base_state, (TreadyDeployedState, TreadyStowingState))
    payload_in.allow_startup = base_allows_startup

    base_in.stow_safe = isinstance(payload_control.state, SamplerStowedState)
    base_in.allow_startup = payload_control.allow_base_startup
    base_in.drive_safe = payload_control.base_drive_safe
    return base_in, payload_in


# Button 2 overrides the payload's startup. A parser, not a fixed value: couple() fills in each sample's inputs.
parse_startup = with_payloads(startup_inputs, lambda m: CoreSamplerInputs(override_startup=bool(m.get_button_state(2))))


def parse_drive(m: MobileIO):
    """The base's drive controls, with deploy (b3) in place of rear up; deploy goes to the payload too."""
    base_in = drive_inputs(m, actions={3: "deploy", 4: "flatten_flippers"})
    return base_in, CoreSamplerInputs(deploy=base_in.deploy)


def parse_deploying(m: MobileIO):
    # Only quit is active while deploying/stowing.
    return TreadyInputs(), CoreSamplerInputs()


def parse_deployed(m: MobileIO):
    stow = bool(m.get_button_state(3))
    base_in = TreadyInputs(
        stow=stow,
        base_motion=ChassisVelocity(m.get_axis_state(2), m.get_axis_state(1)),
    )
    payload_in = CoreSamplerInputs(
        stow=stow,
        chain=m.get_axis_state(6),
        wiggle_mode=bool(m.get_button_state(2)),
        wiggle_toggle=m.get_button_diff(2) != 0,
    )
    return base_in, payload_in


class SamplerStatus:
    """The "Payload" status line on the Mobile IO. Handlers run on the payload's control thread."""

    def __init__(self, device: TreadyMobileIO):
        self.device = device

    def on_transition(self, controller: CoreSamplerController, new_state):
        match new_state:
            case SamplerDeployingState():
                self.device.set_status("Payload Deploying\nPlease wait...", line="Payload")
            case SamplerDeployedState():
                self.device.set_status("Robot Ready to Control", "green", line="Payload")
            case SamplerStowingState():
                self.device.set_status("Payload Stowing\nPlease wait...", "blue", line="Payload")
            case SamplerStartupState():
                self.device.set_status(self.startup_msg(controller), line="Payload")
            case SamplerFaultState():
                self.device.set_status("Emergency Stop Activated", "red", line="Payload")
            case _:
                self.device.set_status("", line="Payload")

    def on_update(self, controller: CoreSamplerController, state):
        if isinstance(state, SamplerStartupState):
            self.device.set_status(self.startup_msg(controller), line="Payload")

    @staticmethod
    def startup_msg(controller: CoreSamplerController) -> str:
        problems = []
        if not controller.sampler.mast_stowed:
            problems.append("- Mast not stowed")
        if not controller.sampler.chain_stowed:
            problems.append("- Chain not stowed")
        return "\n".join(problems)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Treadward base with a core sampler payload")
    parser.add_argument("--no-log", action="store_true", help="Don't write HEBI logs to kits/tready/logs")
    args = parser.parse_args()
    cfg = load_config(BASE_CONFIG)
    payload_cfg = load_config(PAYLOAD_CONFIG)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m = wait_for_mobile_io(lookup, cfg.families[0])
    base_control = create_base_controller(cfg, lookup)
    payload_group = wait_for_group(lookup, payload_cfg.families, payload_cfg.names)
    load_gains(payload_group, payload_cfg.gains["default"])
    payload_control = CoreSamplerController(CoreSampler(payload_group))

    def coupled(parser):
        def parse(m: MobileIO):
            return couple(base_control, payload_control, *parser(m))

        return parse

    device = TreadyMobileIO(
        m,
        {
            TreadyStartupState: LayoutConfig(LAYOUT_DIR / "TreadwardSamplerStartupController.json", coupled(parse_startup)),
            TreadyTeleopState: LayoutConfig(LAYOUT_DIR / "TreadwardSamplerDriveController.json", coupled(parse_drive)),
            TreadyDeployingState: LayoutConfig(LAYOUT_DIR / "TreadwardSamplerDeployingController.json", coupled(parse_deploying)),
            SamplerStowingState: LayoutConfig(LAYOUT_DIR / "TreadwardSamplerDeployingController.json", coupled(parse_deploying)),
            SamplerDeployedState: LayoutConfig(LAYOUT_DIR / "TreadwardSamplerDeployedController.json", coupled(parse_deployed)),
        },
        quit_button=8,
        other_idle_inputs=(CoreSamplerInputs(),),
    )
    status = SamplerStatus(device)
    payload_control.add_transition_handler(status.on_transition)
    payload_control.add_update_handler(status.on_update)

    run([base_control, payload_control], device, log_dir=log_dir(args))
