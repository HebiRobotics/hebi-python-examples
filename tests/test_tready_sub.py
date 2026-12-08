"""Tready-Sub demo (kits/tready/tready_sub_control.py)."""

import json


def test_tready_sub_layouts_have_what_its_parsers_read():
    """The startup and drive layouts have every control the Tready sub demo reads, with toggles where it expects them."""
    from kits.tready import tready_sub_control as sub

    def widgets(path):
        return {c: w for w in json.loads(path.read_text(encoding="utf-8")) for c in w["channels"]}

    startup = widgets(sub.STARTUP_LAYOUT)
    assert {"b1", "b8"} <= startup.keys()

    drive = widgets(sub.DRIVE_LAYOUT)
    assert {f"b{b}" for b in sub.BUTTONS.values()} | {f"a{a}" for a in (*sub.AXES.values(), 3, 4, 5, 6)} <= drive.keys()
    toggles = {c for c, w in drive.items() if w["type"] == "button" and w["parameters"]["mode"] == "toggle"}
    assert toggles == {f"b{sub.BUTTONS['torque']}"}, "follow and haptic are momentary, so a layout sent again keeps them"


def test_tready_sub_follow_and_haptic_flip_on_each_press(fake_mobile_io):
    """Each press flips follow or haptic, holding it isn't needed, and the rings show which are on."""
    from kits.tready import tready_sub_control as sub

    m = fake_mobile_io
    _, parse_drive, rings = sub.make_parsers(has_arms=True, has_mast=False)
    follow, haptic = sub.BUTTONS["follow"], sub.BUTTONS["haptic"]

    def arm_inputs(**buttons):
        m.press(**buttons)
        return parse_drive(m)[1]

    assert not arm_inputs().follow
    assert arm_inputs(**{f"b{follow}": 1}).follow
    assert arm_inputs(**{f"b{follow}": 0}).follow, "releasing the button keeps follow on"
    assert rings() == {follow: True, haptic: False}
    inputs = arm_inputs(**{f"b{haptic}": 1})
    assert inputs.follow and inputs.haptic_fbk
    m.press(**{f"b{haptic}": 0})
    assert not arm_inputs(**{f"b{follow}": 1}).follow, "a second press turns follow off"
    assert rings() == {follow: False, haptic: True}
