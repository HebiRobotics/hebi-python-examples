"""Helpers shared across kits: kits/common/utils.py and wait_for_mobile_io in kits/common/mobile_io.py."""

import re
from types import SimpleNamespace

from kits.common.utils import timestamped_log_name


def test_timestamped_log_name_has_no_colons():
    name = timestamped_log_name("arm")
    assert re.fullmatch(r"arm_\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}", name)


def test_wait_for_mobile_io_retries_and_resets_the_lookup(monkeypatch):
    from kits.common import mobile_io

    found = object()
    results = [None] * 5 + [found]
    calls = []
    monkeypatch.setattr(mobile_io, "create_mobile_io", lambda lookup, family, name: calls.append((family, name)) or results.pop(0))
    monkeypatch.setattr(mobile_io, "sleep", lambda s: None)
    resets = []
    lookup = SimpleNamespace(reset=lambda: resets.append(len(calls)))

    assert mobile_io.wait_for_mobile_io(lookup, "Arm", reset_every=2) is found
    assert calls == [("Arm", "mobileIO")] * 6
    assert resets == [2, 4], "the lookup is reset every reset_every failed tries"
