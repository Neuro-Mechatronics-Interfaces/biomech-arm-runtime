"""Integration test that packages a real MyoSuite model.

Skipped with an explicit reason when MYOSUITE_ROOT is not set (the model assets
are not vendored). When present, packages the first model in the progression
(myoElbow) and asserts it validates and exposes muscle channels.
"""
import os
from pathlib import Path

import pytest

from model_packager import config, packager

MYOSUITE_ROOT = os.environ.get("MYOSUITE_ROOT") or os.environ.get("MYOSUITE_MODEL_ROOT")


@pytest.mark.skipif(not MYOSUITE_ROOT,
                    reason="MYOSUITE_ROOT not set; MyoSuite model assets unavailable")
def test_package_myoelbow(tmp_path, require_probe):
    root = Path(MYOSUITE_ROOT)
    entry, source_root, display = config.resolve_entry("myoElbow", None, root)
    if not entry.exists():
        pytest.skip(f"myoElbow entry not found under {root}: {entry}")

    out = tmp_path / "myoElbow"
    res = packager.package(entry, out, source_root=source_root, probe=str(require_probe),
                           model_id="myoElbow", display_name=display, force=True)
    assert res.probe.ok
    channels = res.probe.model["activation_channels"]
    assert any(c["is_muscle"] for c in channels), "expected muscle actuators"
    assert (out / "manifest" / "model_manifest.json").is_file()
