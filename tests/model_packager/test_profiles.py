"""Output-profile validation policy (Part I).

resolve_profiles() validates configured site/body names against a model manifest
(its sites/bodies arrays), dropping+warning on absent names by default and raising
under strict. No MuJoCo needed: a synthetic manifest dict stands in for the probe.
"""
import pytest

from model_packager import profiles
from model_packager.resolver import PackagerError


MANIFEST = {
    "sites": [
        {"name": "THtip"}, {"name": "IFtip"}, {"name": "MFtip"},
        {"name": "R.Radius_marker"}, {"name": "R.Ulna_marker"},
    ],
    "bodies": [
        {"name": "world"}, {"name": "radius"}, {"name": "hand_root"},
    ],
}

CFG = {
    "online_emg_default": {
        "sites": ["THtip", "IFtip", "MFtip", "RFtip", "R.Radius_marker", "NoSuchSite"],
        "bodies": ["hand_root", "lunate"],
        "include_qpos": True,
        "include_tendon_state": False,
    }
}


def test_resolves_present_names_and_warns_on_absent():
    embedded, warnings = profiles.resolve_profiles(CFG, MANIFEST, strict=False)
    p = embedded["online_emg_default"]
    # Only the sites present in the model are kept, in order.
    assert p["sites"] == ["THtip", "IFtip", "MFtip", "R.Radius_marker"]
    assert p["missing_sites"] == ["RFtip", "NoSuchSite"]
    # First present candidate body is kept; absent candidates recorded.
    assert p["bodies"] == ["hand_root"]
    assert p["missing_bodies"] == ["lunate"]
    # Flags preserved / defaulted.
    assert p["include_qpos"] is True
    assert p["include_tendon_state"] is False
    assert p["include_qvel"] is True  # default
    # Provenance retained.
    assert p["requested_sites"][0] == "THtip"
    # A warning names the missing sites.
    assert any("missing sites" in w for w in warnings)


def test_strict_raises_on_absent_site():
    with pytest.raises(PackagerError):
        profiles.resolve_profiles(CFG, MANIFEST, strict=True)


def test_all_present_no_warnings():
    cfg = {
        "p": {"sites": ["THtip", "R.Ulna_marker"], "bodies": ["radius"]},
    }
    embedded, warnings = profiles.resolve_profiles(cfg, MANIFEST, strict=False)
    assert embedded["p"]["sites"] == ["THtip", "R.Ulna_marker"]
    assert embedded["p"]["bodies"] == ["radius"]
    assert warnings == []


def test_empty_config_is_noop():
    embedded, warnings = profiles.resolve_profiles({}, MANIFEST, strict=False)
    assert embedded == {}
    assert warnings == []


def test_body_candidates_none_present_warns():
    cfg = {"p": {"sites": ["THtip"], "bodies": ["nope1", "nope2"]}}
    embedded, warnings = profiles.resolve_profiles(cfg, MANIFEST, strict=False)
    assert embedded["p"]["bodies"] == []
    assert any("hand-root body" in w for w in warnings)
    with pytest.raises(PackagerError):
        profiles.resolve_profiles(cfg, MANIFEST, strict=True)
