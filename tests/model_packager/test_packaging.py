"""Integration tests: full packaging + native MuJoCo validation.

These require the built model_probe (require_probe skips otherwise).
"""
import json
import hashlib
from pathlib import Path

import pytest

from model_packager import packager
from model_packager.resolver import PackagerError
from model_packager.validate import ValidationError


def _load_json(p: Path) -> dict:
    return json.loads(Path(p).read_text(encoding="utf-8"))


def _package(fixtures, name, entry, out, probe, **kw):
    return packager.package(
        fixtures / name / entry, out, source_root=fixtures / name,
        probe=str(probe), model_id=name, **kw)


def test_package_simple(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    res = _package(fixtures, "simple", "model.xml", out, require_probe)
    # Structure.
    assert (out / "model" / "model.xml").is_file()
    assert (out / "manifest" / "model_manifest.json").is_file()
    assert (out / "manifest" / "dependency_manifest.json").is_file()
    assert (out / "metadata" / "source_provenance.json").is_file()
    # Validation succeeded.
    assert res.probe.ok
    assert res.probe.validation["warnings"] == 0
    # Manifest reflects the model.
    m = _load_json(out / "manifest" / "model_manifest.json")
    assert m["counts"]["nu"] == 1
    assert m["activation_channels"][0]["name"] == "m"
    # model_hash is populated (consumers such as biomech.MexSession reject empty)
    # and is the sha256 of the staged entry XML when no mjb is emitted.
    assert isinstance(m["model_hash"], str) and len(m["model_hash"]) == 64
    entry_sha = hashlib.sha256((out / "model" / "model.xml").read_bytes()).hexdigest()
    assert m["model_hash"] == entry_sha


def test_model_hash_is_mjb_sha_when_emitted(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    _package(fixtures, "simple", "model.xml", out, require_probe, emit_mjb=True)
    m = _load_json(out / "manifest" / "model_manifest.json")
    # When a compiled model.mjb is shipped, model_hash is that file's sha256 —
    # the canonical identity of the model the runtime actually loads.
    mjb_sha = hashlib.sha256((out / "model" / "model.mjb").read_bytes()).hexdigest()
    assert m["model_hash"] == mjb_sha
    assert len(m["model_hash"]) == 64


def test_license_header_preserved(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    _package(fixtures, "simple", "model.xml", out, require_probe)
    text = (out / "model" / "model.xml").read_text(encoding="utf-8")
    assert "License header preserved" in text  # the fixture's leading comment


def test_package_includes_flattened_and_loads(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    res = _package(fixtures, "includes", "main.xml", out, require_probe)
    assert (out / "model" / "includes" / "parts" / "defaults.xml").is_file()
    assert (out / "model" / "includes" / "parts" / "nested" / "child.xml").is_file()
    # The packaged entry loads (validated), and picked up the nested body's joint.
    assert res.probe.ok
    assert res.probe.model["counts"]["nu"] == 1  # motor a0
    assert res.probe.model["counts"]["njnt"] == 2  # j0 + nested j1


def test_package_assets_mesh_copied_and_loads(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    res = _package(fixtures, "assets", "model.xml", out, require_probe)
    # Mesh copied under model/meshes/... and meshdir stripped from compiler.
    mesh_files = list((out / "model" / "meshes").rglob("tet.obj"))
    assert mesh_files, "mesh not copied"
    entry_text = (out / "model" / "model.xml").read_text(encoding="utf-8")
    assert "meshdir" not in entry_text  # dir stripped; file path made main-relative
    assert res.probe.ok
    assert res.probe.model["counts"]["nmesh"] == 1


def test_dupbasename_no_collision(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    res = _package(fixtures, "dupbasename", "main.xml", out, require_probe)
    assert (out / "model" / "includes" / "a" / "part.xml").is_file()
    assert (out / "model" / "includes" / "b" / "part.xml").is_file()
    assert res.probe.ok


def test_duplicate_name_fails_before_or_during_validation(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    with pytest.raises(PackagerError):
        _package(fixtures, "dupname", "model.xml", out, require_probe)


def test_deterministic_output_hash(fixtures, tmp_path, require_probe):
    out1, out2 = tmp_path / "p1", tmp_path / "p2"
    r1 = _package(fixtures, "includes", "main.xml", out1, require_probe)
    r2 = _package(fixtures, "includes", "main.xml", out2, require_probe)
    assert r1.package_hash == r2.package_hash
    # Entry XML bytes identical too.
    a = (out1 / "model" / "model.xml").read_bytes()
    b = (out2 / "model" / "model.xml").read_bytes()
    assert a == b


def test_stale_output_cleaned_on_repackage(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    _package(fixtures, "simple", "model.xml", out, require_probe)
    stray = out / "model" / "stale_stray.txt"
    stray.write_text("leftover")
    # Re-package with force; stray from the previous package must be gone.
    _package(fixtures, "simple", "model.xml", out, require_probe, force=True)
    assert not stray.exists()


def test_refuses_existing_without_force(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    _package(fixtures, "simple", "model.xml", out, require_probe)
    with pytest.raises(PackagerError):
        _package(fixtures, "simple", "model.xml", out, require_probe)  # no force


def test_manifest_index_name_consistency(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    res = _package(fixtures, "includes", "main.xml", out, require_probe)
    m = _load_json(out / "manifest" / "model_manifest.json")
    # activation_channels indices are dense 0..nu-1 and match the joints list size.
    idxs = [c["index"] for c in m["activation_channels"]]
    assert idxs == list(range(len(idxs)))
    assert m["counts"]["nu"] == len(m["activation_channels"])
    # Dependency manifest lists every packaged file with a sha256.
    dep = _load_json(out / "manifest" / "dependency_manifest.json")
    assert dep["file_count"] == len(dep["files"])
    assert all(len(f["sha256"]) == 64 for f in dep["files"])
    for record in dep["files"]:
        packaged = out / record["packaged_path"]
        assert hashlib.sha256(packaged.read_bytes()).hexdigest() == record["sha256"]


def test_emit_mjb_roundtrip(fixtures, tmp_path, require_probe):
    out = tmp_path / "pkg"
    res = _package(fixtures, "simple", "model.xml", out, require_probe, emit_mjb=True)
    assert (out / "model" / "model.mjb").is_file()
    mjb = res.probe.raw.get("mjb")
    assert mjb and mjb["reload_ok"] and mjb["dims_match"]
