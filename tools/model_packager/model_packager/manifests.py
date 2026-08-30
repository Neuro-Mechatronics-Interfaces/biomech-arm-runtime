"""Assemble the runtime model manifest, the dependency/provenance manifest, and
source provenance. The runtime manifest reuses the native probe's model section
(the same schema bio_get_manifest emits) and wraps it with packaging metadata, so
there is one manifest schema, not two.
"""
from __future__ import annotations

import hashlib
import subprocess
from pathlib import Path

from . import __version__
from .resolver import Graph, _norm
from .validate import ProbeResult


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def git_revision(path: Path) -> str | None:
    try:
        out = subprocess.run(
            ["git", "-C", str(path), "rev-parse", "HEAD"],
            capture_output=True, text=True, timeout=10)
        if out.returncode == 0:
            return out.stdout.strip()
    except Exception:
        pass
    return None


def _role_of(node_role: str) -> str:
    return {"entry": "entry_xml", "include": "include_xml", "mesh": "mesh",
            "texture": "texture", "hfield": "hfield"}.get(node_role, node_role)


def build_file_records(graph: Graph, package_root: Path) -> list[dict]:
    """One record per packaged file, hashed from its final staged bytes.

    XML files are path-rewritten and serialized during packaging, so their
    source bytes are not necessarily identical to the bytes shipped to clients.
    Deterministic order by packaged path.
    """
    records = []
    for node in graph.sorted_nodes():
        refs = [{"xml": Path(x).name, "kind": k} for (x, k) in node.referenced_by]
        records.append({
            "packaged_path": f"model/{node.packaged_rel}",
            "source_path": str(node.abs),
            "source_name": node.abs.name,
            "sha256": sha256_file(package_root / node.packaged_rel),
            "role": _role_of(node.role),
            "referenced_by": refs,
        })
    records.sort(key=lambda r: r["packaged_path"])
    return records


def package_hash(file_records: list[dict]) -> str:
    """Stable hash of the package content: sorted (packaged_path, sha256)."""
    h = hashlib.sha256()
    for r in sorted(file_records, key=lambda r: r["packaged_path"]):
        h.update(r["packaged_path"].encode("utf-8"))
        h.update(b"\0")
        h.update(r["sha256"].encode("ascii"))
        h.update(b"\n")
    return h.hexdigest()


def build_dependency_manifest(graph: Graph, file_records: list[dict], pkg_hash: str) -> dict:
    references = []
    for r in graph.refs:
        references.append({
            "src_xml": Path(r.src_xml).name,
            "kind": r.kind,
            "raw": r.raw,
            "resolved": str(r.resolved),
            "via": r.via,
        })
    references.sort(key=lambda x: (x["src_xml"], x["kind"], x["raw"]))
    return {
        "schema_version": 1,
        "entry": str(graph.entry),
        "source_root": str(graph.source_root),
        "effective_meshdir": graph.effective_meshdir,
        "effective_texturedir": graph.effective_texturedir,
        "package_hash": pkg_hash,
        "file_count": len(file_records),
        "files": file_records,
        "references": references,
    }


def build_source_provenance(graph: Graph, file_records: list[dict], pkg_hash: str,
                            mujoco_version: str, model_id: str,
                            reproducible: bool, timestamp: str | None) -> dict:
    rev = git_revision(graph.source_root) or git_revision(graph.entry.parent)
    prov = {
        "schema_version": 1,
        "model_id": model_id,
        "packager_version": __version__,
        "source_entry": str(graph.entry),
        "source_root": str(graph.source_root),
        "source_revision": rev,
        "mujoco_version": mujoco_version,
        "package_hash": pkg_hash,
        "file_count": len(file_records),
        "reproducible_policy": (
            "timestamps omitted for reproducible builds" if reproducible
            else "wall-clock timestamp recorded"),
        "packaged_at": None if reproducible else timestamp,
        "note": ("Source assets retain their upstream (e.g. Apache-2.0) license "
                 "headers; see metadata/licenses and NOTICE."),
    }
    return prov


def build_model_manifest(probe: ProbeResult, graph: Graph, file_records: list[dict],
                         pkg_hash: str, model_id: str, display_name: str,
                         reproducible: bool, timestamp: str | None,
                         output_profiles: dict | None = None,
                         model_hash: str = "") -> dict:
    """The runtime-consumable manifest: the probe's model section (schema v2) plus
    a packaging envelope. `output_profiles` (already validated against the model)
    is embedded so the runtime/consumers can resolve the curated subset once.

    `model_hash` is the compiled model's canonical identity (SHA-256 of the emitted
    model.mjb, or of the staged entry XML when no mjb is emitted). The native probe
    only echoes a `--model-hash` passthrough, so the packager computes it from the
    deterministic staged bytes and writes it here; consumers (e.g. the MATLAB
    biomech.MexSession) require a nonempty model_hash."""
    model = dict(probe.model)  # copy the shared schema-v2 model manifest
    if output_profiles:
        model["output_profiles"] = output_profiles
    if model_hash:
        model["model_hash"] = model_hash
    rev = git_revision(graph.source_root) or git_revision(graph.entry.parent)
    model["model_id"] = model_id
    if display_name:
        model["model_display_name"] = display_name
    model["package"] = {
        "packager_version": __version__,
        "package_hash": pkg_hash,
        "source_entry": str(graph.entry),
        "source_root": str(graph.source_root),
        "source_revision": rev,
        "reproducible_policy": (
            "timestamps omitted" if reproducible else "wall-clock timestamp recorded"),
        "packaged_at": None if reproducible else timestamp,
        "dependency_count": len(file_records),
        "validation": probe.validation,
    }
    if "mjb" in probe.raw:
        mjb = dict(probe.raw["mjb"])
        # Record the mjb's final packaged location, not the transient staging path.
        if mjb.get("emitted"):
            mjb["path"] = "model/model.mjb"
        model["package"]["mjb"] = mjb
    model["source_files"] = file_records
    return model
