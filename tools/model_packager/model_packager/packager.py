"""End-to-end packaging orchestrator.

Flow: resolve graph -> stable-name audit -> build a staging tree (copy assets,
rewrite XML paths, strip compiler dirs) -> validate with native model_probe ->
assemble manifests + provenance + licenses -> atomically replace the output.
Re-running with identical inputs yields byte-identical output (timestamps are
omitted unless --timestamp is given).
"""
from __future__ import annotations

import json
import os
import shutil
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

from . import names, profiles, scene as scene_mod, xmlio
from .manifests import (build_dependency_manifest, build_file_records,
                        build_model_manifest, build_source_provenance, package_hash,
                        sha256_file)
from .resolver import Graph, PackagerError, _norm, build_graph
from .validate import ProbeResult, ValidationError, find_probe, run_probe

LICENSE_GLOBS = ("LICENSE*", "NOTICE*", "COPYING*", "License*")


class PackageExists(PackagerError):
    pass


@dataclass
class PackageResult:
    output: Path
    graph: Graph
    probe: ProbeResult
    package_hash: str
    file_records: list
    name_report: names.NameReport
    warnings: list = field(default_factory=list)


def _rewrite_and_save(graph: Graph, doc: xmlio.XmlDoc, staging_model: Path) -> None:
    this_node = graph.node_for(doc.path)
    this_abs = staging_model / this_node.packaged_rel
    this_dir = this_abs.parent

    for el, fval in xmlio.iter_includes(doc.root):
        inc_abs = graph.resolved_ref(doc.path, "include", fval)
        inc_node = graph.node_for(inc_abs)
        inc_packaged = staging_model / inc_node.packaged_rel
        new = os.path.relpath(inc_packaged, this_dir).replace(os.sep, "/")
        el.set("file", new)

    for el, _tag, role, fval in xmlio.iter_asset_files(doc.root):
        asset_abs = graph.resolved_ref(doc.path, role, fval)
        asset_node = graph.node_for(asset_abs)
        # meshdir/texturedir are stripped below, so asset paths become relative to
        # the main model directory == the packaged asset's path under model/.
        el.set("file", asset_node.packaged_rel)

    for el in doc.root.iter("compiler"):
        for attr in xmlio.DIR_ATTRS:
            if el.get(attr) is not None:
                del el.attrib[attr]

    xmlio.save(doc, this_abs)


def _copy_assets(graph: Graph, staging_model: Path) -> None:
    for node in graph.asset_nodes():
        dest = staging_model / node.packaged_rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(node.abs, dest)


def _copy_licenses(graph: Graph, staging_meta: Path) -> list[str]:
    dest = staging_meta / "licenses"
    copied: list[str] = []
    seen: set[str] = set()
    search_dirs = [graph.entry.parent, graph.source_root]
    for d in search_dirs:
        for pat in LICENSE_GLOBS:
            for f in sorted(Path(d).glob(pat)):
                if f.is_file() and f.name not in seen:
                    dest.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(f, dest / f.name)
                    seen.add(f.name)
                    copied.append(f.name)
    return copied


def dry_run_summary(graph: Graph) -> dict:
    return {
        "entry": str(graph.entry),
        "source_root": str(graph.source_root),
        "effective_meshdir": graph.effective_meshdir,
        "effective_texturedir": graph.effective_texturedir,
        "files": [
            {"role": n.role, "source": str(n.abs), "packaged": f"model/{n.packaged_rel}"}
            for n in graph.sorted_nodes()
        ],
        "references": [
            {"src_xml": Path(r.src_xml).name, "kind": r.kind, "raw": r.raw,
             "resolved": str(r.resolved), "via": r.via}
            for r in graph.refs
        ],
    }


def _atomic_replace(staging: Path, output: Path) -> None:
    output = Path(output)
    old = output.with_name(output.name + ".old")
    if old.exists():
        shutil.rmtree(old)
    if output.exists():
        os.replace(output, old)      # move current aside (fast rename)
    os.replace(staging, output)      # move staging into place (fast rename)
    if old.exists():
        shutil.rmtree(old)


def package(entry, output, *, source_root=None, probe=None, model_id="biomech-model",
            display_name="", steps=20, emit_mjb=False, strict_names=False,
            reproducible=True, force=False, dry_run=False, verbose=False,
            output_profiles=None, scene=None) -> PackageResult:
    graph = build_graph(entry, source_root)

    if dry_run:
        # Resolve + report only; no filesystem changes.
        return PackageResult(output=Path(output), graph=graph, probe=None,  # type: ignore
                             package_hash="", file_records=[],
                             name_report=names.audit(graph, strict_names))

    name_report = names.audit(graph, strict=strict_names)
    if not name_report.ok:
        details = "; ".join(f"{ns}:'{nm}' in {files}" for ns, nm, files in name_report.duplicates)
        raise PackagerError(f"stable-name validation failed: {details}")

    probe_exe = find_probe(probe)
    output = Path(output).resolve()
    if output.exists() and not force:
        raise PackageExists(
            f"output already exists: {output} (use --force to overwrite)")

    staging = output.with_name(output.name + ".staging")
    if staging.exists():
        shutil.rmtree(staging)
    staging_model = staging / "model"
    staging_manifest = staging / "manifest"
    staging_meta = staging / "metadata"
    for d in (staging_model, staging_manifest, staging_meta):
        d.mkdir(parents=True, exist_ok=True)

    # Inject the optional scene block (floor / mocap primitives / dynamic props)
    # into the ENTRY model before path rewriting + save, so the pre-declared
    # primitive pool is compiled into the packaged model (mjModel is immutable at
    # runtime). Injected geoms are primitives with no asset/file refs, so the
    # rewriter passes over them untouched.
    scene_summary = None
    if scene:
        entry_doc = graph.xml_docs[_norm(graph.entry)]
        scene_summary = scene_mod.inject_scene(entry_doc.root, scene)

    # Build the self-contained model tree: copy assets, then rewrite + save each
    # XML (entry + includes).
    _copy_assets(graph, staging_model)
    for node in graph.xml_nodes():
        doc = graph.xml_docs[_norm(node.abs)]
        _rewrite_and_save(graph, doc, staging_model)

    entry_packaged = staging_model / "model.xml"
    mjb_path = (staging_model / "model.mjb") if emit_mjb else None

    # Validate the STAGED package with the pinned MuJoCo.
    probe_res = run_probe(entry_packaged, probe=probe_exe, steps=steps, model_id=model_id,
                          display_name=display_name, emit_mjb=mjb_path)
    if not probe_res.ok:
        shutil.rmtree(staging, ignore_errors=True)
        raise ValidationError(f"MuJoCo validation failed: {probe_res.error}")

    # Manifests + provenance.
    file_records = build_file_records(graph, staging_model)
    pkg_hash = package_hash(file_records)
    mj_version = probe_res.model.get("mujoco_version", "")
    ts = None if reproducible else datetime.now(timezone.utc).isoformat()

    # Canonical model identity hash. The native probe only echoes a --model-hash
    # passthrough, so it is computed here from the deterministic staged bytes:
    # the emitted model.mjb when present (the compiled model shipped to clients),
    # else the staged entry XML. Consumers such as the MATLAB biomech.MexSession
    # reject a manifest with an empty model_hash, so this must always be nonempty.
    model_hash_source = mjb_path if (mjb_path and mjb_path.exists()) else entry_packaged
    model_hash = sha256_file(model_hash_source)

    # Validate + resolve any configured output profiles against the real model
    # (its sites/bodies). Under --strict-names an absent name is fatal; otherwise
    # it is dropped and surfaced as a warning.
    profile_warnings: list[str] = []
    embedded_profiles: dict = {}
    if output_profiles:
        embedded_profiles, profile_warnings = profiles.resolve_profiles(
            output_profiles, probe_res.model, strict=strict_names)

    model_manifest = build_model_manifest(probe_res, graph, file_records, pkg_hash, model_id,
                                          display_name, reproducible, ts,
                                          output_profiles=embedded_profiles,
                                          model_hash=model_hash)
    dep_manifest = build_dependency_manifest(graph, file_records, pkg_hash)
    provenance = build_source_provenance(graph, file_records, pkg_hash, mj_version, model_id,
                                         reproducible, ts)

    def _write_json(path: Path, obj: dict) -> None:
        path.write_text(json.dumps(obj, indent=2, sort_keys=False) + "\n", encoding="utf-8")

    _write_json(staging_manifest / "model_manifest.json", model_manifest)
    _write_json(staging_manifest / "dependency_manifest.json", dep_manifest)
    _write_json(staging_meta / "source_provenance.json", provenance)
    _copy_licenses(graph, staging_meta)

    _atomic_replace(staging, output)

    warnings = list(name_report.warnings) + profile_warnings
    if scene_summary:
        warnings.append(
            f"scene injected: floor={scene_summary['floor']} "
            f"mocap={scene_summary['mocap']} dynamic={scene_summary['dynamic']} "
            f"(validated by the probe as part of the compiled model)")
    return PackageResult(output=output, graph=graph, probe=probe_res, package_hash=pkg_hash,
                         file_records=file_records, name_report=name_report,
                         warnings=warnings)
