"""Command-line interface for the model packager.

Non-interactive; nonzero exit on failure so it works in CI and agent workflows.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import __version__, config, packager
from .resolver import IncludeCycle, MissingDependency, PackagerError, PathTraversal, build_graph
from .validate import ValidationError


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="model_packager",
        description="Package a MyoSuite/MuJoCo MJCF model into a self-contained, "
                    "validated deployment directory for the native runtime.")
    p.add_argument("--version", action="version", version=f"model_packager {__version__}")

    src = p.add_argument_group("model source")
    src.add_argument("--model", help="alias from config/models.json (e.g. myoElbow)")
    src.add_argument("--entry", help="explicit path to the entry MJCF (overrides --model)")
    src.add_argument("--source-root", help="root of the MyoSuite/model tree "
                     "(default: $MYOSUITE_ROOT / $MYOSUITE_MODEL_ROOT, else entry dir)")
    src.add_argument("--config", help="alternate alias config JSON")

    out = p.add_argument_group("output")
    out.add_argument("--output", required=True, help="package directory to create")
    out.add_argument("--model-id", default="", help="stable model id (default: alias or 'model')")
    out.add_argument("--force", action="store_true", help="overwrite an existing package")
    out.add_argument("--emit-mjb", action="store_true",
                     help="also compile+validate a version-pinned .mjb (XML remains authoritative)")

    beh = p.add_argument_group("behavior")
    beh.add_argument("--steps", type=int, default=20, help="zero-control validation steps")
    beh.add_argument("--strict-names", action="store_true",
                     help="treat unnamed runtime-facing actuators as errors")
    beh.add_argument("--timestamp", action="store_true",
                     help="record a wall-clock packaging time (default: reproducible, omitted)")
    beh.add_argument("--probe", help="path to model_probe.exe (default: newest build/*/bin)")
    beh.add_argument("--dry-run", action="store_true",
                     help="resolve and print the dependency graph without writing files")
    beh.add_argument("--no-scene", action="store_true",
                     help="skip the alias's configured scene block (floor / mocap "
                          "primitives / dynamic props for extrinsic forces)")
    beh.add_argument("--verbose", action="store_true")
    return p


def _resolve_source(args) -> tuple[Path, Path, str]:
    root = Path(args.source_root) if args.source_root else None
    return config.resolve_entry(args.model, args.entry, root,
                                Path(args.config) if args.config else None)


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        entry, source_root, display = _resolve_source(args)
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2

    model_id = args.model_id or args.model or Path(entry).stem
    display_name = display

    try:
        if args.dry_run:
            graph = build_graph(entry, source_root)
            summary = packager.dry_run_summary(graph)
            print(json.dumps(summary, indent=2))
            print(f"\n[dry-run] {len(summary['files'])} files, "
                  f"{len(summary['references'])} references; nothing written.",
                  file=sys.stderr)
            return 0

        # Output profiles and the scene block are declared per alias in the config
        # (Part I / extrinsic forces). --no-scene suppresses the latter.
        cfg_path = Path(args.config) if args.config else None
        output_profiles = config.profiles_for(args.model, cfg_path)
        scene = {} if args.no_scene else config.scene_for(args.model, cfg_path)

        result = packager.package(
            entry, args.output, source_root=source_root, probe=args.probe,
            model_id=model_id, display_name=display_name, steps=args.steps,
            emit_mjb=args.emit_mjb, strict_names=args.strict_names,
            reproducible=not args.timestamp, force=args.force, verbose=args.verbose,
            output_profiles=output_profiles, scene=scene)

        for w in result.warnings:
            print(f"warning: {w}", file=sys.stderr)
        m = result.probe.model
        counts = m.get("counts", {})
        muscles = sum(1 for c in m.get("activation_channels", []) if c.get("is_muscle"))
        print(f"packaged '{model_id}' -> {result.output}")
        print(f"  nq={counts.get('nq')} nv={counts.get('nv')} nu={counts.get('nu')} "
              f"na={counts.get('na')}  actuators={len(m.get('activation_channels', []))} "
              f"(muscles={muscles})")
        print(f"  files={len(result.file_records)}  package_hash={result.package_hash[:16]}…")
        print(f"  validation: steps={result.probe.validation.get('steps')} "
              f"warnings={result.probe.validation.get('warnings')} "
              f"finite={result.probe.validation.get('finite')}")
        return 0

    except (MissingDependency, IncludeCycle, PathTraversal) as e:
        print(f"dependency error: {e}", file=sys.stderr)
        return 1
    except ValidationError as e:
        print(f"validation error: {e}", file=sys.stderr)
        return 1
    except PackagerError as e:
        print(f"packaging error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
