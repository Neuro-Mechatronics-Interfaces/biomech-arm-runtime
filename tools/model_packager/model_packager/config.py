"""Model alias resolution.

Aliases (myoElbow, myoHand, myoArmNoHandMuscles, myoArm) map to entry XML paths
relative to a source root, via a checked-in config file. Discovery precedence:
explicit --entry > alias entry. Source root precedence: --source-root >
$MYOSUITE_ROOT > $MYOSUITE_MODEL_ROOT. No arbitrary filesystem searching.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "models.json"


def load_aliases(config_path: Path | None = None) -> dict:
    p = Path(config_path) if config_path else CONFIG_PATH
    if not p.exists():
        return {}
    data = json.loads(p.read_text(encoding="utf-8"))
    return data.get("aliases", {})


def profiles_for(alias: str | None, config_path: Path | None = None) -> dict:
    """Return the output_profiles dict declared for `alias` in the config, or {}.
    Explicit --entry runs (no alias) have no configured profiles."""
    if not alias:
        return {}
    aliases = load_aliases(config_path)
    info = aliases.get(alias, {})
    return info.get("output_profiles", {}) or {}


def scene_for(alias: str | None, config_path: Path | None = None) -> dict:
    """Return the `scene` block declared for `alias` in the config, or {} (the
    extrinsic-force / resting-surface primitive pool; see scene.py). Explicit
    --entry runs (no alias) have no configured scene."""
    if not alias:
        return {}
    aliases = load_aliases(config_path)
    info = aliases.get(alias, {})
    return info.get("scene", {}) or {}


def source_root_from_env() -> Path | None:
    for var in ("MYOSUITE_ROOT", "MYOSUITE_MODEL_ROOT"):
        v = os.environ.get(var)
        if v:
            return Path(v)
    return None


def resolve_entry(alias: str | None, entry: str | None, source_root: Path | None,
                  config_path: Path | None = None) -> tuple[Path, Path, str]:
    """Return (entry_path, source_root, display_name).

    Explicit --entry wins. Otherwise the alias entry (relative to source root) is
    used. Raises ValueError with actionable text on ambiguity/absence.
    """
    root = source_root or source_root_from_env()

    if entry:
        # Explicit --entry is relative to the CWD (or absolute); it is NOT joined
        # onto --source-root (only alias entries are root-relative). --source-root
        # only defines the containment boundary for dependency resolution.
        entry_path = Path(entry).resolve()
        root = Path(root).resolve() if root else entry_path.parent
        return entry_path, root, ""

    if alias:
        aliases = load_aliases(config_path)
        if alias not in aliases:
            raise ValueError(
                f"unknown model alias '{alias}'. Known: {', '.join(sorted(aliases)) or '(none)'}")
        if root is None:
            raise ValueError(
                f"alias '{alias}' needs a source root: pass --source-root or set "
                f"MYOSUITE_ROOT / MYOSUITE_MODEL_ROOT")
        info = aliases[alias]
        entry_path = (Path(root) / info["entry"]).resolve()
        return entry_path, Path(root).resolve(), info.get("display_name", alias)

    raise ValueError("provide --entry <xml> or --model <alias>")
