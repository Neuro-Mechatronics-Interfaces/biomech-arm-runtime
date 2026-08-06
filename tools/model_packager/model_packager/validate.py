"""Invoke the native model_probe validator (pinned MuJoCo) and parse its JSON.

Keeping validation native means the packager never needs the MuJoCo Python
bindings and validates against the exact library the runtime links.
"""
from __future__ import annotations

import json
import os
import subprocess
from dataclasses import dataclass
from pathlib import Path

from .resolver import PackagerError

REPO_ROOT = Path(__file__).resolve().parents[3]
PROBE_EXE = "model_probe.exe" if os.name == "nt" else "model_probe"


class ValidationError(PackagerError):
    pass


def find_probe(explicit: str | None = None) -> Path:
    # 1) explicit CLI path; 2) env var; 3) newest build/*/bin/model_probe.
    candidates: list[Path] = []
    if explicit:
        candidates.append(Path(explicit))
    env = os.environ.get("BIOMECH_MODEL_PROBE")
    if env:
        candidates.append(Path(env))
    for p in candidates:
        if p.is_file():
            return p.resolve()

    build_hits = sorted(
        REPO_ROOT.glob(f"build/*/bin/{PROBE_EXE}"),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if build_hits:
        return build_hits[0].resolve()

    raise ValidationError(
        f"could not locate {PROBE_EXE}. Build the project (windows-prebuilt-release-msvc) "
        f"or pass --probe / set BIOMECH_MODEL_PROBE.")


@dataclass
class ProbeResult:
    ok: bool
    raw: dict
    exit_code: int

    @property
    def model(self) -> dict:
        return self.raw.get("model", {})

    @property
    def validation(self) -> dict:
        return self.raw.get("validation", {})

    @property
    def error(self) -> str:
        return self.raw.get("error", "")


def run_probe(model_xml: Path, *, probe: Path, steps: int = 20, model_id: str = "biomech-model",
              display_name: str = "", model_hash: str = "", emit_mjb: Path | None = None) -> ProbeResult:
    cmd = [str(probe), str(model_xml), "--steps", str(steps), "--model-id", model_id]
    if display_name:
        cmd += ["--model-display-name", display_name]
    if model_hash:
        cmd += ["--model-hash", model_hash]
    if emit_mjb:
        cmd += ["--emit-mjb", str(emit_mjb)]

    proc = subprocess.run(cmd, capture_output=True, text=True)
    out = proc.stdout.strip()
    if not out:
        raise ValidationError(
            f"model_probe produced no output (exit {proc.returncode}). stderr:\n{proc.stderr}")
    try:
        data = json.loads(out)
    except json.JSONDecodeError as e:
        raise ValidationError(
            f"could not parse model_probe output as JSON: {e}\noutput:\n{out[:2000]}")
    return ProbeResult(ok=bool(data.get("ok")), raw=data, exit_code=proc.returncode)
