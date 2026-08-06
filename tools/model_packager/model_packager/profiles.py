"""Curated output-profile validation for packaging (Part I).

An output profile is package metadata naming a recommended SUBSET of the model's
sites (and a hand-root body) for common online use -- e.g. an external EMG
pipeline that only wants fingertip + arm-marker Cartesian landmarks rather than
every site. The full state output is unaffected; this is metadata only.

Profiles are declared per model alias in config/models.json. At packaging time we
validate every configured name against the ACTUAL packaged model (the native
probe's model manifest, which lists sites and bodies), so a typo or a name that
does not exist in a given model is caught before deployment.

Policy (documented, Part I):
  * A configured site name absent from the model is DROPPED and reported as a
    warning by default; with strict=True it is an error.
  * `bodies` entries are treated as an ordered candidate list for the profile's
    hand-root body (models name this body differently); the packager keeps the
    candidates that exist. If a profile declares bodies but none exist, that is a
    warning by default / error under strict.
The embedded profile records both the resolved names AND what was requested/
missing, so the provenance is auditable and index resolution at runtime is exact.
"""
from __future__ import annotations

from .resolver import PackagerError

_FLAG_KEYS = (
    "include_qpos", "include_qvel", "include_ctrl", "include_act",
    "include_actuator_force", "include_tendon_state",
)
_FLAG_DEFAULTS = {
    "include_qpos": True, "include_qvel": True, "include_ctrl": True,
    "include_act": True, "include_actuator_force": True, "include_tendon_state": False,
}


def resolve_profiles(profiles_cfg: dict, model_manifest: dict, strict: bool = False
                     ) -> tuple[dict, list[str]]:
    """Validate `profiles_cfg` (name -> spec) against `model_manifest` (with its
    "sites" and "bodies" arrays). Returns (embedded_profiles, warnings). Raises
    PackagerError under strict when any configured name is absent."""
    site_names = {s.get("name") for s in model_manifest.get("sites", [])}
    body_names = {b.get("name") for b in model_manifest.get("bodies", [])}

    embedded: dict = {}
    warnings: list[str] = []

    for pname, spec in sorted(profiles_cfg.items()):
        req_sites = list(spec.get("sites", []))
        present_sites = [s for s in req_sites if s in site_names]
        missing_sites = [s for s in req_sites if s not in site_names]

        cand_bodies = list(spec.get("bodies", []))
        present_bodies = [b for b in cand_bodies if b in body_names]
        missing_bodies = [b for b in cand_bodies if b not in body_names]

        problems = []
        if missing_sites:
            problems.append(f"missing sites {missing_sites}")
        if cand_bodies and not present_bodies:
            problems.append(f"no hand-root body of {cand_bodies} present")
        if problems:
            msg = f"output profile '{pname}': " + "; ".join(problems)
            if strict:
                raise PackagerError(msg)
            warnings.append(msg)

        entry = {
            "sites": present_sites,
            "bodies": present_bodies,
        }
        for k in _FLAG_KEYS:
            entry[k] = bool(spec.get(k, _FLAG_DEFAULTS[k]))
        # Provenance for auditability (what was asked vs what resolved).
        entry["requested_sites"] = req_sites
        entry["missing_sites"] = missing_sites
        entry["candidate_bodies"] = cand_bodies
        entry["missing_bodies"] = missing_bodies
        embedded[pname] = entry

    return embedded, warnings
