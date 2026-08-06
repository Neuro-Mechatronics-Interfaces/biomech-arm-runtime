"""Scene-block injection for the packaged MJCF (extrinsic forces / resting
surfaces, Feature A of docs/extrinsic_forces_and_afferents.md).

`mjModel` is immutable after compile, so the runtime cannot add geometry on the
fly. Instead the packager pre-declares a fixed POOL of scene primitives in the
packaged model; the runtime positions/enables them via bio_set_mocap_pose /
bio_set_body_wrench / bio_set_gravity. This module injects that pool into the
entry model's <worldbody> before validation:

  * an optional static ground <geom type="plane"> (never falls, always collides);
  * N mocap primitive bodies (<body mocap="true"> with one collidable geom) --
    kinematically anchored surfaces the caller repositions to match how the arm
    is resting, addressed at runtime by their 0-based mocap index;
  * M free-joint dynamic props (<body><freejoint/>...) that DO fall under gravity.

The resulting scene.mocap / scene.dynamic_bodies lists are emitted by the native
model manifest (build_model_manifest_json) once the augmented model is probed, so
this module only edits XML -- it does not write manifest JSON itself.

Collision policy: a scene primitive collides with the arm but not with other
scene primitives by default (contype=2, conaffinity=1, assuming the arm geoms use
the MuJoCo default 1/1). Both are overridable per primitive.
"""
from __future__ import annotations

from lxml import etree

from .resolver import PackagerError

_PRIMITIVE_TYPES = ("box", "sphere", "capsule", "cylinder", "ellipsoid", "plane")

# Default collision bitmasks for scene primitives: collide with the arm (default
# 1/1) but not with each other.
_DEF_CONTYPE = 2
_DEF_CONAFFINITY = 1


class SceneError(PackagerError):
    pass


def _fmt_vec(values) -> str:
    return " ".join(repr(float(v)) if not float(v).is_integer() else str(int(v))
                     for v in values)


def _require_type(name: str, gtype: str) -> None:
    if gtype not in _PRIMITIVE_TYPES:
        raise SceneError(
            f"scene primitive '{name}': type '{gtype}' is not a supported primitive "
            f"({', '.join(_PRIMITIVE_TYPES)})")


def _worldbody(root: etree._Element) -> etree._Element:
    wb = root.find("worldbody")
    if wb is None:
        wb = etree.SubElement(root, "worldbody")
    return wb


def _set_geom_common(geom: etree._Element, spec: dict, name: str) -> None:
    gtype = spec.get("type", "box")
    _require_type(name, gtype)
    geom.set("type", gtype)
    if "size" in spec:
        geom.set("size", _fmt_vec(spec["size"]))
    if "rgba" in spec:
        geom.set("rgba", _fmt_vec(spec["rgba"]))
    # Collision filtering (overridable); scene primitives keep off each other.
    geom.set("contype", str(int(spec.get("contype", _DEF_CONTYPE))))
    geom.set("conaffinity", str(int(spec.get("conaffinity", _DEF_CONAFFINITY))))
    if "friction" in spec:
        geom.set("friction", _fmt_vec(spec["friction"]))


def inject_scene(root: etree._Element, scene: dict) -> dict:
    """Inject the configured scene block into `root` (the entry MJCF root). Returns
    a small summary dict (counts) for logging. Raises SceneError on a bad spec."""
    if not scene:
        return {"floor": False, "mocap": 0, "dynamic": 0}

    wb = _worldbody(root)
    seen_names: set[str] = set()

    def _unique(name: str) -> str:
        if not name:
            raise SceneError("scene primitive requires a 'name'")
        if name in seen_names:
            raise SceneError(f"duplicate scene primitive name '{name}'")
        seen_names.add(name)
        return name

    # --- Ground plane (static, in worldbody) ---------------------------------
    floor = scene.get("floor")
    has_floor = False
    if floor:
        has_floor = True
        fspec = floor if isinstance(floor, dict) else {}
        g = etree.SubElement(wb, "geom")
        g.set("name", _unique(fspec.get("name", "scene_floor")))
        g.set("type", "plane")
        g.set("size", _fmt_vec(fspec.get("size", [0, 0, 0.05])))
        g.set("pos", _fmt_vec(fspec.get("pos", [0, 0, 0])))
        if "quat" in fspec:
            g.set("quat", _fmt_vec(fspec["quat"]))
        g.set("rgba", _fmt_vec(fspec.get("rgba", [0.7, 0.75, 0.8, 1])))
        g.set("contype", str(int(fspec.get("contype", 1))))
        g.set("conaffinity", str(int(fspec.get("conaffinity", 1))))

    # --- Mocap primitive bodies (kinematic anchors) --------------------------
    mocap_specs = scene.get("mocap_primitives", []) or []
    for spec in mocap_specs:
        name = _unique(spec.get("name", ""))
        body = etree.SubElement(wb, "body")
        body.set("name", name)
        body.set("mocap", "true")
        body.set("pos", _fmt_vec(spec.get("pos", [0, 0, 0])))
        if "quat" in spec:
            body.set("quat", _fmt_vec(spec["quat"]))
        geom = etree.SubElement(body, "geom")
        geom.set("name", name + "_geom")
        _set_geom_common(geom, spec, name)

    # --- Free-joint dynamic props (fall under gravity) -----------------------
    prop_specs = scene.get("dynamic_props", []) or []
    for spec in prop_specs:
        name = _unique(spec.get("name", ""))
        body = etree.SubElement(wb, "body")
        body.set("name", name)
        body.set("pos", _fmt_vec(spec.get("pos", [0, 0, 0])))
        if "quat" in spec:
            body.set("quat", _fmt_vec(spec["quat"]))
        etree.SubElement(body, "freejoint")
        geom = etree.SubElement(body, "geom")
        geom.set("name", name + "_geom")
        _set_geom_common(geom, spec, name)
        # A free body needs mass; take it from an explicit mass or a density.
        if "mass" in spec:
            geom.set("mass", repr(float(spec["mass"])))
        elif "density" in spec:
            geom.set("density", repr(float(spec["density"])))

    return {"floor": has_floor, "mocap": len(mocap_specs), "dynamic": len(prop_specs)}
