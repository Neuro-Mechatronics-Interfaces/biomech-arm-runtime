"""Stable-name validation.

MuJoCo requires names to be unique within each object namespace and rejects
duplicates at compile time; we check here first so the diagnostic can name the
object type and source file before MuJoCo's terser error. Policy for unnamed
objects:

  * Runtime-facing actuators (activation channels) SHOULD be named. Unnamed ones
    are allowed but receive deterministic index-based synthetic names
    ("actuator_<i>") in the manifest; this is reported as a warning (or an error
    under --strict-names).
  * Incidental unnamed geoms/bodies/etc. that MuJoCo permits are not flagged.
"""
from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field

from .resolver import Graph, _norm

# Tag -> namespace for objects named directly on the element.
TAG_NAMESPACES = {
    "body": "body",
    "geom": "geom",
    "joint": "joint",
    "freejoint": "joint",
    "site": "site",
    "mesh": "mesh",
    "texture": "texture",
    "material": "material",
    "hfield": "hfield",
    "camera": "camera",
    "light": "light",
}

# Container -> namespace for objects named on the container's direct children.
CONTAINER_NAMESPACES = {
    "actuator": "actuator",
    "tendon": "tendon",
    "sensor": "sensor",
}


@dataclass
class NameReport:
    duplicates: list = field(default_factory=list)   # (namespace, name, [files])
    unnamed_actuators: int = 0
    warnings: list = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.duplicates


def _has_default_ancestor(el) -> bool:
    p = el.getparent()
    while p is not None:
        if isinstance(p.tag, str) and p.tag == "default":
            return True
        p = p.getparent()
    return False


def audit(graph: Graph, strict: bool = False) -> NameReport:
    # (namespace, name) -> list of source files each occurrence came from.
    counts: dict[tuple[str, str], list[str]] = defaultdict(list)
    unnamed_actuators = 0

    for node in graph.xml_nodes():
        doc = graph.xml_docs[_norm(node.abs)]
        root = doc.root

        for tag, ns in TAG_NAMESPACES.items():
            for el in root.iter(tag):
                if _has_default_ancestor(el):
                    continue  # <default> blocks configure, they don't declare objects
                nm = el.get("name")
                if nm:
                    counts[(ns, nm)].append(doc.path.name)

        for container, ns in CONTAINER_NAMESPACES.items():
            for cont in root.iter(container):
                for child in cont:
                    if not isinstance(child.tag, str):
                        continue  # skip comments/PIs
                    nm = child.get("name")
                    if nm:
                        counts[(ns, nm)].append(doc.path.name)
                    elif ns == "actuator":
                        unnamed_actuators += 1

    report = NameReport(unnamed_actuators=unnamed_actuators)
    # A name bound more than once within a namespace is a duplicate (MuJoCo will
    # also reject it; we flag early with the object type and source files).
    for (ns, nm), files in sorted(counts.items()):
        if len(files) > 1:
            report.duplicates.append((ns, nm, files))

    if unnamed_actuators:
        msg = (f"{unnamed_actuators} unnamed actuator(s); index-based synthetic "
               f"names will be used")
        if strict:
            report.duplicates.append(("actuator", "<unnamed>", []))  # force failure
        else:
            report.warnings.append(msg)

    return report
