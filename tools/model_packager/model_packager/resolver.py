"""Recursive MJCF dependency resolution as an auditable graph.

MuJoCo path semantics implemented here:
  * <include file="X">   -> X is relative to the directory of the file that
                            contains the include (nested includes resolve against
                            their own file). Absolute paths used as-is.
  * <compiler meshdir/texturedir/assetdir> -> asset search dirs, relative to the
                            MAIN model file directory. assetdir is the default for
                            both meshdir and texturedir when they are unset; an
                            explicit meshdir/texturedir overrides it.
  * <mesh/texture/hfield/skin file="F"> -> resolved as
                            main_dir / <effective dir> / F, regardless of which
                            (possibly included) file declares the asset. A tolerant
                            fallback (main_dir/F, then declaring-file-dir/F) is
                            tried if the primary path is absent; the chosen
                            resolution is recorded.

All resolved paths must stay within --source-root (path-traversal safety). Cycles
and missing files raise with a clear dependency chain.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path

from . import xmlio


class PackagerError(Exception):
    pass


class MissingDependency(PackagerError):
    pass


class IncludeCycle(PackagerError):
    pass


class PathTraversal(PackagerError):
    pass


def _norm(p) -> str:
    return os.path.normcase(os.path.normpath(str(p)))


def _within(root: Path, p: Path) -> bool:
    r, q = _norm(root), _norm(p)
    try:
        return os.path.commonpath([r, q]) == r
    except ValueError:
        return False  # e.g. different drives on Windows


def _relposix(path: Path, start: Path) -> str:
    return os.path.relpath(str(path), str(start)).replace(os.sep, "/")


ROLE_DIR = {
    "include": "includes",
    "mesh": "meshes",
    "texture": "textures",
    "hfield": "other-assets",
}


@dataclass
class Ref:
    src_xml: Path       # the XML file that contains the reference
    kind: str           # 'include' | 'mesh' | 'texture' | 'hfield' | 'skin'
    raw: str            # the original attribute value
    tag: str            # MJCF element tag
    resolved: Path      # absolute resolved path
    via: str = ""       # which resolution rule matched (for assets)


@dataclass
class Node:
    abs: Path
    role: str                       # 'entry'|'include'|'mesh'|'texture'|'hfield'
    packaged_rel: str = ""          # path relative to the package model/ dir
    referenced_by: list = field(default_factory=list)  # list[(str_path, kind)]


@dataclass
class Graph:
    entry: Path
    source_root: Path
    nodes: dict = field(default_factory=dict)     # normcase-key -> Node
    xml_docs: dict = field(default_factory=dict)  # normcase-key -> XmlDoc
    refs: list = field(default_factory=list)      # list[Ref]
    # (normcase(src_xml), kind, raw) -> resolved absolute path, for the rewriter.
    ref_lookup: dict = field(default_factory=dict)
    effective_meshdir: str = ""
    effective_texturedir: str = ""

    def resolved_ref(self, src_xml: Path, kind: str, raw: str) -> "Path":
        return self.ref_lookup[(_norm(src_xml), kind, raw)]

    def node_for(self, abs_path: Path) -> Node:
        return self.nodes[_norm(abs_path)]

    # -- helpers --------------------------------------------------------------
    def _node(self, abs_path: Path, role: str) -> Node:
        key = _norm(abs_path)
        n = self.nodes.get(key)
        if n is None:
            n = Node(abs=abs_path, role=role)
            self.nodes[key] = n
        return n

    def xml_nodes(self):
        return [n for n in self.sorted_nodes() if n.role in ("entry", "include")]

    def asset_nodes(self):
        return [n for n in self.sorted_nodes() if n.role in ("mesh", "texture", "hfield")]

    def sorted_nodes(self):
        return [self.nodes[k] for k in sorted(self.nodes.keys())]


def _resolve_rel(base_dir: Path, raw: str) -> Path:
    raw = raw.replace("\\", "/")  # tolerate Windows-authored separators
    p = Path(raw)
    if p.is_absolute():
        return p.resolve()
    return (base_dir / raw).resolve()


def build_graph(entry: Path, source_root: Path | None = None) -> Graph:
    entry = Path(entry).resolve()
    if not entry.exists():
        raise MissingDependency(f"entry model not found: {entry}")
    source_root = Path(source_root).resolve() if source_root else entry.parent
    if not _within(source_root, entry):
        raise PathTraversal(
            f"entry {entry} is not within --source-root {source_root}")

    g = Graph(entry=entry, source_root=source_root)
    compiler_events: list[tuple[str, str]] = []  # (attr, value) in document order

    # -- Pass 1: recursive include resolution (with cycle detection) ----------
    def walk(abs_path: Path, role: str, stack: list[str]):
        key = _norm(abs_path)
        if key in stack:
            chain = " -> ".join(Path(s).name for s in stack + [key])
            raise IncludeCycle(f"include cycle: {chain}")
        if key in g.xml_docs:
            return  # already parsed via another include (diamond, not a cycle)
        if not abs_path.exists():
            raise MissingDependency(f"included file not found: {abs_path}")
        doc = xmlio.load(abs_path)
        g.xml_docs[key] = doc
        g._node(abs_path, role)
        for _el, attr, val in xmlio.iter_compiler_dirs(doc.root):
            compiler_events.append((attr, val))
        for _el, fval in xmlio.iter_includes(doc.root):
            inc_abs = _resolve_rel(abs_path.parent, fval)
            if not _within(source_root, inc_abs):
                raise PathTraversal(
                    f"include escapes source root: '{fval}' in {abs_path.name} -> {inc_abs}")
            g.refs.append(Ref(src_xml=abs_path, kind="include", raw=fval,
                              tag="include", resolved=inc_abs))
            g.ref_lookup[(_norm(abs_path), "include", fval)] = inc_abs
            child = g._node(inc_abs, "include")
            child.referenced_by.append((str(abs_path), "include"))
            walk(inc_abs, "include", stack + [key])

    walk(entry, "entry", [])
    # The entry node's role must be 'entry' even if also included elsewhere.
    g.nodes[_norm(entry)].role = "entry"

    # -- Pass 2: effective compiler dirs (last-wins; assetdir is the default) --
    meshdir = texturedir = assetdir = None
    for attr, val in compiler_events:
        if attr == "meshdir":
            meshdir = val
        elif attr == "texturedir":
            texturedir = val
        elif attr == "assetdir":
            assetdir = val
    g.effective_meshdir = (meshdir if meshdir is not None else (assetdir or "")).replace("\\", "/")
    g.effective_texturedir = (
        texturedir if texturedir is not None else (assetdir or "")).replace("\\", "/")

    # -- Pass 3: asset resolution --------------------------------------------
    main_dir = entry.parent
    for key in sorted(g.xml_docs.keys()):
        doc = g.xml_docs[key]
        decl_dir = doc.path.parent
        for _el, tag, role, fval in xmlio.iter_asset_files(doc.root):
            effdir = g.effective_texturedir if role == "texture" else g.effective_meshdir
            raw = fval.replace("\\", "/")
            candidates = [
                ("main+dir", _resolve_rel(main_dir / effdir if effdir else main_dir, raw)),
                ("main", _resolve_rel(main_dir, raw)),
                ("declaring", _resolve_rel(decl_dir, raw)),
            ]
            chosen = None
            via = ""
            for label, cand in candidates:
                if cand.exists():
                    chosen, via = cand, label
                    break
            if chosen is None:
                raise MissingDependency(
                    f"asset not found: <{tag} file='{fval}'> in {doc.path.name} "
                    f"(searched: {', '.join(str(c) for _l, c in candidates)})")
            if not _within(source_root, chosen):
                raise PathTraversal(
                    f"asset escapes source root: '{fval}' in {doc.path.name} -> {chosen}")
            g.refs.append(Ref(src_xml=doc.path, kind=role, raw=fval, tag=tag,
                              resolved=chosen, via=via))
            g.ref_lookup[(_norm(doc.path), role, fval)] = chosen
            n = g._node(chosen, role)
            n.referenced_by.append((str(doc.path), tag))

    # -- Pass 4: assign deterministic packaged relative paths -----------------
    for n in g.sorted_nodes():
        if n.role == "entry":
            n.packaged_rel = "model.xml"
            continue
        role_dir = ROLE_DIR.get(n.role, "other-assets")
        rel = _relposix(n.abs, source_root)
        if rel.startswith(".."):
            # Should not happen (containment enforced); guard anyway.
            raise PathTraversal(f"packaged path escapes root for {n.abs}")
        n.packaged_rel = f"{role_dir}/{rel}"

    return g
