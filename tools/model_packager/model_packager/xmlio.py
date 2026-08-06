"""XML load/save that preserves MJCF comments (including leading Apache license
headers), attribute order, and structure. Uses lxml -- a real parser -- so path
rewriting never touches raw text with regexes.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from lxml import etree


@dataclass
class XmlDoc:
    path: Path              # absolute source path
    tree: etree._ElementTree
    had_declaration: bool   # whether the source began with <?xml ... ?>

    @property
    def root(self) -> etree._Element:
        return self.tree.getroot()


def load(path: Path) -> XmlDoc:
    p = Path(path).resolve()
    # Keep comments and processing instructions; preserve whitespace so the
    # serialized output stays close to the source and is deterministic.
    parser = etree.XMLParser(remove_blank_text=False, remove_comments=False,
                             resolve_entities=False)
    tree = etree.parse(str(p), parser)
    raw_head = p.read_bytes()[:64].lstrip()
    had_decl = raw_head.startswith(b"<?xml")
    return XmlDoc(path=p, tree=tree, had_declaration=had_decl)


def save(doc: XmlDoc, dest: Path) -> None:
    dest = Path(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    # Serialize the whole tree (not just the root) so leading/trailing comments
    # and the license header are retained. lxml preserves attribute order.
    data = etree.tostring(
        doc.tree,
        pretty_print=False,
        xml_declaration=doc.had_declaration,
        encoding="UTF-8",
    )
    dest.write_bytes(data)


# --- MJCF element/attribute vocabulary used by the resolver -------------------

# Elements that reference an external file via a 'file' attribute, mapped to the
# asset role used for packaging layout and to the compiler dir that anchors them.
FILE_ELEMENTS = {
    "mesh": "mesh",
    "texture": "texture",
    "hfield": "hfield",
    "skin": "mesh",  # skins live with meshes
}

# Compiler attributes that set asset search directories.
DIR_ATTRS = ("meshdir", "texturedir", "assetdir")


def iter_includes(root: etree._Element):
    """Yield (element, file_value) for every <include file="..."> in document
    order."""
    for el in root.iter("include"):
        f = el.get("file")
        if f:
            yield el, f


def iter_compiler_dirs(root: etree._Element):
    """Yield (element, attr, value) for compiler dir attributes, document order."""
    for el in root.iter("compiler"):
        for attr in DIR_ATTRS:
            v = el.get(attr)
            if v is not None:
                yield el, attr, v


def iter_asset_files(root: etree._Element):
    """Yield (element, tag, role, file_value) for external asset file refs."""
    for tag, role in FILE_ELEMENTS.items():
        for el in root.iter(tag):
            f = el.get("file")
            if f:
                yield el, tag, role, f
