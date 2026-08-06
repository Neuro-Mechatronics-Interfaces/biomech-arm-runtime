"""Unit tests for the dependency resolver (no MuJoCo required)."""
import pytest

from model_packager.resolver import (IncludeCycle, MissingDependency, PathTraversal,
                                      build_graph)


def _by_role(graph, role):
    return [n for n in graph.sorted_nodes() if n.role == role]


def test_simple_no_deps(fixtures):
    g = build_graph(fixtures / "simple" / "model.xml")
    assert len(_by_role(g, "entry")) == 1
    assert _by_role(g, "include") == []
    assert _by_role(g, "mesh") == []
    entry = _by_role(g, "entry")[0]
    assert entry.packaged_rel == "model.xml"


def test_recursive_and_nested_includes(fixtures):
    g = build_graph(fixtures / "includes" / "main.xml")
    includes = _by_role(g, "include")
    names = sorted(n.abs.name for n in includes)
    assert names == ["child.xml", "defaults.xml"]
    # Nested include resolved relative to the including file, not the entry.
    child = next(n for n in includes if n.abs.name == "child.xml")
    assert child.packaged_rel == "includes/parts/nested/child.xml"
    assert child.referenced_by  # tracked


def test_meshdir_resolution(fixtures):
    g = build_graph(fixtures / "assets" / "model.xml")
    assert g.effective_meshdir == "meshes"
    meshes = _by_role(g, "mesh")
    assert len(meshes) == 1
    assert meshes[0].abs.name == "tet.obj"
    # role dir ("meshes") + source-relative path ("meshes/tet.obj"); the doubled
    # "meshes" reflects the fixture's own meshes/ subdir, preserved for audit.
    assert meshes[0].packaged_rel == "meshes/meshes/tet.obj"


def test_meshdir_and_texturedir(fixtures):
    g = build_graph(fixtures / "dirs" / "model.xml")
    assert g.effective_meshdir == "m"
    assert g.effective_texturedir == "t"
    assert len(_by_role(g, "mesh")) == 1
    assert len(_by_role(g, "texture")) == 1


def test_duplicate_basename_from_different_dirs(fixtures):
    g = build_graph(fixtures / "dupbasename" / "main.xml")
    includes = _by_role(g, "include")
    # Two different files, same basename, distinct packaged paths (no collision).
    packaged = sorted(n.packaged_rel for n in includes)
    assert packaged == ["includes/a/part.xml", "includes/b/part.xml"]


def test_missing_include(fixtures):
    with pytest.raises(MissingDependency):
        build_graph(fixtures / "missing_include" / "main.xml")


def test_missing_asset(fixtures):
    with pytest.raises(MissingDependency):
        build_graph(fixtures / "missing_asset" / "model.xml")


def test_include_cycle(fixtures):
    with pytest.raises(IncludeCycle):
        build_graph(fixtures / "cycle" / "a.xml")


def test_path_traversal_rejected(fixtures):
    with pytest.raises(PathTraversal):
        build_graph(fixtures / "traversal" / "main.xml",
                    source_root=fixtures / "traversal")


def test_windows_style_separator(tmp_path):
    # An include authored with backslashes must resolve correctly.
    (tmp_path / "parts").mkdir()
    (tmp_path / "parts" / "child.xml").write_text(
        '<mujoco><body name="c"><geom name="g" type="sphere" size="0.05"/></body></mujoco>')
    (tmp_path / "main.xml").write_text(
        '<mujoco model="w"><worldbody><include file="parts\\child.xml"/></worldbody></mujoco>')
    g = build_graph(tmp_path / "main.xml")
    inc = [n for n in g.sorted_nodes() if n.role == "include"]
    assert len(inc) == 1
    assert inc[0].abs.name == "child.xml"


def test_deterministic_packaged_paths(fixtures):
    g1 = build_graph(fixtures / "includes" / "main.xml")
    g2 = build_graph(fixtures / "includes" / "main.xml")
    p1 = [n.packaged_rel for n in g1.sorted_nodes()]
    p2 = [n.packaged_rel for n in g2.sorted_nodes()]
    assert p1 == p2
