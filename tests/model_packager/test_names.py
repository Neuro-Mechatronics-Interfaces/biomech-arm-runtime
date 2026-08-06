"""Stable-name validation tests (no MuJoCo required)."""
import pytest

from model_packager import names
from model_packager.resolver import build_graph


def test_duplicate_name_detected(fixtures):
    g = build_graph(fixtures / "dupname" / "model.xml")
    report = names.audit(g)
    assert not report.ok
    dup_namespaces = {ns for ns, _nm, _files in report.duplicates}
    assert "body" in dup_namespaces


def test_unnamed_actuator_warns_not_fails(fixtures):
    g = build_graph(fixtures / "unnamed_ok" / "model.xml")
    report = names.audit(g)
    assert report.ok  # unnamed actuators are a warning by default
    assert report.unnamed_actuators == 1
    assert any("unnamed actuator" in w for w in report.warnings)


def test_unnamed_actuator_strict_fails(fixtures):
    g = build_graph(fixtures / "unnamed_ok" / "model.xml")
    report = names.audit(g, strict=True)
    assert not report.ok


def test_named_model_is_clean(fixtures):
    g = build_graph(fixtures / "simple" / "model.xml")
    report = names.audit(g)
    assert report.ok
    assert report.unnamed_actuators == 0
    assert report.warnings == []
