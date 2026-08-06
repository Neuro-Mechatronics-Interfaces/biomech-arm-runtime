"""Scene-block injection (extrinsic forces / resting surfaces, Feature A).

inject_scene() edits the entry MJCF's <worldbody> to add a static floor, mocap
primitive bodies (kinematic anchors) and free-joint dynamic props. No MuJoCo is
needed: we parse a minimal model with lxml and assert on the resulting tree. The
compiled scene.mocap / scene.dynamic_bodies manifest lists are produced later by
the native probe, not here.
"""
import pytest
from lxml import etree

from model_packager import scene
from model_packager.resolver import PackagerError


def _model():
    return etree.fromstring("<mujoco><worldbody/></mujoco>")


def test_empty_scene_is_noop():
    root = _model()
    summary = scene.inject_scene(root, {})
    assert summary == {"floor": False, "mocap": 0, "dynamic": 0}
    assert root.find("worldbody/body") is None


def test_floor_mocap_and_prop_injected():
    root = _model()
    spec = {
        "floor": {"size": [0, 0, 0.05]},
        "mocap_primitives": [
            {"name": "rest_surface", "type": "box", "size": [0.25, 0.2, 0.02],
             "pos": [0.3, 0, 0.7]},
        ],
        "dynamic_props": [
            {"name": "ball", "type": "sphere", "size": [0.03], "pos": [0.3, 0, 1.0],
             "mass": 0.1},
        ],
    }
    summary = scene.inject_scene(root, spec)
    assert summary == {"floor": True, "mocap": 1, "dynamic": 1}

    wb = root.find("worldbody")
    floor = wb.find("geom[@name='scene_floor']")
    assert floor is not None and floor.get("type") == "plane"

    mocap = wb.find("body[@name='rest_surface']")
    assert mocap.get("mocap") == "true"
    g = mocap.find("geom")
    assert g.get("type") == "box"
    # Scene primitives collide with the arm but not each other by default.
    assert g.get("contype") == "2" and g.get("conaffinity") == "1"

    prop = wb.find("body[@name='ball']")
    assert prop.get("mocap") is None
    assert prop.find("freejoint") is not None
    assert prop.find("geom").get("mass") == "0.1"


def test_bad_primitive_type_rejected():
    with pytest.raises(PackagerError):
        scene.inject_scene(_model(), {"mocap_primitives": [{"name": "x", "type": "torus"}]})


def test_missing_name_rejected():
    with pytest.raises(PackagerError):
        scene.inject_scene(_model(), {"mocap_primitives": [{"type": "box"}]})


def test_duplicate_name_rejected():
    spec = {"mocap_primitives": [{"name": "dup", "type": "box"}, {"name": "dup", "type": "sphere"}]}
    with pytest.raises(PackagerError):
        scene.inject_scene(_model(), spec)
