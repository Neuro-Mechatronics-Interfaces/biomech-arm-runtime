"""Pytest setup for the model_packager tests.

Puts tools/model_packager on sys.path (so `import model_packager` works without
installation) and exposes the fixtures dir plus a probe locator used to skip
MuJoCo-backed integration tests when the native validator is not built.
"""
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
PKG_DIR = REPO_ROOT / "tools" / "model_packager"
FIXTURES = Path(__file__).resolve().parent / "fixtures"

sys.path.insert(0, str(PKG_DIR))


@pytest.fixture(scope="session")
def fixtures() -> Path:
    return FIXTURES


@pytest.fixture(scope="session")
def probe_path():
    """Path to model_probe.exe, or None if it has not been built."""
    from model_packager.validate import find_probe, ValidationError
    try:
        return find_probe()
    except ValidationError:
        return None


@pytest.fixture(scope="session")
def require_probe(probe_path):
    if probe_path is None:
        pytest.skip("model_probe not built; build windows-prebuilt-release-msvc first")
    return probe_path
