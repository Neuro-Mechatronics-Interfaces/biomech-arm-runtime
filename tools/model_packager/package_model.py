#!/usr/bin/env python3
"""Launcher for the model_packager package.

Run either:
    python tools/model_packager/package_model.py --entry <xml> --output <dir>
or, as a module:
    python -m model_packager --entry <xml> --output <dir>   (with tools/model_packager on sys.path)

See docs/model_packaging.md for the full workflow and the myoElbow -> myoArm
progression.
"""
import os
import sys

# Ensure the package directory is importable when run as a script.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from model_packager.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
