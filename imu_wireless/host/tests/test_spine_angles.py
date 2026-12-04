"""Runs the synthetic spine-angle checks (tests/spine_angles_check.mjs) when Node is installed."""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_spine_angles_synthetic():
    r = subprocess.run(["node", os.path.join(HERE, "spine_angles_check.mjs")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
