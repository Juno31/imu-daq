"""The heading bar closes with one click on its x (static/headingbar.js; user, 2026-12-08: "I have to click three times
to close popup"). K1-K12 in tests/heading_bar_check.mjs run when Node is installed; H1-H2 check the page uses it."""
import os
import re
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "..", "static")


def read(name):
    with open(os.path.join(STATIC, name), encoding="utf-8") as f:
        return f.read()


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_heading_bar_closes_with_one_click():
    r = subprocess.run(["node", os.path.join(HERE, "heading_bar_check.mjs")], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
    assert r.stdout.count("PASS") == 12


def test_h1_page_loads_headingbar_before_app():
    html = read("index.html")
    assert html.index("/static/headingbar.js") < html.index("/static/app.js")


def test_h2_app_asks_headingbar_and_keeps_no_own_rule():
    js = read("app.js")
    assert "HeadingBar.create()" in js and "HB.visible(hbCond" in js and "HB.close(hbCond" in js
    assert not re.search(r"\bhbKey\b|\bhbClosed\b", js)          # the old per-title rule is gone
