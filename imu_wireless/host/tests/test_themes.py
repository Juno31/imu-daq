"""Colour themes (Settings > Appearance): the generated files match themes.json, every palette passes the colour checks,
every palette defines the same tokens, and each page applies the saved theme before its stylesheets load.

    python -m unittest discover -s host/tests -v        (from imu_wireless/)
"""
import importlib.util
import json
import re
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools" / "themes"
STATIC = ROOT / "host" / "static"
THEMES = json.loads((TOOLS / "themes.json").read_text(encoding="utf-8"))
PALETTE_TOKENS = ("bg", "surface", "surface-2", "border", "border-strong", "text", "text-2", "text-3", "accent",
                  "accent-soft", "on-accent", "ok", "ok-soft", "warn", "warn-soft", "bad", "bad-soft", "idle",
                  "roll", "pitch", "yaw")


class ThemeTests(unittest.TestCase):
    def test_generated_files_up_to_date(self):
        r = subprocess.run([sys.executable, str(TOOLS / "gen_themes.py"), "--check"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    @unittest.skipIf(importlib.util.find_spec("numpy") is None, "numpy not installed")
    def test_every_palette_passes_colour_checks(self):
        r = subprocess.run([sys.executable, str(TOOLS / "validate.py")], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("HARD FAILS: 0", r.stdout)

    def test_every_palette_defines_every_token(self):
        for key, th in THEMES.items():
            for mode in ("light", "dark"):
                missing = [t for t in PALETTE_TOKENS if t not in th[mode]]
                self.assertEqual(missing, [], f"{key}/{mode}")
                for t, v in th[mode].items():
                    self.assertRegex(v, r"^#[0-9a-f]{6}$", f"{key}/{mode} --{t}")

    def test_tokens_only_defined_in_themes_css(self):
        for css in STATIC.glob("*.css"):
            if css.name == "themes.css":
                continue
            src = css.read_text(encoding="utf-8")
            for t in PALETTE_TOKENS:
                self.assertNotRegex(src, r"--%s\s*:" % re.escape(t), f"{css.name} redefines --{t}")

    def test_default_is_graphite_sidlab_dark(self):
        js = (STATIC / "theme.js").read_text(encoding="utf-8")
        pal = json.loads(re.search(r"const PALETTES = (\[.*?\]); //", js).group(1))
        self.assertEqual(pal[0]["key"], "e")
        self.assertEqual(THEMES["e"]["name"], "Graphite + SIDLAB orange")
        self.assertIn('DEFAULT = PALETTES[0].key', js)
        self.assertIn('DEFAULT_MODE = "dark"', js)

    def test_pages_apply_theme_before_styles(self):
        for page in ("index.html", "review.html", "spine.html"):
            head = (STATIC / page).read_text(encoding="utf-8").split("</head>")[0]
            js, themes, app = (head.find('src="/static/theme.js"'), head.find('href="/static/themes.css"'),
                               head.find('href="/static/app.css"'))
            self.assertTrue(-1 < js < themes < app, page)
            self.assertNotRegex(head[:js], r"<link rel=\"stylesheet\"", page)


if __name__ == "__main__":
    unittest.main()
