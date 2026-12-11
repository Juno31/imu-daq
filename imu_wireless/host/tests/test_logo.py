"""SIDLAB logo of the top bar: the SVG files in static/img match tools/logo (gen_logo.py + params.json), and both
pages draw the logo from that file.

    python -m unittest host.tests.test_logo        (from the top folder)
"""
import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STATIC = ROOT / "host" / "static"


def _gen():
    spec = importlib.util.spec_from_file_location("gen_logo", ROOT / "tools" / "logo" / "gen_logo.py")
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


class LogoTests(unittest.TestCase):
    def test_generated_files_up_to_date(self):
        gen = _gen()
        for name, text in gen.outputs(gen.load()).items():
            have = (STATIC / "img" / name).read_text(encoding="utf-8").replace("\r\n", "\n")
            self.assertEqual(have, text, f"{name} is stale: run python tools/logo/gen_logo.py")

    def test_themed_file_takes_the_page_colour(self):
        svg = (STATIC / "img" / "sidlab_logo.svg").read_text(encoding="utf-8")
        self.assertIn('<g id="logo">', svg)
        self.assertIn('id="tagline" fill="currentColor"', svg)      # the GUI's text colour, light or dark
        self.assertIn('id="wordmark" fill="#fe6905"', svg)          # the logo's own orange in every theme
        self.assertNotIn("<image", svg)                             # a drawing, not an embedded picture

    def test_pages_use_the_logo(self):
        for page in ("index.html", "review.html"):
            html = (STATIC / page).read_text(encoding="utf-8")
            self.assertIn('<use href="/static/img/sidlab_logo.svg#logo"/>', html, page)


if __name__ == "__main__":
    unittest.main()
