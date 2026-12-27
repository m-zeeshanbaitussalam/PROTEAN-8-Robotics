import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


class TestProtean8Hygiene(unittest.TestCase):
    def test_no_old_branding_in_source(self):
        exts = {".hpp", ".cpp", ".py", ".md", ".txt", ".h", ".sh", ".html"}
        for p in ROOT.rglob("*"):
            if not p.is_file() or "versions" in p.parts or p.resolve() == Path(__file__).resolve():
                continue
            if p.suffix.lower() in exts or p.name == "CMakeLists.txt":
                txt = p.read_text(encoding="utf-8", errors="replace")
                self.assertNotIn("ignius", txt.lower(), f"Branding left in {p.relative_to(ROOT)}")

    def test_python_files_parse(self):
        for p in (ROOT / "host").rglob("*.py"):
            ast.parse(p.read_text(encoding="utf-8"), filename=str(p))

    def test_viewer_assets_present(self):
        self.assertTrue((ROOT / "docs" / "index.html").is_file())
        self.assertTrue((ROOT / "docs" / "guide.html").is_file())
        self.assertTrue((ROOT / "docs" / "motion.json").is_file())
        meshes = list((ROOT / "docs" / "meshes").glob("*.json"))
        self.assertGreaterEqual(len(meshes), 10)


if __name__ == "__main__":
    unittest.main()
