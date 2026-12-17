"""Offline checks for the CGCS English Qt Linguist catalog, with no Qt dependency."""
from collections import Counter
from pathlib import Path
import ast
import re
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
PARAMETERS = re.compile(r"%L?[1-9]\d?|%n")
LITERAL = re.compile(r'QCoreApplication::translate\(\s*"CGCS"\s*,\s*((?:"(?:\\.|[^"\\])*"\s*)+)\)')
FILTER = re.compile(r"\(\*[^()]*\)")


class TranslationCatalogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        catalog = ET.parse(ROOT / "translations/cgcs_en.ts")
        cls.messages = {}
        for context in catalog.iter("context"):
            if context.findtext("name") != "CGCS":
                continue
            for message in context.findall("message"):
                key = message.findtext("source")
                if key in cls.messages:
                    raise ValueError(f"Duplicate CGCS source: {key!r}")
                tr = message.find("translation")
                cls.messages[key] = tr.text if tr is not None and not tr.get("type") else None

    def test_strings(self):
        self.assertTrue(self.messages)
        for key, text in self.messages.items():
            with self.subTest(source=key):
                self.assertTrue(text and text.strip())
                self.assertNotRegex(text, r"[\u3400-\u9fff]")
                self.assertEqual(Counter(PARAMETERS.findall(key)), Counter(PARAMETERS.findall(text)))
                if "(*." in key:
                    self.assertEqual(FILTER.findall(key), FILTER.findall(text))
                    self.assertEqual(key.count(";;"), text.count(";;"))

    def test_all_literal_calls_have_an_entry(self):
        missing = []
        for path in (ROOT / "src").rglob("*"):
            if path.suffix not in {".cpp", ".h"}:
                continue
            for match in LITERAL.finditer(path.read_text(encoding="utf-8-sig")):
                source = ast.literal_eval("(" + match[1] + ")")
                if source not in self.messages:
                    missing.append((str(path.relative_to(ROOT)), source))
        self.assertEqual(missing, [])


if __name__ == "__main__":
    unittest.main()
