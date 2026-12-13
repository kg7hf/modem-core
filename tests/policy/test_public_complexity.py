# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
"""Regression checks for the public no-new-debt complexity policy."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import check_complexity as gate

KEY = ("modem/m110a/example.cpp", "modem::example( int count)")


def function(key=KEY, ccn=30):
    return {"path": key[0], "signature": key[1], "ccn": ccn}


def rows(*extra):
    return [function(key, 100) for key in gate.EXEMPTIONS] + list(extra)


class ComplexityPolicyTests(unittest.TestCase):
    def test_existing_debt_and_improvement_are_visible_but_allowed(self):
        for ccn in (26, 29, 30):
            self.assertEqual(gate.evaluate(rows(function(ccn=ccn)), {KEY: 30}), [])

    def test_new_and_worsened_functions_fail_independently(self):
        other = ("modem/m141/new.cpp", "new_function()")
        self.assertTrue(gate.evaluate(rows(function(ccn=31)), {KEY: 30}))
        # An improvement elsewhere cannot pay for new debt.
        self.assertTrue(gate.evaluate(rows(function(ccn=26), function(other, 26)), {KEY: 30}))
        self.assertEqual(gate.evaluate(rows(function(other, 25)), {}), [])

    def test_path_and_signature_are_both_part_of_identity(self):
        for other in (("modem/m141/example.cpp", KEY[1]), (KEY[0], "modem::example( float count)")):
            problems = gate.evaluate(rows(function(other)), {KEY: 30})
            self.assertEqual(len(problems), 2)  # New debt plus stale old identity.

    def test_retired_or_resolved_debt_requires_baseline_cleanup(self):
        self.assertTrue(gate.evaluate(rows(), {KEY: 30}))
        self.assertTrue(gate.evaluate(rows(function(ccn=25)), {KEY: 30}))

    def test_ambiguous_debt_or_exception_is_not_silently_matched(self):
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            gate.evaluate(rows(function(), function(ccn=2)), {KEY: 30})
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            gate.evaluate(rows(function(next(iter(gate.EXEMPTIONS)), 2)), {})
        # Lizard collides on some valid constrained low-complexity templates.
        self.assertEqual(gate.evaluate(rows(function(ccn=2), function(ccn=3)), {}), [])

    def test_missing_exception_or_empty_invalid_results_fail(self):
        for values in ([], [function()], rows(function(ccn=True)), rows(function(ccn=0))):
            with self.subTest(values=values), self.assertRaises(ValueError):
                gate.evaluate(values, {})

    def test_baseline_is_strict_and_rejects_duplicate_keys(self):
        data = {"schema": 1, "lizard": gate.VERSION, "threshold": 25,
                "deferred": [{"path": KEY[0], "signature": KEY[1], "max_ccn": 30}]}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "baseline.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            self.assertEqual(gate.load_baseline(path), {KEY: 30})
            for change in ({"threshold": 26}, {"schema": True}, {"lizard": "latest"},
                           {"deferred": {}}, {"deferred": data["deferred"] * 2}):
                path.write_text(json.dumps(dict(data, **change)), encoding="utf-8")
                with self.subTest(change=change), self.assertRaises(ValueError):
                    gate.load_baseline(path)
            path.write_text('{"schema":1,"schema":1}', encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "duplicate"):
                gate.load_baseline(path)
            path.write_text("not json", encoding="utf-8")
            with self.assertRaises(ValueError):
                gate.load_baseline(path)

    def test_unsafe_paths_and_invalid_limits_fail(self):
        for path in ("modem/../x.cpp", "/modem/x.cpp", "modem//x.cpp", "modem/x.cpp:stream", "modem\\x.cpp"):
            with self.subTest(path=path), self.assertRaises(ValueError):
                gate.identity({"path": path, "signature": "f()"})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "baseline.json"
            for limit in (25, True, "30", None):
                data = {"schema": 1, "lizard": gate.VERSION, "threshold": 25,
                        "deferred": [{"path": KEY[0], "signature": KEY[1], "max_ccn": limit}]}
                path.write_text(json.dumps(data), encoding="utf-8")
                with self.subTest(limit=limit), self.assertRaises(ValueError):
                    gate.load_baseline(path)

    def make_source(self, root):
        for name in ("common", "m110a", "m141", "api"):
            (root / "modem" / name).mkdir(parents=True)
        path = root / "modem/m110a/example.cpp"
        path.write_text("int f(int x) { return x; }", encoding="utf-8")
        return path

    def test_real_analyzer_finds_overloads_headers_and_ignores_new_forgiveness(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = self.make_source(root)
            body = "int f(int x) { // #lizard forgive\n" + "if (x) ++x; " * 25 + "return x; }"
            path.write_text(body + "\nint f(float x) { return 0; }", encoding="utf-8")
            (path.parent / "more.hpp").write_text("inline int header() { return 1; }", encoding="utf-8")
            count, values = gate.analyze(root)
            self.assertEqual(count, 2)
            self.assertEqual(len(values), 3)
            self.assertEqual(len({gate.identity(value) for value in values}), 3)
            self.assertEqual(max(value["ccn"] for value in values), 26)

    def test_analyzer_version_missing_tree_empty_tree_and_read_errors_fail(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaisesRegex(ValueError, "missing"):
                gate.analyze(root)
            path = self.make_source(root)
            with patch.object(gate.importlib.metadata, "version", return_value="1.23.0"), self.assertRaisesRegex(ValueError, "require lizard"):
                gate.analyze(root)
            path.write_bytes(b"\xff")
            with self.assertRaises(UnicodeError):
                gate.analyze(root)
            path.unlink()
            with self.assertRaisesRegex(ValueError, "no source"):
                gate.analyze(root)

    def test_swallowed_parser_diagnostic_is_an_error(self):
        import lizard
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.make_source(root)
            def partial(*unused):
                print("parser failed", file=sys.stderr)
                return None
            with patch.object(lizard.analyze_file, "analyze_source_code", side_effect=partial), self.assertRaisesRegex(ValueError, "diagnostic"):
                gate.analyze(root)

    def test_cli_missing_baseline_and_analyzer_failure_return_error(self):
        with tempfile.TemporaryDirectory() as directory, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(gate.main(["--root", directory]), 2)
            with patch.object(gate, "load_baseline", return_value={}), patch.object(gate, "analyze", side_effect=OSError("unreadable")):
                self.assertEqual(gate.main(["--root", directory]), 2)


if __name__ == "__main__":
    unittest.main()
