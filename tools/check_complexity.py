# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
"""Keep deferred complexity visible and reject new or worsened public functions."""
import argparse
from collections import Counter
from contextlib import redirect_stderr
import importlib.metadata
import io
import json
import os
from pathlib import Path
import sys

VERSION = "1.24.0"
THRESHOLD = 25
# These three host-only exceptions already exist in the accepted public source.
EXEMPTIONS = {
    ("modem/common/cir_equalizer.cpp", "modem::common::cir_mmse_dfe_solve( std :: span<const IQSample> cir , const CirMmseGeometry & geometry , float noise_variance_effective , CirSolveScratchT<Capacity> & scratch , std :: span<IQSample> feedforward , std :: span<IQSample> feedback)"),
    ("modem/m110a/receiver.cpp", "modem::m110a::BodyAdaptiveReceiver::equalize_block_cir( IQSampleSpan received_half_symbols , const BodyBlockPlan & plan , MutableIQSampleSpan equalized_symbols)"),
    ("modem/m110a/receiver.cpp", "modem::m110a::BodyAdaptiveReceiver::equalize_block_supervised_cir( IQSampleSpan received_half_symbols , const BodyBlockPlan & plan , BitSpan reference_tribits , MutableIQSampleSpan equalized_symbols)"),
}


def identity(row):
    """Use a relative file plus Lizard's full signature, never a line number."""
    if not isinstance(row, dict) or not isinstance(row.get("path"), str) or not isinstance(row.get("signature"), str):
        raise ValueError("invalid function identity")
    path, signature = row["path"], row["signature"]
    parts = path.split("/")
    if (not path.startswith("modem/") or "\\" in path or ":" in path
            or any(part in ("", ".", "..") for part in parts)
            or not signature.strip() or any(ord(c) < 32 for c in path + signature)):
        raise ValueError("invalid function path or signature")
    return path, signature


def load_baseline(path):
    """Read the reviewed debt list; malformed or duplicate entries are errors."""
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("duplicate JSON key")
            result[key] = value
        return result
    data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=unique)
    if (not isinstance(data, dict) or set(data) != {"schema", "lizard", "threshold", "deferred"}
            or type(data["schema"]) is not int or data["schema"] != 1
            or data["lizard"] != VERSION or type(data["threshold"]) is not int
            or data["threshold"] != THRESHOLD or not isinstance(data["deferred"], list)):
        raise ValueError("invalid baseline schema, analyzer version or threshold")
    baseline = {}
    for row in data["deferred"]:
        key = identity(row)
        if (set(row) != {"path", "signature", "max_ccn"} or key in baseline or key in EXEMPTIONS
                or type(row["max_ccn"]) is not int or row["max_ccn"] <= THRESHOLD):
            raise ValueError("invalid or duplicate deferred function")
        baseline[key] = row["max_ccn"]
    return baseline


def analyze(root):
    """Read every C-like source under modem; analyzer diagnostics fail closed."""
    if importlib.metadata.version("lizard") != VERSION:
        raise ValueError("require lizard==" + VERSION)
    import lizard
    from lizard_languages.clike import CLikeReader
    source = root / "modem"
    if source.is_symlink():
        raise ValueError("linked source is unsupported")
    for name in ("common", "m110a", "m141", "api"):
        if not (source / name).is_dir():
            raise ValueError("missing public source directory: " + name)
    rows, files = [], 0
    def failed_walk(error):
        raise error
    for directory, directories, names in os.walk(source, onerror=failed_walk):
        for name in directories + names:
            if (Path(directory) / name).is_symlink():
                raise ValueError("linked source is unsupported")
        for name in sorted(names):
            path = Path(directory) / name
            if path.suffix.lower().lstrip(".") not in CLikeReader.ext:
                continue
            text = path.read_text(encoding="utf-8")
            diagnostic = io.StringIO()
            # Ignore annotation-based suppression: only EXEMPTIONS can waive a function.
            with redirect_stderr(diagnostic):
                info = lizard.analyze_file.analyze_source_code(str(path), text.replace("#lizard", "#disabled-lizard"))
            if diagnostic.getvalue():
                raise ValueError("analyzer diagnostic for " + path.relative_to(root).as_posix())
            files += 1
            for function in info.function_list:
                rows.append({"path": path.relative_to(root).as_posix(), "signature": function.long_name,
                             "ccn": function.cyclomatic_complexity})
    if not files or not rows:
        raise ValueError("no source functions analyzed")
    return files, rows


def evaluate(rows, baseline):
    """Return violations without permitting one improvement to offset another regression."""
    if not rows:
        raise ValueError("empty analyzer results")
    counts = Counter(identity(row) for row in rows)
    problems, observed = [], set()
    for row in rows:
        key = identity(row)
        ccn = row.get("ccn")
        if type(ccn) is not int or ccn < 1:
            raise ValueError("invalid analyzer complexity")
        if counts[key] != 1 and (ccn > THRESHOLD or key in baseline or key in EXEMPTIONS):
            raise ValueError("ambiguous function identity: " + repr(key))
        if key in EXEMPTIONS:
            continue
        observed.add(key)
        limit = baseline.get(key, THRESHOLD)
        if ccn > limit:
            problems.append(f"{key[0]}: {key[1]}: CCN {ccn} exceeds {limit}")
        if key in baseline and ccn <= THRESHOLD:
            problems.append(f"{key[0]}: {key[1]}: remove resolved baseline entry (CCN {ccn})")
    for key in baseline.keys() - observed:
        problems.append(f"{key[0]}: {key[1]}: baseline function missing; review its removal or new signature")
    if not EXEMPTIONS.issubset(counts):
        raise ValueError("accepted exception identity missing; review exception inventory")
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--baseline", type=Path)
    args = parser.parse_args(argv)
    try:
        baseline = load_baseline(args.baseline or args.root / "tools/complexity-baseline.json")
        files, rows = analyze(args.root)
        problems = evaluate(rows, baseline)
        print(f"Complexity: {files} files, {len(rows)} functions, threshold {THRESHOLD}, "
              f"{len(baseline)} deferred functions, {len(EXEMPTIONS)} existing exceptions")
        for row in rows:
            key = identity(row)
            if key in baseline:
                print(f"DEFERRED {key[0]}: {key[1]}: CCN {row['ccn']} / {baseline[key]}")
        for problem in problems:
            print("FAIL " + problem)
        return 1 if problems else 0
    except (OSError, ValueError, TypeError, AttributeError, IndexError, RecursionError,
            importlib.metadata.PackageNotFoundError) as error:
        print("Complexity input/analyzer error: " + str(error), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
