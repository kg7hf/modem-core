# Copyright (C) 2026 Paul R. Decker (KG7HF)
# SPDX-License-Identifier: GPL-3.0-or-later
"""Package the reviewed CW files locally; never uploads or alters a fixture."""
import argparse
import hashlib
import json
import re
from pathlib import Path
import zipfile


def package(source: Path, record_path: Path, output: Path) -> None:
    """Check every reviewed file and write one deterministic, exclusive ZIP."""
    record = json.loads(record_path.read_text(encoding="utf-8"))
    root = record["root"]
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]*", root):
        raise ValueError("Invalid package root")
    members = {}
    for item in record["files"]:
        name = item["path"]
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]*", name) or name in members:
            raise ValueError("Invalid or duplicate package member")
        path = source / name
        if path.is_symlink() or not path.is_file() or path.stat().st_size != item["bytes"]:
            raise ValueError("Missing or wrong-sized reference: " + name)
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != item["sha256"]:
            raise ValueError("Reference hash mismatch: " + name)
        members[name] = data
    index = "".join(f"{hashlib.sha256(members[name]).hexdigest()}  {name}\n"
                    for name in sorted(members)).encode()
    if hashlib.sha256(index).hexdigest() != record["index_sha256"]:
        raise ValueError("Index hash mismatch")
    members["INDEX.sha256"] = index
    with zipfile.ZipFile(output, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for name, data in members.items():
            entry = zipfile.ZipInfo(root + "/" + name, date_time=(2026, 1, 1, 0, 0, 0))
            entry.compress_type = zipfile.ZIP_DEFLATED
            entry.external_attr = 0o600 << 16
            entry.create_system = 0
            archive.writestr(entry, data)
    data = output.read_bytes()
    if len(data) != record["archive_bytes"] or hashlib.sha256(data).hexdigest() != record["archive_sha256"]:
        raise ValueError("Archive differs from the reviewed pack; do not publish it")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--record", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    package(args.input, args.record, args.output)


if __name__ == "__main__":
    main()
