#!/usr/bin/env python3
"""Verify 100% coverage of GeometryGraph public create*/modify* methods in tests/geometry_dag_tests.cpp."""

from __future__ import annotations

import re
import sys
from pathlib import Path


def strip_comments(source: str) -> str:
    source = re.sub(r"/\*.*?\*/", "", source, flags=re.S)
    source = re.sub(r"//[^\n]*", "", source)
    return source


def main() -> int:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
    header_path = root / "src" / "stucanvas.geometry.cppm"
    test_path = root / "tests" / "geometry_dag_tests.cpp"

    header_src = strip_comments(header_path.read_text(encoding="utf-8"))
    test_src = strip_comments(test_path.read_text(encoding="utf-8"))

    cls_match = re.search(r"class\s+GeoArtDag\s*\{(.*?)\n\s*private\s*:", header_src, re.S)
    if not cls_match:
        print("ERROR: Could not locate public section of class GeoArtDag", file=sys.stderr)
        return 2

    cls_body = cls_match.group(1)

    # Count both total overloads and unique method names
    create_decls = re.findall(r"\b(create[A-Z]\w*)\s*\(", cls_body)
    modify_decls = re.findall(r"\b(modify[A-Z]\w*)\s*\(", cls_body)

    declared_creates = sorted(set(create_decls))
    declared_modifies = sorted(set(modify_decls))

    called_creates = set(re.findall(r"\.\s*(create[A-Z]\w*)\s*\(", test_src))
    called_modifies = set(re.findall(r"\.\s*(modify[A-Z]\w*)\s*\(", test_src))

    missing_creates = sorted(set(declared_creates) - called_creates)
    missing_modifies = sorted(set(declared_modifies) - called_modifies)

    print(
        f"GeometryGraph API scan: create* {len(called_creates & set(declared_creates))}/{len(declared_creates)} "
        f"(overloads={len(create_decls)}), "
        f"modify* {len(called_modifies & set(declared_modifies))}/{len(declared_modifies)} "
        f"(overloads={len(modify_decls)})"
    )

    if missing_creates or missing_modifies:
        if missing_creates:
            print(f"MISSING create* methods in tests/geometry_dag_tests.cpp: {missing_creates}", file=sys.stderr)
        if missing_modifies:
            print(f"MISSING modify* methods in tests/geometry_dag_tests.cpp: {missing_modifies}", file=sys.stderr)
        return 1

    if len(called_creates & set(declared_creates)) != len(declared_creates):
        return 1
    if len(called_modifies & set(declared_modifies)) != len(declared_modifies):
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
