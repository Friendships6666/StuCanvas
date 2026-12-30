#!/usr/bin/env python3
"""Merge C++26 compiler-reflected API metadata (api/api.generated.json) with human
descriptions (api/api.descriptions.json) into api/api.json, enrich default values
and enum literals from compiler-reported source locations, and build the automatic
type-conversion graph."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
from collections import defaultdict
from pathlib import Path

STUCANVAS_TYPE_RE = re.compile(r"\bstucanvas::(?:\w+::)*(\w+)\b")
WRAPPER_SKIP = {"std", "vector", "span", "optional", "variant", "array", "function", "shared_ptr", "unique_ptr"}


def _read_lines(root: Path, cache: dict[str, list[str]], rel_file: str) -> list[str]:
    if rel_file not in cache:
        path = root / rel_file
        cache[rel_file] = path.read_text(encoding="utf-8").splitlines() if path.is_file() else []
    return cache[rel_file]


def _extract_decl_snippet(lines: list[str], line_no: int, max_lines: int = 16, allow_paren_braces: bool = False) -> str:
    if line_no < 1 or line_no > len(lines):
        return ""
    acc = []
    par_depth = 0
    seen_paren = False
    for idx in range(line_no - 1, min(len(lines), line_no - 1 + max_lines)):
        text = re.sub(r"//[^\n]*", "", lines[idx]).strip()
        if not text:
            continue
        acc.append(text)
        for ch in text:
            if ch == "(":
                par_depth += 1
                seen_paren = True
            elif ch == ")" and par_depth > 0:
                par_depth -= 1
            elif ch == ";" and par_depth == 0:
                return " ".join(acc)
            elif ch == "{" and (not allow_paren_braces or (seen_paren and par_depth == 0)):
                return " ".join(acc)
    return " ".join(acc)


def _enrich_enum_values(root: Path, cache: dict[str, list[str]], enum_obj: dict) -> list[str]:
    """Read exact `Name = Value` spellings from the compiler-reported enum source location."""
    src = enum_obj.get("source", {})
    lines = _read_lines(root, cache, src.get("file", ""))
    line_no = int(src.get("line", 0))
    if line_no < 1 or line_no > len(lines):
        return list(enum_obj.get("values", []))
    # Collect enum body from `{` to `}`
    buf = []
    started = False
    for idx in range(line_no - 1, min(len(lines), line_no + 120)):
        cleaned = re.sub(r"//[^\n]*", "", lines[idx])
        if "{" in cleaned:
            started = True
        if started:
            buf.append(cleaned)
            if "}" in cleaned:
                break
    joined = " ".join(buf)
    m = re.search(r"\{(.*)\}", joined)
    if not m:
        return list(enum_obj.get("values", []))
    raw_items = [x.strip() for x in m.group(1).split(",") if x.strip()]
    val_map: dict[str, str] = {}
    for item in raw_items:
        ident = item.split("=", 1)[0].strip()
        val_map[ident] = " ".join(item.split())
    return [val_map.get(v, v) for v in enum_obj.get("values", [])]


def _enrich_field_signature(root: Path, cache: dict[str, list[str]], field_obj: dict) -> str:
    src = field_obj.get("source", {})
    lines = _read_lines(root, cache, src.get("file", ""))
    line_no = int(src.get("line", 0))
    fallback = f"{field_obj['type']} {field_obj['name']};"
    if line_no < 1 or line_no > len(lines):
        return fallback
    snippet = _extract_decl_snippet(lines, line_no, max_lines=4)
    # Match the field declaration ending in `;`
    semi = snippet.find(";")
    if semi != -1:
        candidate = snippet[: semi + 1].strip()
        if re.search(rf"\b{re.escape(field_obj['name'])}\b", candidate):
            return candidate
    return fallback


def _enrich_function_defaults(root: Path, cache: dict[str, list[str]], fn_obj: dict) -> tuple[str, list[dict]]:
    """Enrich parameter default expressions from compiler-reported source location (no guessing)."""
    params = [dict(p) for p in fn_obj.get("parameters", [])]
    has_any_default = any(p.get("has_default") for p in params)
    sig = fn_obj["signature"]
    if not has_any_default:
        return sig, params

    src = fn_obj.get("source", {})
    lines = _read_lines(root, cache, src.get("file", ""))
    line_no = int(src.get("line", 0))
    if line_no < 1 or line_no > len(lines):
        return sig, params

    snippet = _extract_decl_snippet(lines, line_no, max_lines=16, allow_paren_braces=True)
    # Find parameter list inside first balanced `(...)` after function name
    name_pos = snippet.find(fn_obj["name"])
    if name_pos == -1:
        return sig, params
    lparen = snippet.find("(", name_pos)
    if lparen == -1:
        return sig, params
    depth = 0
    rparen = -1
    for idx in range(lparen, len(snippet)):
        ch = snippet[idx]
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth == 0:
                rparen = idx
                break
    if rparen == -1:
        return sig, params

    # Split top-level comma-separated parameters
    raw_params = []
    cur = []
    ang = par = brc = 0
    for ch in snippet[lparen + 1 : rparen]:
        if ch == "<":
            ang += 1
        elif ch == ">" and ang > 0:
            ang -= 1
        elif ch == "(":
            par += 1
        elif ch == ")" and par > 0:
            par -= 1
        elif ch == "{":
            brc += 1
        elif ch == "}" and brc > 0:
            brc -= 1
        elif ch == "," and ang == 0 and par == 0 and brc == 0:
            raw_params.append("".join(cur).strip())
            cur = []
            continue
        cur.append(ch)
    if cur:
        raw_params.append("".join(cur).strip())

    # Skip explicit object parameter (`this ...`) if present
    if fn_obj.get("fbip") and raw_params and raw_params[0].startswith("this "):
        raw_params = raw_params[1:]

    if len(raw_params) == len(params):
        for p, raw_p in zip(params, raw_params):
            if p.get("has_default") and "=" in raw_p:
                default_expr = raw_p.split("=", 1)[1].strip()
                p["default"] = default_expr

        # Rebuild clean signature with exact default expressions
        parts = []
        if fn_obj.get("fbip"):
            recv = fn_obj.get("receiver", {})
            parts.append(f"this {recv.get('type', fn_obj.get('owner_qualified', ''))} self")
        for p in params:
            piece = p["type"]
            if p.get("name"):
                piece += " " + p["name"]
            if p.get("has_default"):
                piece += " = " + p.get("default", "...")
            parts.append(piece)
        prefix = "static " if fn_obj.get("static") else ""
        suffix = " const" if fn_obj.get("const") else ""
        sig = f"{prefix}{fn_obj['return_type']} {fn_obj['name']}({', '.join(parts)}){suffix};"

    return sig, params


def _extract_primary_stucanvas_type(type_str: str, known_types: set[str]) -> str | None:
    """Extract the primary StuCanvas type name from a C++ type string (e.g. `const Mesh3d&` -> `Mesh3d`)."""
    matches = STUCANVAS_TYPE_RE.findall(type_str)
    for m in matches:
        if m in known_types and m not in WRAPPER_SKIP:
            return m
    return None


def build_type_conversions(generated: dict) -> list[dict]:
    """Automatically derive the type conversion graph from compiler-reflected signatures."""
    known_types = {t["name"] for t in generated.get("types", [])}
    edges: list[dict] = []
    seen: set[tuple[str, str, str]] = set()

    for fn in generated.get("functions", []):
        owner = fn.get("owner", "")
        ret_type = _extract_primary_stucanvas_type(fn.get("return_type", ""), known_types)
        if not ret_type:
            continue
        params = fn.get("parameters", [])

        # 1. Member method conversion: owner -> ret_type (e.g. Mesh3d::toVolume -> Volume3d)
        if owner and not fn.get("static") and owner in known_types and ret_type != owner:
            key = (owner, ret_type, fn["qualified"])
            if key not in seen:
                seen.add(key)
                edges.append({
                    "from": owner,
                    "to": ret_type,
                    "api": f"{owner}::{fn['name']}",
                    "qualified": fn["qualified"],
                    "kind": "method",
                    "fbip": fn.get("fbip", False),
                    "required_arguments": fn.get("required_arguments", 0),
                })

        # 2. Static factory conversion: param0 -> owner (e.g. Mesh3d::fromPoisson(PointCloud3d) -> Mesh3d)
        if owner and fn.get("static") and ret_type == owner and params:
            src_type = _extract_primary_stucanvas_type(params[0].get("type", ""), known_types)
            if src_type and src_type != owner:
                key = (src_type, owner, fn["qualified"])
                if key not in seen:
                    seen.add(key)
                    edges.append({
                        "from": src_type,
                        "to": owner,
                        "api": f"{owner}::{fn['name']}",
                        "qualified": fn["qualified"],
                        "kind": "factory",
                        "fbip": False,
                        "required_arguments": fn.get("required_arguments", 0),
                    })

        # 3. Free function conversion: param0 -> ret_type
        if not owner and params:
            src_type = _extract_primary_stucanvas_type(params[0].get("type", ""), known_types)
            if src_type and src_type != ret_type:
                key = (src_type, ret_type, fn["qualified"])
                if key not in seen:
                    seen.add(key)
                    edges.append({
                        "from": src_type,
                        "to": ret_type,
                        "api": fn["name"],
                        "qualified": fn["qualified"],
                        "kind": "function",
                        "fbip": False,
                        "required_arguments": fn.get("required_arguments", 0),
                    })

    edges.sort(key=lambda e: (e["from"], e["to"], e["api"]))
    return edges


def merge_index(root: Path, generated_path: Path, desc_path: Path, output_path: Path) -> dict:
    generated = json.loads(generated_path.read_text(encoding="utf-8"))
    descriptions: dict[str, dict] = (
        json.loads(desc_path.read_text(encoding="utf-8")) if desc_path.is_file() else {}
    )
    prev_api = json.loads(output_path.read_text(encoding="utf-8")) if output_path.is_file() else None

    line_cache: dict[str, list[str]] = {}

    # Enrich enums
    enums = []
    for en in generated.get("enums", []):
        obj = dict(en)
        obj["values"] = _enrich_enum_values(root, line_cache, en)
        short_key = en["name"]
        if short_key in descriptions:
            obj["doc"] = descriptions[short_key]
        elif en["qualified"] in descriptions:
            obj["doc"] = descriptions[en["qualified"]]
        enums.append(obj)

    # Enrich functions & attach human descriptions
    functions = []
    methods_by_owner: dict[str, list[dict]] = defaultdict(list)
    known_short_keys: set[str] = set()
    known_qual_keys: set[str] = set()

    for fn in generated.get("functions", []):
        obj = dict(fn)
        sig, params = _enrich_function_defaults(root, line_cache, fn)
        obj["signature"] = sig
        obj["parameters"] = params
        short_key = f"{fn['owner']}::{fn['name']}" if fn.get("owner") else fn["name"]
        known_short_keys.add(short_key)
        known_qual_keys.add(fn["qualified"])
        if short_key in descriptions:
            obj["doc"] = descriptions[short_key]
        elif fn["qualified"] in descriptions:
            obj["doc"] = descriptions[fn["qualified"]]
        functions.append(obj)
        if fn.get("owner_qualified"):
            methods_by_owner[fn["owner_qualified"]].append(obj)

    # Enrich types & fields
    types = []
    for t in generated.get("types", []):
        obj = dict(t)
        known_short_keys.add(t["name"])
        known_qual_keys.add(t["qualified"])
        enriched_fields = []
        for fld in t.get("fields", []):
            fobj = dict(fld)
            fobj["signature"] = _enrich_field_signature(root, line_cache, fld)
            enriched_fields.append(fobj)
        obj["fields"] = enriched_fields
        obj["method_count"] = len(methods_by_owner.get(t["qualified"], []))
        obj["fbip_method_count"] = sum(1 for m in methods_by_owner.get(t["qualified"], []) if m.get("fbip"))
        if t["name"] in descriptions:
            obj["doc"] = descriptions[t["name"]]
        elif t["qualified"] in descriptions:
            obj["doc"] = descriptions[t["qualified"]]
        types.append(obj)

    for en in enums:
        known_short_keys.add(en["name"])
        known_qual_keys.add(en["qualified"])

    aliases = list(generated.get("aliases", []))
    for al in aliases:
        known_short_keys.add(al["name"])
        known_qual_keys.add(al["qualified"])

    # Enrich templates with their declaration snippet from compiler-reported source location
    templates = []
    for tm in generated.get("templates", []):
        obj = dict(tm)
        src = tm.get("source", {})
        lines = _read_lines(root, line_cache, src.get("file", ""))
        line_no = int(src.get("line", 0))
        # Walk up up to 4 lines to capture `template <...>` header if source_location points to name line
        start_line = line_no
        for back in range(1, 5):
            if line_no - back >= 1 and "template" in lines[line_no - back - 1]:
                start_line = line_no - back
                break
        snippet = _extract_decl_snippet(lines, start_line, max_lines=6)
        brace = snippet.find("{")
        if brace != -1:
            snippet = snippet[:brace].strip()
        obj["signature"] = snippet
        short_key = f"{tm['owner']}::{tm['name']}" if tm.get("owner") else tm["name"]
        known_short_keys.add(short_key)
        known_qual_keys.add(tm["qualified"])
        if short_key in descriptions:
            obj["doc"] = descriptions[short_key]
        elif tm["qualified"] in descriptions:
            obj["doc"] = descriptions[tm["qualified"]]
        templates.append(obj)

    variables = []
    for v in generated.get("variables", []):
        obj = dict(v)
        obj["signature"] = _enrich_field_signature(root, line_cache, v)
        short_key = f"{v['owner']}::{v['name']}" if v.get("owner") else v["name"]
        known_short_keys.add(short_key)
        known_qual_keys.add(v["qualified"])
        variables.append(obj)

    conversions = build_type_conversions(generated)

    # Compute diff against previous api.json (if present)
    new_ids: list[str] = []
    removed_ids: list[str] = []
    changed_sigs: list[dict] = []
    if prev_api and "functions" in prev_api:
        prev_map = {f["id"]: f["signature"] for f in prev_api["functions"]}
        cur_map = {f["id"]: f["signature"] for f in functions}
        new_ids = sorted(set(cur_map) - set(prev_map))
        removed_ids = sorted(set(prev_map) - set(cur_map))
        for fid in sorted(set(cur_map) & set(prev_map)):
            if cur_map[fid] != prev_map[fid]:
                changed_sigs.append({"id": fid, "before": prev_map[fid], "after": cur_map[fid]})

    stale_descriptions = sorted(
        k for k in descriptions if k not in known_short_keys and k not in known_qual_keys
    )
    undocumented_fbip = sorted({
        f"{f['owner']}::{f['name']}"
        for f in functions
        if f.get("fbip") and "doc" not in f
    })

    source_hashes = {
        str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(root.glob("src/*.cppm"))
    }

    merged = {
        "schema_version": 1,
        "generator": generated.get("generator", "stucanvas_api_reflect"),
        "source_hashes": source_hashes,
        "stats": {
            **generated.get("stats", {}),
            "type_conversions": len(conversions),
            "described_entries": len(descriptions) - len(stale_descriptions),
            "stale_descriptions": len(stale_descriptions),
            "undocumented_fbip": len(undocumented_fbip),
        },
        "diff": {
            "new_apis": new_ids,
            "removed_apis": removed_ids,
            "changed_signatures": changed_sigs,
            "stale_descriptions": stale_descriptions,
        },
        "types": types,
        "enums": enums,
        "aliases": aliases,
        "functions": functions,
        "templates": templates,
        "variables": variables,
        "type_conversions": conversions,
    }

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(merged, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return merged


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--generated", type=Path, default=None)
    parser.add_argument("--descriptions", type=Path, default=None)
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    root = args.root.resolve()
    gen = args.generated or (root / "api" / "api.generated.json")
    desc = args.descriptions or (root / "api" / "api.descriptions.json")
    out = args.output or (root / "api" / "api.json")

    merged = merge_index(root, gen, desc, out)
    print(json.dumps(merged["stats"], ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
