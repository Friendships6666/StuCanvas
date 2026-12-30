#!/usr/bin/env python3
"""GPU-accelerated semantic vector database builder and searcher for StuCanvas C++26 APIs.

Stores L2-normalized dense embeddings in SQLite (api/api.semantic.db) and executes
both neural embedding inference and cosine-similarity top-k retrieval on NVIDIA CUDA GPU.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sqlite3
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
import torch

DEFAULT_MODEL = os.environ.get("STUCANVAS_SEMANTIC_MODEL", "intfloat/multilingual-e5-small")
SCHEMA_VERSION = "1"


def resolve_device(requested: str = "auto", require_gpu: bool = False) -> tuple[str, str]:
    req = requested.strip().lower()
    if req in ("auto", "cuda", "gpu"):
        if torch.cuda.is_available():
            idx = torch.cuda.current_device()
            name = torch.cuda.get_device_name(idx)
            return f"cuda:{idx}", f"cuda:{idx} ({name})"
        if require_gpu or req in ("cuda", "gpu"):
            raise RuntimeError(
                "CUDA GPU requested but torch.cuda.is_available() is False. "
                "Ensure .venv-semantic has PyTorch CUDA installed and an NVIDIA GPU is accessible."
            )
        return "cpu", "cpu"
    return req, req


def _load_recipes(root: Path) -> list[dict[str, Any]]:
    root_str = str(root)
    if root_str not in sys.path:
        sys.path.insert(0, root_str)
    import ai_api  # type: ignore

    return list(ai_api.RECIPES)


def _compute_source_hash(api_path: Path, recipes: list[dict[str, Any]]) -> str:
    h = hashlib.sha256()
    h.update(api_path.read_bytes())
    h.update(json.dumps([(r["id"], r["title"], r["entry_apis"]) for r in recipes], sort_keys=True).encode("utf-8"))
    return h.hexdigest()


def _format_doc_parts(doc: dict[str, Any] | None) -> str:
    if not doc:
        return ""
    parts: list[str] = []
    if doc.get("description"):
        parts.append(str(doc["description"]))
    if doc.get("aliases"):
        parts.append("aliases: " + ", ".join(str(a) for a in doc["aliases"]))
    if doc.get("usage"):
        parts.append("usage: " + str(doc["usage"]))
    if doc.get("notes"):
        parts.append("notes: " + "; ".join(str(n) for n in doc["notes"]))
    return " | ".join(parts)


def collect_documents(root: Path) -> tuple[list[dict[str, Any]], str]:
    api_path = root / "api" / "api.json"
    if not api_path.exists():
        raise FileNotFoundError(f"Missing reflected API index: {api_path}")
    data = json.loads(api_path.read_text(encoding="utf-8"))
    recipes = _load_recipes(root)
    api_hash = _compute_source_hash(api_path, recipes)

    items: list[dict[str, Any]] = []

    # 1. Functions and methods (including all FBIP methods)
    for fn in data.get("functions", []):
        src = fn.get("source", {})
        owner = fn.get("owner", "")
        short_name = f"{owner}::{fn['name']}" if owner else fn["name"]
        doc = fn.get("doc")
        doc_str = _format_doc_parts(doc)
        role = "FBIP chainable method" if fn.get("fbip") else ("static factory/method" if fn.get("static") else "function/method")
        sig = fn.get("signature", "")
        passage_parts = [f"passage: {short_name} ({fn['qualified']}) | {role}"]
        if doc_str:
            passage_parts.append(doc_str)
        if sig:
            passage_parts.append(f"signature: {sig}")
        items.append({
            "id": fn["id"],
            "kind": "function",
            "qualified": fn["qualified"],
            "owner": owner,
            "namespace": fn.get("namespace", ""),
            "fbip": 1 if fn.get("fbip") else 0,
            "signature": sig,
            "file": src.get("file", ""),
            "line": int(src.get("line", 0)),
            "doc": doc or {},
            "text": " | ".join(passage_parts),
        })

    # 2. Types (structs & classes)
    for t in data.get("types", []):
        src = t.get("source", {})
        doc = t.get("doc")
        doc_str = _format_doc_parts(doc)
        field_names = [f["name"] for f in t.get("fields", [])[:12]]
        passage_parts = [f"passage: {t['name']} ({t['qualified']}) | C++ type in {t.get('namespace', '')}"]
        if doc_str:
            passage_parts.append(doc_str)
        if field_names:
            passage_parts.append("fields: " + ", ".join(field_names))
        items.append({
            "id": f"type::{t['qualified']}",
            "kind": "type",
            "qualified": t["qualified"],
            "owner": t["name"],
            "namespace": t.get("namespace", ""),
            "fbip": 0,
            "signature": f"struct {t['qualified']}",
            "file": src.get("file", ""),
            "line": int(src.get("line", 0)),
            "doc": doc or {},
            "text": " | ".join(passage_parts),
        })

    # 3. Enums
    for en in data.get("enums", []):
        src = en.get("source", {})
        doc = en.get("doc")
        doc_str = _format_doc_parts(doc)
        vals = [str(v) for v in en.get("values", [])[:20]]
        passage_parts = [f"passage: {en['name']} ({en['qualified']}) | enum in {en.get('namespace', '')}"]
        if doc_str:
            passage_parts.append(doc_str)
        if vals:
            passage_parts.append("values: " + ", ".join(vals))
        items.append({
            "id": f"enum::{en['qualified']}",
            "kind": "enum",
            "qualified": en["qualified"],
            "owner": en["name"],
            "namespace": en.get("namespace", ""),
            "fbip": 0,
            "signature": f"enum {en['qualified']}",
            "file": src.get("file", ""),
            "line": int(src.get("line", 0)),
            "doc": doc or {},
            "text": " | ".join(passage_parts),
        })

    # 4. Templates
    for tm in data.get("templates", []):
        src = tm.get("source", {})
        owner = tm.get("owner", "")
        short_name = f"{owner}::{tm['name']}" if owner else tm["name"]
        doc = tm.get("doc")
        doc_str = _format_doc_parts(doc)
        sig = tm.get("signature", "")
        passage_parts = [f"passage: {short_name} ({tm['qualified']}) | {tm.get('kind', 'template')}"]
        if doc_str:
            passage_parts.append(doc_str)
        if sig:
            passage_parts.append(f"signature: {sig}")
        items.append({
            "id": f"template::{tm['qualified']}",
            "kind": "template",
            "qualified": tm["qualified"],
            "owner": owner,
            "namespace": tm.get("namespace", ""),
            "fbip": 0,
            "signature": sig,
            "file": src.get("file", ""),
            "line": int(src.get("line", 0)),
            "doc": doc or {},
            "text": " | ".join(passage_parts),
        })

    # 5. Recipes
    for r in recipes:
        kws = ", ".join(r.get("keywords", []))
        apis = ", ".join(r.get("entry_apis", []))
        passage = (
            f"passage: recipe {r['id']} | {r['title']} | domain: {r['domain']} | "
            f"kind: {r['kind']} | backend: {r['backend']} | keywords: {kws} | apis: {apis}"
        )
        items.append({
            "id": f"recipe::{r['id']}",
            "kind": "recipe",
            "qualified": r["id"],
            "owner": "",
            "namespace": r["domain"],
            "fbip": 0,
            "signature": f"python3 ai_api.py show {r['id']}",
            "file": "ai_api.py",
            "line": 0,
            "doc": {
                "title": r["title"],
                "domain": r["domain"],
                "backend": r["backend"],
                "entry_apis": r["entry_apis"],
                "next_cmd": f"python3 ai_api.py show {r['id']}",
            },
            "text": passage,
        })

    return items, api_hash


def _load_model(model_name: str, device: str):
    # Suppress noisy HuggingFace progress bars & tokenizer parallelism warnings on stdout
    os.environ.setdefault("TOKENIZERS_PARALLELISM", "false")
    os.environ.setdefault("HF_HUB_DISABLE_PROGRESS_BARS", "1")
    from sentence_transformers import SentenceTransformer

    try:
        return SentenceTransformer(model_name, device=device, local_files_only=True)
    except Exception:
        return SentenceTransformer(model_name, device=device, local_files_only=False)


def build_db(
    root: Path,
    db_path: Path,
    model_name: str = DEFAULT_MODEL,
    device_req: str = "cuda",
    batch_size: int = 128,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    device, device_label = resolve_device(device_req, require_gpu=(device_req.lower() in ("cuda", "gpu")))
    items, api_hash = collect_documents(root)

    model = _load_model(model_name, device=device)
    texts = [it["text"] for it in items]

    t_enc0 = time.perf_counter()
    with torch.inference_mode():
        embeddings = model.encode(
            texts,
            batch_size=batch_size,
            show_progress_bar=False,
            convert_to_numpy=True,
            normalize_embeddings=True,
        )
    if device.startswith("cuda"):
        torch.cuda.synchronize()
    encode_ms = (time.perf_counter() - t_enc0) * 1000.0

    embeddings = np.ascontiguousarray(embeddings, dtype=np.float32)
    num_items, dim = embeddings.shape

    db_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = db_path.with_suffix(".db.tmp")
    if tmp_path.exists():
        tmp_path.unlink()

    conn = sqlite3.connect(str(tmp_path))
    try:
        cur = conn.cursor()
        cur.execute("PRAGMA journal_mode = WAL;")
        cur.execute("PRAGMA synchronous = NORMAL;")
        cur.execute("CREATE TABLE meta (key TEXT PRIMARY KEY, value TEXT NOT NULL);")
        cur.execute(
            """
            CREATE TABLE items (
                idx INTEGER PRIMARY KEY,
                id TEXT NOT NULL UNIQUE,
                kind TEXT NOT NULL,
                qualified TEXT NOT NULL,
                owner TEXT NOT NULL,
                namespace TEXT NOT NULL,
                fbip INTEGER NOT NULL,
                signature TEXT NOT NULL,
                file TEXT NOT NULL,
                line INTEGER NOT NULL,
                doc_json TEXT NOT NULL,
                vector BLOB NOT NULL
            );
            """
        )
        cur.execute("CREATE INDEX idx_items_kind ON items(kind);")
        cur.execute("CREATE INDEX idx_items_owner ON items(owner);")
        cur.execute("CREATE INDEX idx_items_fbip ON items(fbip);")

        meta_rows = [
            ("schema_version", SCHEMA_VERSION),
            ("model", model_name),
            ("dim", str(dim)),
            ("api_hash", api_hash),
            ("count", str(num_items)),
            ("built_on_device", device_label),
        ]
        cur.executemany("INSERT INTO meta(key, value) VALUES (?, ?);", meta_rows)

        rows = []
        for idx, it in enumerate(items):
            rows.append((
                idx,
                it["id"],
                it["kind"],
                it["qualified"],
                it["owner"],
                it["namespace"],
                it["fbip"],
                it["signature"],
                it["file"],
                it["line"],
                json.dumps(it["doc"], ensure_ascii=False),
                embeddings[idx].tobytes(),
            ))
        cur.executemany(
            """
            INSERT INTO items(idx, id, kind, qualified, owner, namespace, fbip, signature, file, line, doc_json, vector)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);
            """,
            rows,
        )
        conn.commit()
    finally:
        conn.close()

    tmp_path.replace(db_path)
    total_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "ok": True,
        "db_path": str(db_path),
        "model": model_name,
        "device": device_label,
        "dim": dim,
        "count": num_items,
        "encode_ms": round(encode_ms, 2),
        "total_ms": round(total_ms, 2),
        "db_size_kb": round(db_path.stat().st_size / 1024.0, 1),
    }


def query_db(
    db_path: Path,
    query: str,
    limit: int = 8,
    from_type: str = "",
    kind: str = "",
    fbip_only: bool = False,
    min_score: float = 0.0,
    dedup_overloads: bool = True,
    device_req: str = "cuda",
) -> dict[str, Any]:
    if not query.strip():
        return {"match": None, "reason": "empty query"}
    if not db_path.exists():
        raise FileNotFoundError(
            f"Semantic vector database not found at {db_path}. "
            "Build it first with: python3 ai_api.py semantic --build"
        )

    t0 = time.perf_counter()
    device, device_label = resolve_device(device_req, require_gpu=(device_req.lower() in ("cuda", "gpu")))

    conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        cur = conn.cursor()
        meta = dict(cur.execute("SELECT key, value FROM meta;").fetchall())
        model_name = meta["model"]
        dim = int(meta["dim"])

        where: list[str] = []
        params: list[Any] = []
        if from_type.strip():
            owner_short = from_type.strip().split("::")[-1]
            where.append("LOWER(owner) = LOWER(?)")
            params.append(owner_short)
        if kind.strip():
            where.append("LOWER(kind) = LOWER(?)")
            params.append(kind.strip())
        if fbip_only:
            where.append("fbip = 1")

        sql = (
            "SELECT id, kind, qualified, owner, namespace, fbip, signature, file, line, doc_json, vector "
            "FROM items"
        )
        if where:
            sql += " WHERE " + " AND ".join(where)
        sql += " ORDER BY idx ASC;"
        rows = cur.execute(sql, params).fetchall()
    finally:
        conn.close()

    if not rows:
        return {
            "query": query,
            "device": device_label,
            "model": model_name,
            "searched_vectors": 0,
            "match_count": 0,
            "matches": [],
        }

    # Build contiguous float32 matrix and move directly to CUDA GPU
    n_rows = len(rows)
    buf = bytearray(n_rows * dim * 4)
    stride = dim * 4
    for i, r in enumerate(rows):
        buf[i * stride : (i + 1) * stride] = r[10]
    mat_cpu = torch.frombuffer(buf, dtype=torch.float32).reshape(n_rows, dim)
    mat_gpu = mat_cpu.to(device, non_blocking=False)

    # Encode query on CUDA GPU with E5 query prefix
    model = _load_model(model_name, device=device)
    t_gpu0 = time.perf_counter()
    with torch.inference_mode():
        q_vec = model.encode(
            [f"query: {query.strip()}"],
            show_progress_bar=False,
            convert_to_tensor=True,
            normalize_embeddings=True,
            device=device,
        )
        q_gpu = q_vec[0].to(device=device, dtype=torch.float32)
        # Cosine similarity on GPU (both normalized -> dot product)
        scores_gpu = torch.mv(mat_gpu, q_gpu)
        # Fetch extra candidates when deduplicating overloaded C++ functions
        fetch_k = min(n_rows, max(limit * 4, limit + 16))
        top_scores, top_indices = torch.topk(scores_gpu, k=fetch_k, largest=True, sorted=True)
    if device.startswith("cuda"):
        torch.cuda.synchronize()
    gpu_ms = (time.perf_counter() - t_gpu0) * 1000.0

    top_scores_list = top_scores.cpu().tolist()
    top_indices_list = top_indices.cpu().tolist()

    matches: list[dict[str, Any]] = []
    seen_qualified: dict[tuple[str, str], dict[str, Any]] = {}

    for score, ridx in zip(top_scores_list, top_indices_list):
        if score < min_score:
            continue
        r = rows[ridx]
        rec_kind = r[1]
        qualified = r[2]
        dedup_key = (rec_kind, qualified)
        if dedup_overloads and rec_kind == "function" and dedup_key in seen_qualified:
            existing = seen_qualified[dedup_key]
            existing["overload_count"] = existing.get("overload_count", 1) + 1
            continue
        doc = json.loads(r[9]) if r[9] else {}
        item: dict[str, Any] = {
            "semantic_score": round(float(score), 4),
            "kind": rec_kind,
            "qualified": qualified,
            "owner": r[3],
            "namespace": r[4],
            "fbip": bool(r[5]),
            "signature": r[6],
            "file": r[7],
            "line": r[8],
        }
        if doc:
            item["doc"] = doc
        matches.append(item)
        if dedup_overloads and rec_kind == "function":
            seen_qualified[dedup_key] = item
        if len(matches) >= limit:
            break

    total_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "query": query,
        "device": device_label,
        "model": model_name,
        "dim": dim,
        "searched_vectors": n_rows,
        "gpu_compute_ms": round(gpu_ms, 2),
        "total_ms": round(total_ms, 2),
        "match_count": len(matches),
        "matches": matches,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--db", type=Path, default=None, help="Path to SQLite semantic vector DB")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="SentenceTransformer model name")
    parser.add_argument("--device", default="cuda", help="Compute device: cuda (default), auto, or cpu")
    parser.add_argument("--build", action="store_true", help="Build/rebuild api/api.semantic.db on GPU")
    parser.add_argument("--batch-size", type=int, default=128)
    parser.add_argument("--query", default="", help="Natural language semantic query (English or Chinese)")
    parser.add_argument("--from", dest="from_type", default="", help="Filter candidates by owner/receiver type")
    parser.add_argument("--kind", default="", help="Filter candidates by kind (function, type, enum, template, recipe)")
    parser.add_argument("--fbip", action="store_true", help="Restrict candidates to FBIP chainable methods")
    parser.add_argument("--limit", type=int, default=8, help="Number of ranked candidates to return")
    parser.add_argument("--min-score", type=float, default=0.0, help="Minimum cosine similarity threshold")
    parser.add_argument("--all-overloads", action="store_true", help="Do not collapse duplicate overload qualified names")
    args = parser.parse_args()

    root = args.root.resolve()
    db_path = args.db.resolve() if args.db else (root / "api" / "api.semantic.db")

    if args.build:
        out = build_db(root, db_path, model_name=args.model, device_req=args.device, batch_size=args.batch_size)
    elif args.query:
        if args.limit < 1:
            parser.error("--limit must be positive")
        out = query_db(
            db_path=db_path,
            query=args.query,
            limit=args.limit,
            from_type=args.from_type,
            kind=args.kind,
            fbip_only=args.fbip,
            min_score=args.min_score,
            dedup_overloads=not args.all_overloads,
            device_req=args.device,
        )
    else:
        parser.error("Provide either --build or --query <text>")

    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
