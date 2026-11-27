#!/usr/bin/env python3
"""Report openly available datasheets, manuals and specifications that a
research .bib references but that have no local copy in the research directory.

Usage:
  check_sources.py <slug.bib>... [--shared DIR] [--json]

A local copy is a non-empty file named <bib_key>.<ext> (any extension except
.json and .bib), a non-empty directory named <bib_key>, or the path in the
entry's `file` field, in the .bib's directory or in --shared.

Exit 0: nothing missing. Exit 1: at least one missing copy. Exit 2: usage error.
Stdlib only; reuses the BibTeX parser of cr-validate-research.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path

VALIDATE = (
    Path(__file__).resolve().parents[2] / "cr-validate-research" / "scripts" / "validate.py"
)

KINDS = {
    "datasheet": re.compile(r"\bdata[\s-]?sheets?\b", re.I),
    "manual": re.compile(
        r"\b(user'?s?|reference|programm?(?:er|ing)'?s?|hardware|technical reference|owner'?s?)\s+(manual|guide)\b|\bmanual\b",
        re.I,
    ),
    "spec": re.compile(r"\bspecifications?\b", re.I),
}
DOCTYPES = {"datasheet", "manual", "spec", "other"}
TEXT_FIELDS = ("title", "note", "howpublished")
PAPER_WORKTYPES = {"journal", "conference"}
IGNORED_SUFFIXES = {".json", ".bib"}


def load_parser():
    spec = importlib.util.spec_from_file_location("cr_validate_research", VALIDATE)
    if spec is None or spec.loader is None:
        raise SystemExit(f"error: cannot load {VALIDATE}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def classify(fields: dict) -> str | None:
    """datasheet, manual, spec, or None. `doctype` overrides the keyword match."""
    explicit = fields.get("doctype", "").strip().lower()
    if explicit:
        return None if explicit == "other" else explicit if explicit in DOCTYPES else None
    if fields.get("worktype", "") in PAPER_WORKTYPES:
        return None
    text = " ".join(fields.get(f, "") for f in TEXT_FIELDS)
    for kind, pattern in KINDS.items():
        if pattern.search(text):
            return kind
    return None


def is_open(fields: dict) -> bool:
    """Openly available: has a URL and is not marked `access = {restricted}`."""
    return bool(fields.get("url")) and fields.get("access", "").strip().lower() != "restricted"


def local_copy(key: str, fields: dict, dirs: list):
    rel = fields.get("file", "").strip()
    for d in dirs:
        if rel:
            p = (d / rel)
            if p.is_file() and p.stat().st_size > 0:
                return p
        for p in sorted(d.glob(f"{key}.*")):
            if p.suffix.lower() not in IGNORED_SUFFIXES and p.is_file() and p.stat().st_size > 0:
                return p
        sub = d / key
        if sub.is_dir() and any(f.is_file() and f.stat().st_size > 0 for f in sub.rglob("*")):
            return sub
    return None


def check_bib(bib: Path, shared, validate) -> list:
    report = validate.Report()
    entries = validate.parse_bib(bib.read_text(encoding="utf-8"), report)
    dirs = [bib.resolve().parent] + ([Path(shared)] if shared else [])
    rows = []
    for key, fields in entries.items():
        kind = classify(fields)
        if not kind:
            continue
        found = local_copy(key, fields, dirs)
        rows.append(
            {
                "bib": str(bib),
                "key": key,
                "kind": kind,
                "title": fields.get("title", ""),
                "url": fields.get("url", ""),
                "open": is_open(fields),
                "local": str(found) if found else None,
                "missing": bool(is_open(fields) and not found),
                "expected": f"{key}.<ext>",
            }
        )
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bibs", nargs="+")
    ap.add_argument("--shared")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    validate = load_parser()
    rows = []
    for b in a.bibs:
        p = Path(b)
        if not p.is_file() or p.suffix != ".bib":
            print(f"error: {b} is not a .bib file", file=sys.stderr)
            return 2
        rows += check_bib(p, a.shared, validate)
    missing = [r for r in rows if r["missing"]]
    if a.json:
        print(json.dumps({"sources": rows, "missing": len(missing)}, indent=2))
    else:
        for r in rows:
            state = "MISSING" if r["missing"] else ("ok" if r["local"] else "not open (no copy required)")
            print(f"{state}: {r['kind']} {r['key']} - {r['title']}" + (f" <{r['url']}>" if r["missing"] else ""))
        if missing:
            print(
                f"{len(missing)} open source document(s) have no local copy. "
                "Save each as <bib_key>.<ext> beside its .bib.",
                file=sys.stderr,
            )
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
