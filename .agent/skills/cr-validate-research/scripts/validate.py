#!/usr/bin/env python3
"""Validate a control-rs research JSON + BibTeX pair.

Checks JSON against the schema beside this install (stdlib
implementation of that schema), forbids bibliographic keys in JSON,
and checks bib_key sync plus required BibTeX fields by worktype.

Usage:
  validate.py <slug.json> [<slug.bib>] [--schema PATH]

Exit 0 on success, 1 on any error. Warnings do not fail the run.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

# skills/cr-validate-research/scripts/this file → parent of skills/ → cr-core/
DEFAULT_SCHEMA = (
    Path(__file__).resolve().parents[3] / "cr-core" / "research.schema.json"
)

BIB_FIELD_KEYS = frozenset(
    {
        "author",
        "title",
        "year",
        "doi",
        "url",
        "urldate",
        "publisher",
        "journal",
        "booktitle",
        "pages",
        "volume",
        "number",
        "month",
        "edition",
        "address",
        "howpublished",
        "citeauthor",
        "worktype",
        "yearsuffix",
        "isbn",
        "issn",
        "version",
        "note",
        "editor",
        "series",
        "organization",
        "institution",
        "eprint",
        "archiveprefix",
        "primaryclass",
    }
)

ALLOWED_TOP = frozenset(
    {"slug", "idea", "date", "prior_research_files", "queries", "evidence"}
)
ALLOWED_QUERY = frozenset({"query", "method", "status"})
ALLOWED_EVIDENCE = frozenset(
    {"quote", "source_type", "location", "tags", "bib_key"}
)
WORKTYPES = frozenset(
    {
        "journal",
        "conference",
        "book",
        "techreport",
        "website",
        "software",
        "repository",
    }
)
ONLINE_TYPES = frozenset({"website", "software", "repository"})
PRINT_TYPES = frozenset({"journal", "conference", "book", "techreport"})
DATE_RE = re.compile(r"^[0-9]{4}-[0-9]{2}-[0-9]{2}$")
BIB_KEY_RE = re.compile(r"^[A-Za-z0-9_:-]+$")
ENTRY_HEAD_RE = re.compile(
    r"@(?P<kind>[A-Za-z]+)\s*\{(?P<key>[^,\s]+)\s*,", re.IGNORECASE
)

SKIP_KINDS = frozenset({"comment", "preamble", "string"})


class Report:
    def __init__(self) -> None:
        self.errors: list[str] = []
        self.warnings: list[str] = []

    def error(self, msg: str) -> None:
        self.errors.append(msg)

    def warn(self, msg: str) -> None:
        self.warnings.append(msg)

    def ok(self) -> bool:
        return not self.errors


def extra_keys(obj: dict[str, Any], allowed: frozenset[str], where: str, report: Report) -> None:
    for key in obj:
        if key not in allowed:
            report.error(f"{where}: extra key {key!r}")
        if key in BIB_FIELD_KEYS:
            report.error(f"{where}: bibliographic field {key!r} belongs in the .bib, not JSON")


def check_json_shape(data: Any, report: Report) -> None:
    if not isinstance(data, dict):
        report.error("JSON root must be an object")
        return

    extra_keys(data, ALLOWED_TOP, "root", report)
    for key in ("slug", "idea", "date", "prior_research_files", "queries", "evidence"):
        if key not in data:
            report.error(f"root: missing required key {key!r}")

    slug = data.get("slug")
    if not isinstance(slug, str) or not slug:
        report.error("slug must be a non-empty string")

    idea = data.get("idea")
    if not isinstance(idea, str):
        report.error("idea must be a string")

    date = data.get("date")
    if not isinstance(date, str) or not DATE_RE.match(date):
        report.error("date must match YYYY-MM-DD")

    prior = data.get("prior_research_files")
    if not isinstance(prior, list) or any(not isinstance(x, str) for x in prior):
        report.error("prior_research_files must be an array of strings")

    queries = data.get("queries")
    if not isinstance(queries, list):
        report.error("queries must be an array")
        queries = []
    for i, q in enumerate(queries):
        where = f"queries[{i}]"
        if not isinstance(q, dict):
            report.error(f"{where}: must be an object")
            continue
        extra_keys(q, ALLOWED_QUERY, where, report)
        if "query" not in q or not isinstance(q.get("query"), str):
            report.error(f"{where}: missing string 'query'")
        if "method" in q and not isinstance(q["method"], str):
            report.error(f"{where}: method must be a string")
        if "status" in q and q["status"] not in ("open", "resolved"):
            report.error(f"{where}: status must be 'open' or 'resolved', got {q['status']!r}")

    evidence = data.get("evidence")
    if not isinstance(evidence, list):
        report.error("evidence must be an array")
        return
    for i, e in enumerate(evidence):
        where = f"evidence[{i}]"
        if not isinstance(e, dict):
            report.error(f"{where}: must be an object")
            continue
        extra_keys(e, ALLOWED_EVIDENCE, where, report)
        for req in ("quote", "source_type", "location", "tags", "bib_key"):
            if req not in e:
                report.error(f"{where}: missing required key {req!r}")
        if "quote" in e and not isinstance(e["quote"], str):
            report.error(f"{where}: quote must be a string")
        if e.get("source_type") not in ("primary", "secondary", None):
            report.error(f"{where}: source_type must be 'primary' or 'secondary'")
        if "location" in e and not isinstance(e["location"], str):
            report.error(f"{where}: location must be a string")
        tags = e.get("tags")
        if tags is not None and (
            not isinstance(tags, list) or any(not isinstance(t, str) for t in tags)
        ):
            report.error(f"{where}: tags must be an array of strings")
        bib_key = e.get("bib_key")
        if bib_key is not None:
            if not isinstance(bib_key, str) or not BIB_KEY_RE.match(bib_key):
                report.error(f"{where}: bib_key {bib_key!r} is not a valid cite key")


def split_bib_entries(text: str) -> list[tuple[str, str, str]]:
    """Return (kind, key, body) for each @entry. Body is the fields inside the entry."""
    entries: list[tuple[str, str, str]] = []
    i = 0
    n = len(text)
    while i < n:
        at = text.find("@", i)
        if at < 0:
            break
        m = ENTRY_HEAD_RE.match(text, at)
        if not m:
            i = at + 1
            continue
        kind = m.group("kind")
        key = m.group("key").strip()
        brace = text.find("{", at)
        if brace < 0:
            i = m.end()
            continue
        depth = 0
        j = brace
        while j < n:
            ch = text[j]
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    body = text[m.end() : j]
                    entries.append((kind, key, body))
                    i = j + 1
                    break
            j += 1
        else:
            break
    return entries


def parse_fields(body: str) -> dict[str, str]:
    fields: dict[str, str] = {}
    i = 0
    n = len(body)
    while i < n:
        while i < n and (body[i].isspace() or body[i] == ","):
            i += 1
        if i >= n:
            break
        if body[i] == "%":
            nl = body.find("\n", i)
            i = n if nl < 0 else nl + 1
            continue
        m = re.match(r"([A-Za-z][A-Za-z0-9_-]*)\s*=\s*", body[i:])
        if not m:
            i += 1
            continue
        name = m.group(1).lower()
        i += m.end()
        if i >= n:
            break
        if body[i] == "{":
            depth = 0
            j = i
            while j < n:
                if body[j] == "{":
                    depth += 1
                elif body[j] == "}":
                    depth -= 1
                    if depth == 0:
                        fields[name] = body[i + 1 : j].strip()
                        i = j + 1
                        break
                j += 1
            else:
                break
        elif body[i] == '"':
            j = i + 1
            while j < n and body[j] != '"':
                if body[j] == "\\" and j + 1 < n:
                    j += 2
                    continue
                j += 1
            fields[name] = body[i + 1 : j].strip()
            i = j + 1
        else:
            j = i
            while j < n and body[j] not in ",\n":
                j += 1
            fields[name] = body[i:j].strip().rstrip(",")
            i = j
    return fields


def parse_bib(text: str, report: Report) -> dict[str, dict[str, str]]:
    entries: dict[str, dict[str, str]] = {}
    for kind, key, body in split_bib_entries(text):
        if kind.lower() in SKIP_KINDS:
            continue
        if key in entries:
            report.error(f"bib: duplicate cite key {key!r}")
        fields = parse_fields(body)
        fields["_entry_type"] = kind.lower()
        entries[key] = fields
    return entries


def check_entry_fields(key: str, fields: dict[str, str], report: Report) -> None:
    where = f"bib {key}"
    for req in ("citeauthor", "worktype", "author", "title", "year"):
        if not fields.get(req):
            report.error(f"{where}: missing required field {req}")

    worktype = fields.get("worktype", "")
    if worktype and worktype not in WORKTYPES:
        report.error(f"{where}: worktype {worktype!r} is not allowed")
        return

    if worktype in ONLINE_TYPES:
        if not fields.get("url"):
            report.error(f"{where}: worktype {worktype} requires url")
        if not fields.get("urldate"):
            report.error(f"{where}: worktype {worktype} requires urldate")

    if worktype in PRINT_TYPES:
        if not (fields.get("doi") or fields.get("pages") or fields.get("url")):
            report.error(
                f"{where}: worktype {worktype} needs doi, pages, or url "
                "(url/urldate not required when doi or pagination is present)"
            )


def validate_pair(json_path: Path, bib_path: Path, report: Report) -> None:
    try:
        data = json.loads(json_path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        report.error(f"JSON not found: {json_path}")
        return
    except json.JSONDecodeError as exc:
        report.error(f"JSON parse error: {exc}")
        return

    check_json_shape(data, report)

    if not bib_path.is_file():
        report.error(f"paired .bib not found: {bib_path}")
        return

    bib = parse_bib(bib_path.read_text(encoding="utf-8"), report)
    json_keys: set[str] = set()
    evidence = data.get("evidence") if isinstance(data, dict) else None
    if isinstance(evidence, list):
        for e in evidence:
            if isinstance(e, dict) and isinstance(e.get("bib_key"), str):
                json_keys.add(e["bib_key"])

    for key in sorted(json_keys - set(bib)):
        report.error(f"bib_key {key!r} in JSON has no BibTeX entry")
    for key in sorted(set(bib) - json_keys):
        report.error(f"BibTeX entry {key!r} is not referenced by any evidence quote")

    for key, fields in bib.items():
        check_entry_fields(key, fields, report)


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("json_path", type=Path)
    parser.add_argument("bib_path", type=Path, nargs="?")
    parser.add_argument("--schema", type=Path, default=DEFAULT_SCHEMA)
    args = parser.parse_args(argv)

    json_path = args.json_path
    bib_path = args.bib_path if args.bib_path is not None else json_path.with_suffix(".bib")

    report = Report()
    if args.schema.is_file():
        # Presence check only; rules below implement this schema.
        try:
            schema = json.loads(args.schema.read_text(encoding="utf-8"))
            if schema.get("$id") != "https://control-rs.local/research.schema.json":
                report.warn(f"schema $id is not the control-rs research schema: {args.schema}")
        except json.JSONDecodeError as exc:
            report.error(f"schema is not valid JSON: {exc}")
    else:
        report.warn(f"schema file not found (continuing with built-in rules): {args.schema}")

    validate_pair(json_path, bib_path, report)

    for msg in report.warnings:
        print(f"WARN  {msg}", file=sys.stderr)
    for msg in report.errors:
        print(f"ERROR {msg}", file=sys.stderr)

    if report.ok():
        print(f"OK  {json_path} + {bib_path}")
        return 0
    print(f"FAIL  {len(report.errors)} error(s)", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
