#!/usr/bin/env python3
"""Build a research document library from one repository's research pairs.

Usage:
  library.py <repo> [--out DIR] [--no-fetch] [--dry-run] [--json]

A research pair is a <slug>.json with the research keys beside a <slug>.bib.
Every document a .bib cites gets one row in <out>/index.csv and at most one
file under <out>/<topic>/, where <topic> is the slug of the first topic (by
research date, then slug) that cites it. The file is the local copy beside
the .bib or, failing that, the entry's url when it serves a PDF. Filenames
have no spaces: <citeauthor>_<year>_<title>.<ext>. The index records where
each file lives; a placed file never moves. Rows from other repositories in
the same library are kept.

Never writes under <repo>. Never deletes, moves or links files in <out>.
--out defaults to $CR_LIBRARY. Exit 0: done. Exit 1: no research pairs.
Exit 2: usage or I/O error. Stdlib only; reuses the local-copy lookup of
cr-source-check and, through it, the BibTeX parser of cr-validate-research.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import http.client
import importlib.util
import io
import json
import os
import re
import shutil
import sys
import unicodedata
import urllib.parse
import urllib.request
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

CHECK_SOURCES = (
    Path(__file__).resolve().parents[2] / "cr-source-check" / "scripts" / "check_sources.py"
)
KEYS = {"slug", "idea", "evidence"}
SKIP_DIRS = {"target", "node_modules", "__pycache__"}
INDEX = "index.csv"
COLUMNS = [
    "id", "title", "author", "year", "worktype", "doctype", "doi", "url",
    "status", "file", "topics", "bib_keys",
]
SEP = "; "
NO_FETCH_WORKTYPES = {"software", "repository"}
TITLE_MAX = 80
FETCH_TIMEOUT = 30.0
FETCH_MAX = 100 * 1024 * 1024
USER_AGENT = "Mozilla/5.0 (compatible; research-library)"

ACCENT = re.compile(r"\\(?:[`'^\"~=.]|[uvHckrb](?![A-Za-z]))\s*\{?\\?([A-Za-z])\}?")
COMMAND = re.compile(r"\\[A-Za-z]+\*?\s*")


def load_check_sources():
    spec = importlib.util.spec_from_file_location("cr_check_sources", CHECK_SOURCES)
    if spec is None or spec.loader is None:
        raise SystemExit(f"error: cannot load {CHECK_SOURCES}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ---- text ----------------------------------------------------------------

def clean(s: str) -> str:
    """Plain text from a BibTeX value: accents folded, commands and braces dropped."""
    s = ACCENT.sub(r"\1", s).replace("\\&", "&")
    s = COMMAND.sub("", s)
    s = s.replace("{", "").replace("}", "").replace("\\", "").replace("~", " ")
    return " ".join(s.split())


def token(s: str, limit: int = 0) -> str:
    """Filename-safe text: ASCII words joined by hyphens, no spaces."""
    text = unicodedata.normalize("NFKD", clean(s)).encode("ascii", "ignore").decode()
    out = ""
    for w in re.findall(r"[A-Za-z0-9]+", text):
        nxt = f"{out}-{w}" if out else w
        if limit and len(nxt) > limit:
            out = out or w[:limit]
            break
        out = nxt
    return out


def slugify(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-") or "untitled"


def split(cell: str) -> list[str]:
    return [x.strip() for x in cell.split(";") if x.strip()]


# ---- identity ------------------------------------------------------------

def norm_doi(s: str) -> str:
    s = clean(s).lower()
    return re.sub(r"^(?:https?://(?:dx\.)?doi\.org/|doi:\s*)", "", s)


def norm_url(s: str) -> str:
    s = s.strip()
    if not s:
        return ""
    p = urllib.parse.urlsplit(s)
    return urllib.parse.urlunsplit(
        (p.scheme.lower(), p.netloc.lower(), p.path.rstrip("/"), p.query, "")
    )


def identity(f: dict) -> str:
    """Dedup key: DOI, else URL, else title and year. Empty if none."""
    doi = norm_doi(f.get("doi", ""))
    if doi:
        return f"doi:{doi}"
    url = norm_url(f.get("url", ""))
    if url:
        return f"url:{url}"
    title = token(f.get("title", "")).lower().replace("-", "")
    return f"title:{title}:{f.get('year', '').strip()}" if title else ""


# ---- research ------------------------------------------------------------

@dataclass
class Topic:
    slug: str
    project: str
    date: str
    bib: Path
    folder: str = ""


@dataclass
class Doc:
    id: str
    fields: dict
    key: str
    home: Topic
    keys: list = field(default_factory=list)
    topics: list = field(default_factory=list)
    local: Path | None = None
    url: str = ""
    fetch_url: str = ""


def find_topics(repo: Path) -> list[Topic]:
    found = []
    for d, dirs, files in os.walk(repo):
        dirs[:] = sorted(x for x in dirs if x not in SKIP_DIRS and not x.startswith("."))
        for name in sorted(files):
            if not name.endswith(".json"):
                continue
            js = Path(d) / name
            bib = js.with_suffix(".bib")
            if not bib.is_file():
                continue
            try:
                data = json.loads(js.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            if isinstance(data, dict) and KEYS <= data.keys():
                found.append(Topic(str(data["slug"]), js.parent.parent.name, str(data.get("date", "")), bib))
    found.sort(key=lambda t: (t.date, t.slug, str(t.bib)))
    used: set[str] = set()
    for t in found:
        name = slugify(t.slug)
        if name in used:
            name = f"{slugify(t.project)}-{name}"
        while name in used:
            name += "-2"
        used.add(name)
        t.folder = name
    return found


def collect(topics: list[Topic], repo_name: str, cs, validate) -> dict[str, Doc]:
    docs: dict[str, Doc] = {}
    for t in topics:
        entries = validate.parse_bib(t.bib.read_text(encoding="utf-8"), validate.Report())
        label = f"{repo_name}/{t.project}/{t.slug}"
        for key, f in entries.items():
            ident = identity(f) or f"key:{t.project}/{t.slug}/{key}"
            d = docs.get(ident)
            if d is None:
                d = docs[ident] = Doc(ident, f, key, t)
            if key not in d.keys:
                d.keys.append(key)
            if label not in d.topics:
                d.topics.append(label)
            if d.local is None:
                d.local = cs.local_copy(key, f, [t.bib.parent])
            if cs.is_open(f):
                url = f["url"].strip()
                d.url = d.url or url
                if not d.fetch_url and f.get("worktype", "") not in NO_FETCH_WORKTYPES:
                    d.fetch_url = url
    return docs


# ---- library -------------------------------------------------------------

def sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class Library:
    def __init__(self, out: Path, dry: bool, taken: set[str]):
        self.out, self.dry, self.taken = out, dry, taken
        self._shas: dict[str, str] | None = None

    def shas(self) -> dict[str, str]:
        if self._shas is None:
            self._shas = {}
            if self.out.is_dir():
                for d, dirs, files in os.walk(self.out):
                    dirs[:] = sorted(x for x in dirs if not x.startswith("."))
                    for name in sorted(files):
                        p = Path(d) / name
                        if name.startswith(".") or p == self.out / INDEX:
                            continue
                        self._shas.setdefault(sha256_file(p), p.relative_to(self.out).as_posix())
        return self._shas

    def new_path(self, d: Doc, ext: str) -> str:
        f = d.fields
        year = f.get("year", "") + f.get("yearsuffix", "")
        parts = [
            token(f.get("citeauthor", "") or f.get("author", "")),
            token(year),
            token(f.get("title", ""), TITLE_MAX),
        ]
        stem = "_".join(p for p in parts if p) or token(d.key) or "document"
        key = token(d.key)
        n = 1
        while True:
            name = stem if n == 1 else f"{stem}_{key}" if n == 2 else f"{stem}_{key}_{n - 1}"
            rel = f"{d.home.folder}/{name}{ext}"
            if rel.lower() not in self.taken and not (self.out / rel).exists():
                self.taken.add(rel.lower())
                return rel
            n += 1

    def put(self, src: Path | bytes, rel: str, digest: str | None) -> None:
        if digest:
            self.shas().setdefault(digest, rel)
        self.taken.add(rel.lower())
        if self.dry:
            return
        dest = self.out / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        if isinstance(src, bytes):
            dest.write_bytes(src)
        elif src.is_dir():
            shutil.copytree(src, dest, dirs_exist_ok=True)
        else:
            shutil.copy2(src, dest)


def fetch(url: str) -> bytes | None:
    """The PDF served at url, or None (not a PDF, too large, or unreachable)."""
    if urllib.parse.urlsplit(url).scheme not in ("http", "https"):
        return None
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT, "Accept": "application/pdf,*/*"})
    try:
        with urllib.request.urlopen(req, timeout=FETCH_TIMEOUT) as resp:
            length = resp.headers.get("Content-Length")
            if length and length.isdigit() and int(length) > FETCH_MAX:
                return None
            head = resp.read(5)
            if head != b"%PDF-":
                return None
            body = head + resp.read(FETCH_MAX - len(head) + 1)
    except (OSError, ValueError, http.client.HTTPException):
        return None
    return body if len(body) <= FETCH_MAX else None


def place(lib: Library, d: Doc, rec: dict, fetch_on: bool, act) -> tuple[str, str]:
    """Status and library-relative file for one document."""
    file = rec["file"]
    have = bool(file) and (lib.out / file).exists()
    if d.local is not None:
        src = d.local
        if have:
            dest = lib.out / file
            if src.is_file() and dest.is_file() and (
                src.stat().st_size != dest.stat().st_size or sha256_file(src) != sha256_file(dest)
            ):
                act("differs", f"{file}: local copy changed, library copy kept")
            return "local", file
        digest = sha256_file(src) if src.is_file() else None
        if not file and digest and digest in lib.shas():
            same = lib.shas()[digest]
            act("same", f"{d.key} -> {same}")
            return "local", same
        file = file or lib.new_path(d, src.suffix.lower() if src.is_file() else "")
        lib.put(src, file, digest)
        act("copy", f"{src} -> {file}")
        return "local", file
    if have:
        return (rec["status"] if rec["status"] in ("local", "fetched") else "fetched"), file
    if d.fetch_url and fetch_on:
        if lib.dry:
            planned = file or lib.new_path(d, ".pdf")
            act("fetch", f"{d.fetch_url} -> {planned}")
            return "fetch", planned
        data = fetch(d.fetch_url)
        if data is not None:
            digest = hashlib.sha256(data).hexdigest()
            if not file and digest in lib.shas():
                same = lib.shas()[digest]
                act("same", f"{d.key} -> {same}")
                return "fetched", same
            file = file or lib.new_path(d, ".pdf")
            lib.put(data, file, digest)
            act("fetch", f"{d.fetch_url} -> {file}")
            return "fetched", file
    if d.url:
        act("link", f"{d.key} {d.url}")
        return "link", ""
    return "restricted", ""


# ---- index ---------------------------------------------------------------

def read_index(path: Path) -> dict[str, dict]:
    if not path.is_file():
        return {}
    with path.open(newline="", encoding="utf-8") as fh:
        return {
            r["id"]: {c: r.get(c) or "" for c in COLUMNS}
            for r in csv.DictReader(fh)
            if r.get("id")
        }


def render_index(rows: dict[str, dict]) -> str:
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=COLUMNS, lineterminator="\n")
    w.writeheader()
    w.writerows(sorted(rows.values(), key=lambda r: (r["file"] == "", r["file"].lower(), r["id"])))
    return buf.getvalue()


# ---- main ----------------------------------------------------------------

def build(repo: Path, out: Path, fetch_on: bool, dry: bool) -> dict | None:
    cs = load_check_sources()
    validate = cs.load_parser()
    topics = find_topics(repo)
    if not topics:
        return None
    repo_name = repo.name
    rows = read_index(out / INDEX)
    for r in rows.values():
        r["topics"] = SEP.join(t for t in split(r["topics"]) if not t.startswith(f"{repo_name}/"))
    docs = collect(topics, repo_name, cs, validate)
    lib = Library(out, dry, {r["file"].lower() for r in rows.values() if r["file"]})
    actions: list[dict] = []

    def act(kind: str, detail: str) -> None:
        actions.append({"action": kind, "detail": detail})

    touched = []
    for d in docs.values():
        rec = rows.get(d.id) or {c: "" for c in COLUMNS}
        status, file = place(lib, d, rec, fetch_on, act)
        others = split(rec["topics"])
        keys = d.keys if not others else list(dict.fromkeys(split(rec["bib_keys"]) + d.keys))
        f = d.fields
        rows[d.id] = row = {
            "id": d.id,
            "title": clean(f.get("title", "")),
            "author": clean(f.get("author", "")),
            "year": f.get("year", "").strip(),
            "worktype": f.get("worktype", "").strip(),
            "doctype": cs.classify(f) or "",
            "doi": norm_doi(f.get("doi", "")),
            "url": f.get("url", "").strip(),
            "status": status,
            "file": file,
            "topics": SEP.join(others + d.topics),
            "bib_keys": SEP.join(keys),
        }
        touched.append(row)
    orphans = [r["file"] or r["id"] for r in rows.values() if not r["topics"]]
    for o in sorted(orphans):
        act("orphan", f"{o} (no topic cites it; left in place)")
    if not dry:
        out.mkdir(parents=True, exist_ok=True)
        text = render_index(rows)
        index = out / INDEX
        if not index.is_file() or index.read_text(encoding="utf-8") != text:
            index.write_text(text, encoding="utf-8")
    return {
        "repo": str(repo),
        "library": str(out),
        "dry_run": dry,
        "topics": len(topics),
        "counts": dict(Counter(r["status"] for r in touched)),
        "actions": actions,
        "rows": touched,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("repo", type=Path)
    ap.add_argument("--out", default=os.environ.get("CR_LIBRARY", ""))
    ap.add_argument("--no-fetch", action="store_true", help="make no network requests")
    ap.add_argument("--dry-run", action="store_true", help="print planned actions, write nothing")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    if not a.out:
        print("error: no library folder: pass --out or set CR_LIBRARY", file=sys.stderr)
        return 2
    repo = a.repo.expanduser().resolve()
    out = Path(a.out).expanduser().resolve()
    if not repo.is_dir():
        print(f"error: not a directory: {a.repo}", file=sys.stderr)
        return 2
    if out == repo or repo in out.parents:
        print(f"error: library folder {out} is inside the repository {repo}", file=sys.stderr)
        return 2
    try:
        result = build(repo, out, not a.no_fetch, a.dry_run)
    except OSError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    if result is None:
        print(f"no research pairs under {repo}", file=sys.stderr)
        return 1
    if a.json:
        print(json.dumps(result, indent=2))
        return 0
    for x in result["actions"]:
        print(f"{x['action']}: {x['detail']}")
    counts = ", ".join(f"{k} {v}" for k, v in sorted(result["counts"].items()))
    plan = " (dry run, nothing written)" if a.dry_run else ""
    print(f"{len(result['rows'])} document(s) from {result['topics']} topic(s): {counts} -> {out}{plan}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
