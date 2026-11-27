#!/usr/bin/env python3
"""Header, phase and revision-history checker for design docs.

Header: Date, Author, AI (optional), Design Status. Only Design Status is a human
decision. Date is the creation date (the date of the first revision row) and
never changes. AI is set on creation.

Design Status: Draft -> Ready -> Shipped; any of them -> Stale; Stale -> Draft.
A major revision of a Ready or Shipped doc returns it to Draft.

A revision row stays open until a human signs it: edits amend an unsigned last
row, and a new row is added only after the last row is signed.

Single source of truth for the badge grammar, the phase graph and the
sign-off rules. Prompts call this script; they do not edit badges, phases or
revision numbers themselves.

Exit 0 on success, 1 on any error. Warnings do not fail the run.
Stdlib only, Python 3.8+.
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from urllib.parse import unquote

HERE = Path(__file__).resolve()
BUNDLE = HERE.parents[3] / "cr-core"

PHASES = {
    "Draft": "orange",
    "Ready": "brightgreen",
    "Shipped": "blue",
    "Stale": "lightgrey",
}
ACCEPTED = {"Ready", "Shipped"}
PHASE_LABELS = {
    "Draft": "Design Draft",
    "Ready": "Design Ready",
    "Shipped": "Design Shipped",
    "Stale": "Design Stale",
}
# Headers from earlier dialects: migrate converts them.
LEGACY_LABELS = {"Approval", "status", "Doc Status", "Prototype"}
LEGACY_PHASES = {"In_Review": "Draft", "Implementation_Ready": "Ready", "Stale": "Stale"}
ORDER = ["Date", "Author", "AI", "Design Status"]
REQUIRED = {"Date", "Author", "Design Status"}
ALT = {
    "Date": "Date Badge",
    "Author": "Author Badge",
    "AI": "AI Badge",
    "Design Status": "Design Status Badge",
}
BADGE_RE = re.compile(r"^!\[([^\]]*)\]\(https://img\.shields\.io/badge/([^)\s]+)\)\s*$")
REV_HEAD_RE = re.compile(r"^###\s+10\.\s+Revision History\s*$")
SECTION_RE = re.compile(r"^###\s+(\d+)\.\s")
# Separator is a hyphen; \u2014 (em dash) still matches docs written before the switch.
REQ_RE = re.compile(r"^- \*\*((?:FR|NFR|C)-\d+)\s+[\u2014-]\s+(.*?)\*\*:\s*(.*)$")
ID_RE = re.compile(r"\b(?:FR|NFR|C)-\d+\b")
AFFECTS_RE = re.compile(r"\.\s*Affects\s+.*$")
MAINTAINER_ROLES = {"maintainer", "lead"}


class Fail(Exception):
    def __init__(self, code: str, msg: str):
        super().__init__(f"{code}: {msg}")
        self.code = code
        self.msg = msg


# ---------------------------------------------------------------- config


def load_json(path: Path, what: str):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise Fail("E030", f"cannot read {what} {path}: {exc}")


def load_agent_patterns() -> list:
    path = Path(os.environ.get("DOCMETA_AGENTS", BUNDLE / "agents.json"))
    data = load_json(path, "agent patterns")
    return [re.compile(p) for p in data.get("patterns", [])]


class Roster:
    def __init__(self, people: list):
        self.people = {}
        for p in people:
            handle = p["handle"] if p["handle"].startswith("@") else "@" + p["handle"]
            self.people[handle.lower()] = {
                "handle": handle,
                "role": p.get("role", "contributor"),
                "emails": [e.lower() for e in p.get("emails", [])],
                "names": [n.lower() for n in p.get("names", [])],
            }

    def get(self, handle: str):
        return self.people.get(handle.lower())

    def is_maintainer(self, handle: str) -> bool:
        p = self.get(handle)
        return bool(p and p["role"] in MAINTAINER_ROLES)


def find_roster_path(explicit, doc: Path) -> Path:
    if explicit:
        return Path(explicit)
    if os.environ.get("DOCMETA_ROSTER"):
        return Path(os.environ["DOCMETA_ROSTER"])
    return BUNDLE / "maintainers.json"


def load_roster(explicit, doc: Path) -> Roster:
    path = find_roster_path(explicit, doc)
    return Roster(load_json(path, "roster").get("people", []))


# ---------------------------------------------------------------- git


def run(cmd, cwd=None, timeout=10):
    try:
        r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return r.stdout.strip() if r.returncode == 0 else None


def git_root(path: Path):
    out = run(["git", "rev-parse", "--show-toplevel"], cwd=str(path))
    return Path(out).resolve() if out else None


def head_text(path: Path):
    root = git_root(path.parent)
    if not root:
        return None
    rel = path.resolve().relative_to(root).as_posix()
    r = subprocess.run(
        ["git", "show", f"HEAD:{rel}"], cwd=str(root), capture_output=True, text=True
    )
    return r.stdout if r.returncode == 0 else None


# ---------------------------------------------------------------- identity


def identity_candidates(cwd: Path) -> dict:
    """Evidence about the person at the keyboard. No model judgement involved."""
    cwd_s = str(cwd)
    cands = {"emails": [], "names": [], "logins": []}
    for key, cmd in (
        ("emails", ["git", "config", "user.email"]),
        ("names", ["git", "config", "user.name"]),
    ):
        v = run(cmd, cwd=cwd_s)
        if v:
            cands[key].append(v)
    if shutil.which("gh"):
        v = run(["gh", "api", "user", "-q", ".login"], cwd=cwd_s, timeout=8)
        if v:
            cands["logins"].append(v)
    for var in ("GITHUB_ACTOR", "GITHUB_USER"):
        if os.environ.get(var):
            cands["logins"].append(os.environ[var])
    return cands


def resolve_identity(roster: Roster, cands: dict) -> list:
    found = set()
    for p in roster.people.values():
        if any(l.lower() == p["handle"][1:].lower() for l in cands["logins"]):
            found.add(p["handle"])
        if any(e.lower() in p["emails"] for e in cands["emails"]):
            found.add(p["handle"])
        if any(n.lower() in p["names"] for n in cands["names"]):
            found.add(p["handle"])
    return sorted(found)


def is_tty() -> bool:
    return sys.stdin.isatty()


def authorize(user, roster, cwd, attest, need_maintainer, summary):
    """Human-only gate. A TTY answer or an --attest that matches the recognized
    git/gh identity. The agent must have asked the user first (see SKILL.md)."""
    if not user:
        raise Fail("E011", "--user is required")
    person = roster.get(user)
    if not person:
        raise Fail("E011", f"{user} is not in the roster")
    if need_maintainer and person["role"] not in MAINTAINER_ROLES:
        raise Fail("E003", f"{user} is not a maintainer or lead")
    if is_tty():
        print(summary, file=sys.stderr)
        if input(f"Confirm as {person['handle']}? [y/N] ").strip().lower() != "y":
            raise Fail("E022", "not confirmed")
        return person["handle"]
    if attest:
        matches = resolve_identity(roster, identity_candidates(cwd))
        if person["handle"] not in matches:
            raise Fail(
                "E020",
                f"--attest requires the recognized identity to be {person['handle']}; "
                f"recognized: {', '.join(matches) or 'nobody'}",
            )
        return person["handle"]
    raise Fail("E021", "needs a terminal confirmation or --attest after the user confirmed")


# ---------------------------------------------------------------- parsing


class Badge:
    def __init__(self, alt, label, value, color, idx):
        self.alt, self.label, self.value, self.color, self.idx = alt, label, value, color, idx

    def render(self):
        seg = "-".join(
            [self.label.replace(" ", "%20"), self.value.replace("/", "%2F"), self.color]
        )
        return f"![{self.alt}](https://img.shields.io/badge/{seg})"


def parse_badge(line: str, idx: int):
    m = BADGE_RE.match(line)
    if not m:
        return None
    parts = m.group(2).split("-")
    if len(parts) != 3:
        return Badge(m.group(1), unquote(m.group(2)), "", "", idx)
    return Badge(m.group(1), unquote(parts[0]), unquote(parts[1]), parts[2], idx)


def parse_date(s: str):
    try:
        return datetime.datetime.strptime(s.replace("_", " "), "%B %d, %Y").date()
    except ValueError:
        return None


def fmt_date(d: datetime.date) -> str:
    return f"{d:%B} {d.day}, {d.year}"


class Doc:
    def __init__(self, path, text=None):
        self.path = Path(path)
        self.text = text if text is not None else self.path.read_text(encoding="utf-8")
        self.lines = self.text.split("\n")
        self._parse_header()
        self._parse_revisions()

    # header
    def _parse_header(self):
        self.badges, self.hdr_start, self.hdr_end = [], None, None
        for i, line in enumerate(self.lines[:60]):
            if BADGE_RE.match(line):
                self.hdr_start = i
                break
        if self.hdr_start is None:
            return
        j = self.hdr_start
        while j < len(self.lines):
            line = self.lines[j]
            b = parse_badge(line, j)
            if b:
                self.badges.append(b)
                self.hdr_end = j
            elif line.strip():
                break
            j += 1

    def badge(self, label):
        for b in self.badges:
            if b.label == label:
                return b
        return None

    @property
    def legacy(self):
        if any(b.label in LEGACY_LABELS for b in self.badges):
            return True
        return self.phase in ("In_Review", "Implementation_Ready")

    @property
    def phase(self):
        b = self.badge("Design Status") or self.badge("Approval")
        return b.value if b else None

    # revisions
    def _parse_revisions(self):
        self.rows, self.table_ok, self.table_end, self.rev_found = [], False, None, False
        start = None
        for i, line in enumerate(self.lines):
            if REV_HEAD_RE.match(line):
                start = i
                self.rev_found = True
                break
        if start is None:
            return
        i = start + 1
        while i < len(self.lines) and not self.lines[i].startswith("|"):
            if SECTION_RE.match(self.lines[i]) or self.lines[i].startswith("## "):
                return
            i += 1
        header = None
        while i < len(self.lines) and self.lines[i].startswith("|"):
            cells = [c.strip() for c in self.lines[i].strip().strip("|").split("|")]
            if header is None:
                header = [c.lower() for c in cells]
            elif re.match(r"^\|[\s:|-]+\|$", self.lines[i].strip()):
                pass
            else:
                self.rows.append(
                    {
                        "line": i,
                        "cells": cells,
                        "rev": cells[0] if cells else "",
                        "date": cells[1] if len(cells) > 1 else "",
                        "names": [n.strip() for n in cells[2].split(",") if n.strip()]
                        if len(cells) > 2
                        else [],
                        "desc": cells[3] if len(cells) > 3 else "",
                    }
                )
            self.table_end = i
            i += 1
        self.table_ok = header == ["revision", "date", "author", "description"]

    # sections
    def section(self, n: int) -> str:
        out, on = [], False
        for line in self.lines:
            m = SECTION_RE.match(line)
            if m:
                if on:
                    break
                on = int(m.group(1)) == n
            elif line.startswith("## ") and on:
                break
            if on:
                out.append(line)
        return "\n".join(out)

    def requirements(self) -> dict:
        reqs = {}
        for line in self.section(2).split("\n"):
            m = REQ_RE.match(line)
            if m:
                reqs[m.group(1)] = f"{m.group(2)}: {m.group(3)}".strip()
        return reqs

    def body_without_meta(self) -> str:
        skip = {b.idx for b in self.badges}
        if self.rows:
            first = self.rows[0]["line"]
            hs = first
            while hs > 0 and self.lines[hs - 1].startswith("|"):
                hs -= 1
            skip.update(range(hs, self.table_end + 1))
        return "\n".join(l.rstrip() for k, l in enumerate(self.lines) if k not in skip).strip()

    # rewriting
    def with_header(self, values: dict) -> "Doc":
        """values: label -> (value, color) for present badges. Canonical order."""
        new = [
            Badge(ALT[l], l, values[l][0], values[l][1], 0).render()
            for l in ORDER
            if l in values
        ]
        if self.hdr_start is None:
            raise Fail("E001", "no badge header found")
        lines = self.lines[: self.hdr_start] + new + self.lines[self.hdr_end + 1 :]
        return Doc(self.path, "\n".join(lines))

    def header_values(self) -> dict:
        return {b.label: (b.value, b.color) for b in self.badges}


def agent_names_ok(names, patterns):
    bad = [n for n in names if not n.startswith("@") and not any(p.match(n) for p in patterns)]
    return bad


def is_agent(name, patterns):
    return not name.startswith("@") and any(p.match(name) for p in patterns)


def is_signed(row) -> bool:
    return any(n.startswith("@") for n in row["names"])


def id_key(s: str):
    return (s.split("-")[0], int(s.split("-")[1]))


def split_desc(desc: str):
    """Sentence without its 'Affects ...' suffix or final period, and every ID it names."""
    d = desc.strip()
    m = AFFECTS_RE.search(d)
    return (d[: m.start()] if m else d).rstrip("."), ID_RE.findall(d)


def join_desc(text: str, ids) -> str:
    ids = sorted(set(ids), key=id_key)
    if ids and not any(i in text for i in ids):
        return f"{text}. Affects {', '.join(ids)}."
    return f"{text}."


def major(rev: str) -> int:
    return int(rev.split(".")[0])


def prev_major(doc, idx: int) -> int:
    """Major number of the row before rows[idx]; 0 for the first row."""
    return major(doc.rows[idx - 1]["rev"]) if idx > 0 else 0


# ---------------------------------------------------------------- checks


def check_doc(doc: Doc, roster: Roster, patterns, git=False, legacy=False):
    errs, warns = [], []
    E = lambda c, m: errs.append((c, m))
    W = lambda c, m: warns.append((c, m))

    if doc.hdr_start is None:
        E("E001", "no badge header")
        return errs, warns
    if doc.legacy:
        (W if legacy else E)("E002", "header from an earlier dialect; run migrate")
        if legacy:
            return errs, warns
    labels = [b.label for b in doc.badges]
    for b in doc.badges:
        if b.label not in ORDER:
            E("E001", f"unknown badge '{b.label}'")
    if len(set(labels)) != len(labels):
        E("E001", "duplicate badge")
    known = [l for l in labels if l in ORDER]
    if known != sorted(known, key=ORDER.index):
        E("E001", f"badge order must be {', '.join(ORDER)}")
    for l in sorted(REQUIRED - set(labels)):
        E("E001", f"missing badge '{l}'")

    date_b, author_b = doc.badge("Date"), doc.badge("Author")
    phase_b, ai_b = doc.badge("Design Status"), doc.badge("AI")

    if author_b:
        p = roster.get(author_b.value)
        if not p or p["role"] not in MAINTAINER_ROLES:
            E("E003", f"Author {author_b.value} is not a roster maintainer or lead")
    if phase_b and (phase_b.value not in PHASES or phase_b.color != PHASES[phase_b.value]):
        E("E004", f"Design Status must be one of {', '.join(PHASES)} with its color")
    if ai_b and (ai_b.value != "Generated" or ai_b.color != "red"):
        E("E017", "AI badge must be AI-Generated-red")

    # revision history
    if not doc.rev_found or not doc.rows or not doc.table_ok:
        E("E005", "§10 needs a Revision | Date | Author | Description table with rows")
    else:
        prev_v, prev_d = (0, -1), None
        for r in doc.rows:
            m = re.match(r"^(\d+)\.(\d+)$", r["rev"])
            d = parse_date(r["date"])
            if not m or not d:
                E("E006", f"row '{r['rev']}': bad revision or date")
                continue
            v = (int(m.group(1)), int(m.group(2)))
            if v <= prev_v:
                E("E006", f"row {r['rev']}: revision numbers must increase")
            if prev_d and d < prev_d:
                E("E006", f"row {r['rev']}: dates must not decrease")
            prev_v, prev_d = v, d
            for n in agent_names_ok(r["names"], patterns):
                E("E007", f"row {r['rev']}: '{n}' is not an @handle or a known agent name")
            for n in r["names"]:
                if n.startswith("@") and not roster.get(n):
                    E("E011", f"row {r['rev']}: {n} is not in the roster")
            if not r["names"]:
                E("E007", f"row {r['rev']}: empty Author cell")
        first = parse_date(doc.rows[0]["date"])
        if date_b and first and parse_date(date_b.value) != first:
            E("E008", f"Date badge {date_b.value} != creation date {doc.rows[0]['date']} (first revision row)")
        unsigned = [r["rev"] for r in doc.rows if not is_signed(r)]
        if unsigned:
            if doc.phase in ACCEPTED:
                E("E015", f"unsigned revision rows: {', '.join(unsigned)}")
            else:
                W("W001", f"unsigned revision rows: {', '.join(unsigned)}")

    # phase rules
    if doc.phase in ACCEPTED and ai_b:
        E("E010", f"AI-generated doc cannot be {doc.phase}")

    if git:
        base_text = head_text(doc.path)
        if base_text is not None:
            base = Doc(doc.path, base_text)
            doc_contents = [(r["rev"], r["date"], tuple(r["names"]), r["desc"]) for r in doc.rows]
            base_contents = [(r["rev"], r["date"], tuple(r["names"]), r["desc"]) for r in base.rows]
            if base.hdr_start is not None and not base.legacy:
                if base.badge("AI") and not ai_b:
                    if len(doc.rows) > len(base.rows):
                        new_rows = doc.rows[len(base.rows):]
                    else:
                        new_rows = [r for r, c in zip(doc.rows, doc_contents) if c not in base_contents] or [doc.rows[-1]]
                    ok = any(
                        r["names"]
                        and all(n.startswith("@") for n in r["names"])
                        and roster.is_maintainer(r["names"][0])
                        for r in new_rows
                    )
                    if not ok or any(
                        is_agent(n, patterns) for r in new_rows for n in r["names"]
                    ):
                        E("E013", "AI badge removed without a human-only maintainer row and no agent row")
            revision_updated = (
                len(doc.rows) > len(base.rows)
                or (len(doc.rows) == len(base.rows) and doc_contents and base_contents and doc_contents[-1] != base_contents[-1])
                or (len(doc.rows) < len(base.rows) and doc_contents != base_contents)
            )
            if base.body_without_meta() != doc.body_without_meta() and not revision_updated:
                E("E012", "body changed without updating the revision row")
            if base.rows and doc.rows and parse_date(base.rows[0]["date"]) != parse_date(doc.rows[0]["date"]):
                E("E009", f"creation date changed from {base.rows[0]['date']} to {doc.rows[0]['date']}")
    return errs, warns


# ---------------------------------------------------------------- doc ops


def synced(doc: Doc) -> Doc:
    """Set the Date badge to the creation date (the first revision row's date)."""
    vals = doc.header_values()
    if doc.rows:
        d = parse_date(doc.rows[0]["date"])
        if d:
            vals["Date"] = (fmt_date(d).replace(" ", "_"), "blue")
    return doc.with_header(vals)


def base_doc(doc: Doc):
    text = head_text(doc.path)
    return Doc(doc.path, text) if text is not None else None


def req_delta(doc: Doc, base):
    cur, old = doc.requirements(), (base.requirements() if base else {})
    changed = sorted(
        {i for i in cur if i not in old or old[i] != cur[i]} | {i for i in old if i not in cur},
        key=id_key,
    )
    arch = base is not None and base.section(4).strip() != doc.section(4).strip()
    return changed, arch


def next_version(doc: Doc, base, major_needed: bool) -> str:
    last = doc.rows[-1]["rev"] if doc.rows else None
    if last is None:
        return "1.0"
    lm, ln = map(int, last.split("."))
    if not major_needed:
        return f"{lm}.{ln + 1}"
    base_last = base.rows[-1]["rev"] if base and base.rows else None
    bm = int(base_last.split(".")[0]) if base_last else 0
    return f"{lm}.{ln + 1}" if lm > bm else f"{bm + 1}.0"


def add_row(doc: Doc, names: list, desc: str) -> Doc:
    if not doc.rows or doc.table_end is None:
        raise Fail("E005", "§10 table missing")
    base = base_doc(doc)
    changed, arch = req_delta(doc, base)
    need_major = bool(changed) or arch
    if changed and not any(i in desc for i in changed):
        desc = f"{desc.rstrip('.')}. Affects {', '.join(changed)}."
    ver = next_version(doc, base, need_major)
    row = f"| {ver} | {fmt_date(datetime.date.today())} | {', '.join(names)} | {desc} |"
    lines = doc.lines[: doc.table_end + 1] + [row] + doc.lines[doc.table_end + 1 :]
    out = Doc(doc.path, "\n".join(lines))
    vals = out.header_values()
    if need_major and vals.get("Design Status", ("",))[0] in ACCEPTED:
        vals["Design Status"] = ("Draft", PHASES["Draft"])
    return synced(out.with_header(vals))


def amend_row(doc: Doc, names: list, desc: str | None, row_id: str | None = None) -> Doc:
    if not doc.rows or doc.table_end is None:
        raise Fail("E005", "§10 table missing")
    if row_id:
        target_idx = None
        for idx, r in enumerate(doc.rows):
            if r["rev"] == row_id:
                target_idx = idx
                break
        if target_idx is None:
            raise Fail("E023", f"no row with revision {row_id}")
    else:
        target_idx = len(doc.rows) - 1

    target_row = doc.rows[target_idx]

    if is_signed(target_row) and not any(n.startswith("@") for n in names):
        raise Fail(
            "E024",
            f"cannot amend signed revision row {target_row['rev']} with an agent; "
            "authorize with --user on that row",
        )

    merged_names = list(target_row["names"])
    for n in names:
        if n not in merged_names:
            if n.startswith("@"):
                merged_names.insert(0, n)
            else:
                merged_names.append(n)
    if not merged_names:
        raise Fail("E007", "empty Author cell")

    # The row keeps the IDs it already records; the version is relative to the
    # row before it, so amending across commits does not bump it twice.
    old_text, ids = split_desc(target_row["desc"])
    if desc is not None and desc.strip():
        text, given = split_desc(desc)
        ids += given
    else:
        text = old_text

    changed, arch = req_delta(doc, base_doc(doc))
    need_major = bool(changed) or arch
    final_desc = join_desc(text, ids + changed)

    pm = prev_major(doc, target_idx)
    ver = f"{pm + 1}.0" if need_major and major(target_row["rev"]) <= pm else target_row["rev"]

    # The first row's date is the creation date and never changes.
    date = target_row["date"] if target_idx == 0 else fmt_date(datetime.date.today())
    row_line = f"| {ver} | {date} | {', '.join(merged_names)} | {final_desc} |"

    lines = list(doc.lines)
    lines[target_row["line"]] = row_line
    out = Doc(doc.path, "\n".join(lines))
    vals = out.header_values()
    if need_major and vals.get("Design Status", ("",))[0] in ACCEPTED:
        vals["Design Status"] = ("Draft", PHASES["Draft"])
    return synced(out.with_header(vals))


def consolidate_rows(
    doc: Doc,
    from_rev: str | None = None,
    to_rev: str | None = None,
    names: list | None = None,
    desc: str | None = None,
) -> Doc:
    if not doc.rows or doc.table_end is None:
        raise Fail("E005", "§10 table missing")

    names = names or []

    if from_rev:
        start_idx = None
        for i, r in enumerate(doc.rows):
            if r["rev"] == from_rev:
                start_idx = i
                break
        if start_idx is None:
            raise Fail("E023", f"no row with revision {from_rev}")
    else:
        unsigned_indices = [i for i, r in enumerate(doc.rows) if not is_signed(r)]
        if not unsigned_indices:
            raise Fail(
                "E023",
                "no unsigned revision rows to consolidate; specify --from-rev to consolidate signed rows",
            )
        start_idx = unsigned_indices[0]

    if to_rev:
        end_idx = None
        for i, r in enumerate(doc.rows):
            if r["rev"] == to_rev:
                end_idx = i
                break
        if end_idx is None:
            raise Fail("E023", f"no row with revision {to_rev}")
    else:
        end_idx = len(doc.rows) - 1

    if start_idx > end_idx:
        raise Fail(
            "E023",
            f"--from-rev {doc.rows[start_idx]['rev']} is after --to-rev {doc.rows[end_idx]['rev']}",
        )

    target_rows = doc.rows[start_idx : end_idx + 1]

    if any(is_signed(r) for r in target_rows) and not any(n.startswith("@") for n in names):
        raise Fail("E024", "cannot consolidate signed revision rows without --user authorization")

    if len(target_rows) == 1:
        return amend_row(doc, names, desc, row_id=target_rows[0]["rev"])

    merged_names = []
    for r in target_rows:
        for n in r["names"]:
            if n not in merged_names:
                merged_names.append(n)
    for n in names:
        if n not in merged_names:
            if n.startswith("@"):
                merged_names.insert(0, n)
            else:
                merged_names.append(n)

    descs, ids = [], []
    for r in target_rows:
        d, i = split_desc(r["desc"])
        ids += i
        if d and d not in descs:
            descs.append(d)
    if desc is not None and desc.strip():
        text, given = split_desc(desc)
        ids += given
    else:
        text = "; ".join(descs) if descs else "Consolidated revisions"

    changed, arch = req_delta(doc, base_doc(doc))
    need_major = bool(changed) or arch
    final_desc = join_desc(text, ids + changed)

    ver = target_rows[0]["rev"]
    pm = prev_major(doc, start_idx)
    if (need_major or any(major(r["rev"]) > pm for r in target_rows)) and major(ver) <= pm:
        ver = f"{pm + 1}.0"

    # The first row's date is the creation date and never changes.
    date = target_rows[0]["date"] if start_idx == 0 else fmt_date(datetime.date.today())
    row_line = f"| {ver} | {date} | {', '.join(merged_names)} | {final_desc} |"

    first_line = target_rows[0]["line"]
    last_line = target_rows[-1]["line"]
    new_lines = doc.lines[:first_line] + [row_line] + doc.lines[last_line + 1 :]
    out = Doc(doc.path, "\n".join(new_lines))
    vals = out.header_values()
    if need_major and vals.get("Design Status", ("",))[0] in ACCEPTED:
        vals["Design Status"] = ("Draft", PHASES["Draft"])
    return synced(out.with_header(vals))


def set_phase(doc: Doc, phase: str) -> Doc:
    vals = doc.header_values()
    vals["Design Status"] = (phase, PHASES[phase])
    return doc.with_header(vals)


EDGES = {
    ("Draft", "Ready"),
    ("Ready", "Shipped"),
    ("Ready", "Draft"),
    ("Shipped", "Draft"),
    ("Draft", "Stale"),
    ("Ready", "Stale"),
    ("Shipped", "Stale"),
    ("Stale", "Draft"),
}


def write(doc: Doc):
    doc.path.write_text(doc.text, encoding="utf-8")


# ---------------------------------------------------------------- commands


def load(args):
    doc = Doc(args.doc)
    return doc, load_roster(getattr(args, "roster", None), doc.path.resolve())


def cmd_check(a):
    doc, roster = load(a)
    errs, warns = check_doc(doc, roster, load_agent_patterns(), git=a.git, legacy=a.legacy)
    for c, m in warns:
        print(f"warning {c}: {m}", file=sys.stderr)
    for c, m in errs:
        print(f"error {c}: {m}", file=sys.stderr)
    return 1 if errs else 0


def cmd_amend(a):
    doc, roster = load(a)
    patterns = load_agent_patterns()
    names = []
    if getattr(a, "user", None):
        names.append(
            authorize(a.user, roster, doc.path.resolve().parent, a.attest, False,
                      f"Amend revision row in {doc.path.name}")
        )
    if getattr(a, "agent", None):
        if "@" in a.agent or not any(p.match(a.agent) for p in patterns):
            raise Fail("E007", f"'{a.agent}' is not a known agent name")
        names.append(a.agent)
    write(amend_row(doc, names, getattr(a, "desc", None), row_id=getattr(a, "row", None)))
    return 0


def cmd_consolidate(a):
    doc, roster = load(a)
    patterns = load_agent_patterns()
    names = []
    if getattr(a, "user", None):
        names.append(
            authorize(a.user, roster, doc.path.resolve().parent, a.attest, False,
                      f"Consolidate revision rows in {doc.path.name}")
        )
    if getattr(a, "agent", None):
        if "@" in a.agent or not any(p.match(a.agent) for p in patterns):
            raise Fail("E007", f"'{a.agent}' is not a known agent name")
        names.append(a.agent)
    from_rev = getattr(a, "from_rev", None)
    to_rev = getattr(a, "to_rev", None)
    write(consolidate_rows(doc, from_rev=from_rev, to_rev=to_rev, names=names, desc=getattr(a, "desc", None)))
    return 0


def cmd_rev(a):
    if getattr(a, "consolidate", False):
        return cmd_consolidate(a)
    if getattr(a, "amend", False):
        return cmd_amend(a)
    if not getattr(a, "desc", None):
        raise Fail("E007", "--desc is required when adding a new revision row")
    doc, roster = load(a)
    patterns = load_agent_patterns()
    if a.agent and ("@" in a.agent or not any(p.match(a.agent) for p in patterns)):
        raise Fail("E007", f"'{a.agent}' is not a known agent name")
    if not (a.user or a.agent):
        raise Fail("E007", "give --agent NAME or --user @handle")
    if doc.rows and not is_signed(doc.rows[-1]):
        raise Fail(
            "E025",
            f"revision {doc.rows[-1]['rev']} is not signed off; amend it, "
            "consolidate the unsigned rows, or have a human sign it first",
        )
    names = []
    if a.user:
        names.append(
            authorize(a.user, roster, doc.path.resolve().parent, a.attest, False,
                      f"Add revision row to {doc.path.name}: {a.desc}")
        )
    if a.agent:
        names.append(a.agent)
    write(add_row(doc, names, a.desc))
    return 0


def cmd_sign(a):
    doc, roster = load(a)
    todo = [r for r in doc.rows if (r["rev"] == a.row if a.row else not is_signed(r))]
    if not todo:
        raise Fail("E023", "no matching unsigned row")
    summary = "Sign off as reviewer of:\n" + "\n".join(
        f"  {r['rev']} {r['date']} {', '.join(r['names'])}: {r['desc']}" for r in todo
    )
    user = authorize(a.user, roster, doc.path.resolve().parent, a.attest, False, summary)
    lines = list(doc.lines)
    for r in todo:
        if user in r["names"]:
            continue
        cells = list(r["cells"])
        cells[2] = ", ".join([user] + r["names"])
        lines[r["line"]] = "| " + " | ".join(cells) + " |"
    write(Doc(doc.path, "\n".join(lines)))
    return 0


def precheck(doc, roster):
    errs, _ = check_doc(doc, roster, load_agent_patterns(), git=True)
    if errs:
        raise Fail(errs[0][0], "; ".join(f"{c} {m}" for c, m in errs))


def cmd_ready(a):
    doc, roster = load(a)
    if doc.phase != "Draft":
        raise Fail("E040", f"ready needs Draft, found {doc.phase}")
    if doc.badge("AI"):
        raise Fail("E010", "AI badge present; a maintainer must run unset-ai first")
    precheck(doc, roster)
    unsigned = [r["rev"] for r in doc.rows if not is_signed(r)]
    if unsigned:
        raise Fail("E015", f"unsigned revision rows: {', '.join(unsigned)}")
    authorize(a.user, roster, doc.path.resolve().parent, a.attest, True,
              f"Mark {doc.path.name} Ready")
    write(set_phase(doc, "Ready"))
    return 0


def transition(a, src, dst, summary):
    doc, roster = load(a)
    if (doc.phase, dst) not in EDGES or (src and doc.phase not in src):
        raise Fail("E040", f"{doc.phase} -> {dst} is not allowed")
    authorize(a.user, roster, doc.path.resolve().parent, a.attest, True,
              f"{summary} {doc.path.name}")
    write(set_phase(doc, dst))
    return 0


def cmd_reopen(a):
    return transition(a, {"Stale"}, "Draft", "Reopen as Draft:")


def cmd_ship(a):
    return transition(a, {"Ready"}, "Shipped", "Mark Shipped (implemented):")


def cmd_mark_stale(a):
    return transition(a, {"Draft", "Ready", "Shipped"}, "Stale", "Mark Stale:")


def cmd_unset_ai(a):
    doc, roster = load(a)
    if not doc.badge("AI"):
        raise Fail("E040", "no AI badge")
    user = authorize(a.user, roster, doc.path.resolve().parent, a.attest, True,
                     f"Take ownership of {doc.path.name} and remove the AI-generated mark")
    vals = doc.header_values()
    vals.pop("AI")
    out = doc.with_header(vals)
    write(add_row(out, [user], "Removed AI-generated mark after human review."))
    return 0


def cmd_gate(a):
    doc, roster = load(a)
    errs, _ = check_doc(doc, roster, load_agent_patterns(), git=True)
    for c, m in errs:
        print(f"error {c}: {m}", file=sys.stderr)
    if doc.phase not in ACCEPTED:
        print(f"error E040: phase is {doc.phase}, need Ready or Shipped", file=sys.stderr)
        return 1
    if doc.badge("AI"):
        print("error E010: AI badge present", file=sys.stderr)
        return 1
    return 1 if errs else 0


def cmd_status(a):
    doc = Doc(a.doc)
    out = {
        "phase": doc.phase if not doc.legacy else "Legacy",
        "label": PHASE_LABELS.get(doc.phase, "Design Legacy"),
        "ai_generated": bool(doc.badge("AI")),
        "author": doc.badge("Author").value if doc.badge("Author") else None,
        "legacy": doc.legacy,
        "unsigned_rows": [r["rev"] for r in doc.rows if not is_signed(r)],
    }
    print(json.dumps(out, indent=2) if a.json else " ".join(f"{k}={v}" for k, v in out.items()))
    return 0


def cmd_whoami(a):
    roster = load_roster(a.roster, Path(a.cwd or "."))
    cands = identity_candidates(Path(a.cwd or "."))
    matches = resolve_identity(roster, cands)
    print(json.dumps({"matches": matches, "evidence": cands}, indent=2))
    return 0 if len(matches) == 1 else (2 if not matches else 3)


def cmd_new(a):
    root = Path(a.repo)
    roster = load_roster(a.roster, root / "documentation" / "x")
    if not roster.is_maintainer(a.user):
        raise Fail("E003", f"{a.user} is not a roster maintainer or lead")
    project, slug = a.locator.split("/", 1)
    out = root / "documentation" / project / f"{slug}-design.md"
    if out.exists():
        raise Fail("E050", f"{out} exists")
    tpl = Path(a.template) if a.template else BUNDLE / "design-template.md"
    doc = Doc(tpl)
    if doc.hdr_start is None or not doc.rows:
        raise Fail("E050", "template has no badge header or revision table")
    patterns = load_agent_patterns()
    if a.ai:
        if not a.agent or not any(p.match(a.agent) for p in patterns):
            raise Fail("E007", "--ai needs --agent with a known agent name")
        names = [a.agent]
    else:
        names = [roster.get(a.user)["handle"]]
    today = fmt_date(datetime.date.today())
    vals = {
        "Date": (today.replace(" ", "_"), "blue"),
        "Author": (roster.get(a.user)["handle"], "blueviolet"),
        "Design Status": ("Draft", PHASES["Draft"]),
    }
    if a.ai:
        vals["AI"] = ("Generated", "red")
    new = doc.with_header(vals)
    lines = list(new.lines)
    r = new.rows[0]
    lines[r["line"]] = f"| 1.0 | {today} | {', '.join(names)} | Initial design document. |"
    for i, l in enumerate(lines):
        if l.startswith("# "):
            lines[i] = f"# {a.title or slug} ({slug})"
            break
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines), encoding="utf-8")
    print(out)
    return 0


def iter_docs(paths):
    for p in paths:
        p = Path(p)
        if p.is_dir():
            for f in sorted(p.rglob("*-design*.md")):
                if "research" not in f.parts and re.search(r"-design(-doc)?\.md$", f.name):
                    yield f
        else:
            yield p


def old_phase(doc: Doc) -> str:
    for label in ("Design Status", "Approval", "Doc Status", "status"):
        b = doc.badge(label)
        if b:
            return b.value
    return "?"


def migrate_one(doc: Doc, roster: Roster):
    if not doc.legacy:
        first = parse_date(doc.rows[0]["date"]) if doc.rows else None
        date_b = doc.badge("Date")
        if first and date_b and parse_date(date_b.value) != first:
            return synced(doc), "Date set to creation date"
        return None, "already migrated"
    vals = {}
    for b in doc.badges:
        if b.label == "Date":
            vals["Date"] = (b.value, "blue")
        elif b.label == "Author":
            vals["Author"] = (b.value, b.color)
        elif b.label == "AI":
            vals["AI"] = (b.value, b.color)
    if "Date" not in vals or "Author" not in vals:
        return None, "missing Date or Author badge"
    # Preserve recognized lifecycle states; older status dialects require re-review.
    # Interim In_Review/Implementation_Ready headers map to Draft/Ready.
    old_status = doc.badge("Design Status") or doc.badge("Approval")
    if old_status:
        phase = LEGACY_PHASES.get(
            old_status.value,
            old_status.value if old_status.value in PHASES else "Stale",
        )
    else:
        phase = "Stale"
    vals["Design Status"] = (phase, PHASES[phase])
    new = synced(doc.with_header(vals))
    note = "ok"
    if not roster.is_maintainer(vals["Author"][0]):
        note = f"warning: Author {vals['Author'][0]} not in roster"
    return new, note


def cmd_migrate(a):
    roster = load_roster(a.roster, Path(a.paths[0]).resolve())
    n = 0
    for f in iter_docs(a.paths):
        doc = Doc(f)
        new, note = migrate_one(doc, roster)
        after = Doc(f, new.text).phase if new else doc.phase
        print(f"{f}: {old_phase(doc)} -> {after} ({note})")
        if new:
            n += 1
            if a.write:
                write(new)
    print(f"{'wrote' if a.write else 'would write'} {n} doc(s)")
    return 0


# ---------------------------------------------------------------- main


def build_parser():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)

    def add(name, fn, doc=True, human=False):
        sp = sub.add_parser(name)
        if doc:
            sp.add_argument("doc")
        sp.add_argument("--roster")
        if human:
            sp.add_argument("--user")
            sp.add_argument("--attest", action="store_true")
        sp.set_defaults(fn=fn)
        return sp

    sp = add("check", cmd_check)
    sp.add_argument("--git", action="store_true")
    sp.add_argument("--legacy", action="store_true")
    sp = add("rev", cmd_rev, human=True)
    sp.add_argument("--agent")
    sp.add_argument("--desc")
    sp.add_argument("--amend", action="store_true", help="Amend the last revision row (required while it is unsigned)")
    sp.add_argument("--consolidate", action="store_true", help="Consolidate revision rows into one")
    sp.add_argument("--from-rev", dest="from_rev", help="Starting revision for consolidation")
    sp.add_argument("--to-rev", dest="to_rev", help="Ending revision for consolidation")
    sp.add_argument("--row", help="Target revision row for amend")
    sp = add("amend", cmd_amend, human=True)
    sp.add_argument("--agent")
    sp.add_argument("--desc")
    sp.add_argument("--row", help="Target revision row for amend")
    sp = add("consolidate", cmd_consolidate, human=True)
    sp.add_argument("--agent")
    sp.add_argument("--desc")
    sp.add_argument("--from-rev", dest="from_rev", help="Starting revision for consolidation")
    sp.add_argument("--to-rev", dest="to_rev", help="Ending revision for consolidation")
    sp = add("sign", cmd_sign, human=True)
    sp.add_argument("--row")
    add("ready", cmd_ready, human=True)
    add("ship", cmd_ship, human=True)
    add("reopen", cmd_reopen, human=True)
    add("mark-stale", cmd_mark_stale, human=True)
    add("unset-ai", cmd_unset_ai, human=True)
    sp = add("gate", cmd_gate)
    sp.add_argument("stage", choices=["implement"])
    sp = add("status", cmd_status)
    sp.add_argument("--json", action="store_true")
    sp = add("whoami", cmd_whoami, doc=False)
    sp.add_argument("--cwd")
    sp = add("new", cmd_new, doc=False)
    sp.add_argument("locator")
    sp.add_argument("--user", required=True)
    sp.add_argument("--repo", required=True)
    sp.add_argument("--template")
    sp.add_argument("--title")
    sp.add_argument("--ai", action="store_true")
    sp.add_argument("--agent")
    sp = add("migrate", cmd_migrate, doc=False)
    sp.add_argument("paths", nargs="+")
    sp.add_argument("--write", action="store_true")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return args.fn(args)
    except Fail as exc:
        print(f"error {exc.code}: {exc.msg}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
