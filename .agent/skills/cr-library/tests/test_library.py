"""Run: python3 -m unittest discover -s skills/cr-library/tests"""

import contextlib
import csv
import http.server
import io
import json
import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import library as lib  # noqa: E402

for var in ("no_proxy", "NO_PROXY"):
    os.environ[var] = ",".join(x for x in (os.environ.get(var, ""), "127.0.0.1", "localhost") if x)


def entry(kind, key, **fields):
    body = ",\n".join(f"  {k} = {{{v}}}" for k, v in fields.items())
    return f"@{kind}{{{key},\n{body}\n}}\n"


PAPER = dict(
    citeauthor="Smith et al.", worktype="journal", author="Smith, A. and Lee, B.",
    title="Kalman Filters on Manifolds", year="2020", doi="10.1/X",
)
PAPER_NAME = "Smith-et-al_2020_Kalman-Filters-on-Manifolds.pdf"


def run(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = lib.main([str(a) for a in argv])
    return code, out.getvalue(), err.getvalue()


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.repo = self.root / "repo"
        self.repo.mkdir()
        self.out = self.root / "lib"

    def topic(self, slug, date, bib, project="p", repo=None):
        d = (repo or self.repo) / "documentation" / project / "research"
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{slug}.json").write_text(json.dumps(
            {"slug": slug, "idea": "x", "date": date, "prior_research_files": [], "queries": [], "evidence": []}
        ))
        (d / f"{slug}.bib").write_text(bib)
        return d

    def build(self, *extra, repo=None, fetch=False):
        args = [repo or self.repo, "--out", self.out, *extra]
        if not fetch:
            args.append("--no-fetch")
        return run(*args)

    def index(self):
        with (self.out / "index.csv").open(newline="") as fh:
            return {r["id"]: r for r in csv.DictReader(fh)}

    def files(self):
        return sorted(p.relative_to(self.out).as_posix() for p in self.out.rglob("*") if p.is_file())


class Placement(Base):
    def test_dedup_across_topics(self):
        a = self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        (a / "Smith2020.pdf").write_bytes(b"%PDF-a")
        self.topic("b", "2026-02-01", entry("article", "Smith2020b", **{**PAPER, "doi": "https://doi.org/10.1/x"}), project="q")
        code, out, _ = self.build()
        self.assertEqual(code, 0, out)
        self.assertEqual(self.files(), [f"a/{PAPER_NAME}", "index.csv"])
        row = self.index()["doi:10.1/x"]
        self.assertEqual(row["status"], "local")
        self.assertEqual(row["topics"], "repo/p/a; repo/q/b")
        self.assertEqual(row["bib_keys"], "Smith2020; Smith2020b")

    def test_same_key_different_works(self):
        a = self.topic("a", "2026-01-01", entry("article", "Jones2019", **{**PAPER, "title": "X", "doi": "10.1/a"}))
        b = self.topic("b", "2026-02-01", entry("article", "Jones2019", **{**PAPER, "title": "Y", "doi": "10.1/b"}), project="q")
        (a / "Jones2019.pdf").write_bytes(b"%PDF-x")
        (b / "Jones2019.pdf").write_bytes(b"%PDF-y")
        self.build()
        self.assertEqual(self.files(), ["a/Smith-et-al_2020_X.pdf", "b/Smith-et-al_2020_Y.pdf", "index.csv"])
        self.assertEqual(len(self.index()), 2)

    def test_second_run_is_a_no_op(self):
        a = self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        (a / "Smith2020.pdf").write_bytes(b"%PDF-a")
        self.build()
        before = (self.out / "index.csv").read_bytes()
        mtime = (self.out / "index.csv").stat().st_mtime_ns
        code, out, _ = self.build()
        self.assertEqual(code, 0)
        self.assertNotIn("copy:", out)
        self.assertEqual((self.out / "index.csv").read_bytes(), before)
        self.assertEqual((self.out / "index.csv").stat().st_mtime_ns, mtime)

    def test_placement_never_moves(self):
        b = self.topic("b", "2026-02-01", entry("article", "Smith2020", **PAPER))
        (b / "Smith2020.pdf").write_bytes(b"%PDF-a")
        self.build()
        a = self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        (a / "Smith2020.pdf").write_bytes(b"%PDF-a")
        self.build()
        self.assertEqual(self.files(), [f"b/{PAPER_NAME}", "index.csv"])
        self.assertEqual(self.index()["doi:10.1/x"]["topics"], "repo/p/a; repo/p/b")

    def test_deleted_file_is_restored_in_place(self):
        a = self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        (a / "Smith2020.pdf").write_bytes(b"%PDF-a")
        self.build()
        (self.out / "a" / PAPER_NAME).unlink()
        _, out, _ = self.build()
        self.assertIn("copy:", out)
        self.assertTrue((self.out / "a" / PAPER_NAME).is_file())

    def test_uncited_document_is_kept_and_reported(self):
        self.topic("a", "2026-01-01", entry("misc", "Other", citeauthor="O", worktype="website", author="O",
                                            title="Other", year="2024"))
        b = self.topic("b", "2026-02-01", entry("article", "Smith2020", **PAPER))
        (b / "Smith2020.pdf").write_bytes(b"%PDF-a")
        self.build()
        (b / "b.json").unlink()
        (b / "b.bib").unlink()
        _, out, _ = self.build()
        self.assertIn(f"orphan: b/{PAPER_NAME}", out)
        self.assertTrue((self.out / "b" / PAPER_NAME).is_file())
        self.assertEqual(self.index()["doi:10.1/x"]["topics"], "")

    def test_names_have_no_spaces(self):
        a = self.topic("a", "2026-01-01", entry(
            "article", "Muller2021", citeauthor=r'M{\"u}ller', worktype="journal", author="M",
            title=r'{\"U}ber {K}alman: a/b test? \& more', year="2021", doi="10.1/m",
        ))
        (a / "Muller2021.PDF").write_bytes(b"%PDF-m")
        self.build()
        self.assertIn("a/Muller_2021_Uber-Kalman-a-b-test-more.pdf", self.files())
        self.assertTrue(all(" " not in f for f in self.files()))

    def test_name_clash_appends_key(self):
        a = self.topic("a", "2026-01-01", entry("article", "S1", **PAPER)
                       + entry("article", "S2", **{**PAPER, "doi": "10.1/other"}))
        (a / "S1.pdf").write_bytes(b"%PDF-1")
        (a / "S2.pdf").write_bytes(b"%PDF-2")
        self.build()
        self.assertEqual(self.files(), [f"a/{PAPER_NAME}", f"a/{PAPER_NAME[:-4]}_S2.pdf", "index.csv"])

    def test_identical_content_is_stored_once(self):
        a = self.topic("a", "2026-01-01", entry("article", "S1", **PAPER)
                       + entry("article", "S2", **{**PAPER, "title": "Copy", "doi": "10.1/other"}))
        (a / "S1.pdf").write_bytes(b"%PDF-same")
        (a / "S2.pdf").write_bytes(b"%PDF-same")
        self.build()
        self.assertEqual(self.files(), [f"a/{PAPER_NAME}", "index.csv"])
        self.assertEqual({r["file"] for r in self.index().values()}, {f"a/{PAPER_NAME}"})

    def test_repositories_share_a_library(self):
        a = self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        (a / "Smith2020.pdf").write_bytes(b"%PDF-a")
        repo2 = self.root / "repo2"
        self.topic("c", "2025-01-01", entry("article", "S", **PAPER)
                   + entry("misc", "Only2", citeauthor="T", worktype="website", author="T", title="T", year="2024"),
                   project="x", repo=repo2)
        self.build()
        self.build(repo=repo2)
        self.build()
        rows = self.index()
        self.assertEqual(rows["doi:10.1/x"]["topics"], "repo2/x/c; repo/p/a")
        self.assertEqual(rows["doi:10.1/x"]["file"], f"a/{PAPER_NAME}")
        self.assertEqual(rows["title:t:2024"]["topics"], "repo2/x/c")

    def test_dry_run_writes_nothing(self):
        a = self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        (a / "Smith2020.pdf").write_bytes(b"%PDF-a")
        code, out, _ = self.build("--dry-run")
        self.assertEqual(code, 0)
        self.assertIn(f"copy: {a / 'Smith2020.pdf'} -> a/{PAPER_NAME}", out)
        self.assertFalse(self.out.exists())

    def test_guards(self):
        self.topic("a", "2026-01-01", entry("article", "Smith2020", **PAPER))
        inside = self.repo / "lib"
        self.assertEqual(run(self.repo, "--out", inside)[0], 2)
        self.assertFalse(inside.exists())
        empty = self.root / "empty"
        empty.mkdir()
        self.assertEqual(run(empty, "--out", self.out)[0], 1)
        with mock.patch.dict(os.environ, {"CR_LIBRARY": ""}):
            self.assertEqual(run(self.repo)[0], 2)


class Handler(http.server.BaseHTTPRequestHandler):
    hits: list = []

    def do_GET(self):
        Handler.hits.append(self.path)
        if self.path == "/slow.pdf":
            time.sleep(0.5)
        if self.path.endswith(".pdf"):
            body, ctype = b"%PDF-1.4 " + self.path.encode() + (b"x" * 4096 if "big" in self.path else b""), "application/pdf"
        else:
            body, ctype = b"<html>landing</html>", "text/html"
        try:
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except OSError:
            pass

    def log_message(self, *args):
        pass


class Server(http.server.ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        pass


class Fetch(Base):
    def setUp(self):
        super().setUp()
        Handler.hits = []
        self.server = Server(("127.0.0.1", 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"

    def research(self):
        u = self.base
        web = dict(worktype="website", urldate="2026-10-01", year="2024")
        bib = "".join([
            entry("misc", "Doc", citeauthor="ST", author="ST", title="Pin Datasheet", url=f"{u}/doc.pdf", **web),
            entry("misc", "Page", citeauthor="ST", author="ST", title="Bus Manual", url=f"{u}/page", **web),
            entry("misc", "Paid", citeauthor="IEC", author="IEC", title="Safety Spec", url=f"{u}/paid.pdf",
                  access="restricted", **web),
            entry("misc", "Big", citeauthor="B", author="B", title="Big", url=f"{u}/big.pdf", **web),
            entry("misc", "Slow", citeauthor="W", author="W", title="Slow", url=f"{u}/slow.pdf", **web),
            entry("software", "Crate", citeauthor="C", author="C", title="Crate", url=f"{u}/crate.pdf",
                  worktype="software", urldate="2026-10-01", year="2024"),
        ])
        return self.topic("a", "2026-01-01", bib)

    def status(self):
        return {r["bib_keys"]: (r["status"], r["file"]) for r in self.index().values()}

    def test_statuses(self):
        d = self.research()
        before = sorted(p.name for p in d.iterdir())
        with mock.patch.object(lib, "FETCH_MAX", 1024), mock.patch.object(lib, "FETCH_TIMEOUT", 0.2):
            code, out, _ = self.build(fetch=True)
        self.assertEqual(code, 0, out)
        s = self.status()
        self.assertEqual(s["Doc"], ("fetched", "a/ST_2024_Pin-Datasheet.pdf"))
        self.assertTrue((self.out / "a" / "ST_2024_Pin-Datasheet.pdf").read_bytes().startswith(b"%PDF-"))
        self.assertEqual(s["Page"], ("link", ""))
        self.assertEqual(s["Paid"], ("restricted", ""))
        self.assertEqual(s["Big"], ("link", ""))
        self.assertEqual(s["Slow"], ("link", ""))
        self.assertEqual(s["Crate"], ("link", ""))
        self.assertNotIn("/paid.pdf", Handler.hits)
        self.assertNotIn("/crate.pdf", Handler.hits)
        self.assertEqual(sorted(p.name for p in d.iterdir()), before)

    def test_fetched_file_is_not_fetched_again(self):
        self.research()
        self.build(fetch=True)
        Handler.hits = []
        self.build(fetch=True)
        self.assertNotIn("/doc.pdf", Handler.hits)
        self.assertEqual(self.status()["Doc"][0], "fetched")

    def test_no_fetch_makes_no_requests(self):
        self.research()
        self.build()
        self.assertEqual(Handler.hits, [])
        self.assertEqual(self.status()["Doc"], ("link", ""))


if __name__ == "__main__":
    unittest.main()
