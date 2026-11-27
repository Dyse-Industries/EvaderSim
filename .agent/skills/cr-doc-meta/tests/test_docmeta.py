"""Tests for docmeta.py. Run: python3 -m unittest discover -s skills/cr-doc-meta/tests"""

import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "skills" / "cr-doc-meta" / "scripts"))
import docmeta  # noqa: E402

ROSTER = {
    "people": [
        {"handle": "@Lead", "role": "lead", "emails": ["lead@x.org"], "names": ["Lead One"]},
        {"handle": "@Maint", "role": "maintainer", "emails": ["m@x.org"], "names": []},
        {"handle": "@Rev", "role": "contributor", "emails": ["r@x.org"], "names": []},
    ]
}
AGENT = "Claude Sonnet 5.5"

BADGE = {
    "Date": "![Date Badge](https://img.shields.io/badge/Date-{date}-blue)",
    "Author": "![Author Badge](https://img.shields.io/badge/Author-@Lead-blueviolet)",
    "AI": "![AI Badge](https://img.shields.io/badge/AI-Generated-red)",
    "Design Status": "![Design Status Badge](https://img.shields.io/badge/Design%20Status-{phase}-{pc})",
    "Legacy Approval": "![Approval Badge](https://img.shields.io/badge/Approval-{phase}-{pc})",
}
PC = {"Draft": "orange", "Ready": "brightgreen", "Shipped": "blue", "Stale": "lightgrey"}
LEGACY_STATUS = "![Status Badge](https://img.shields.io/badge/Doc%20Status-{v}-{c})"


def make_doc(phase="Draft", ai=False, rows=None, fr1="Needs x.", arch="Design A."):
    rows = rows or [("1.0", "October 1, 2026", "@Lead", "Initial design document.")]
    created = rows[0][1].replace(" ", "_")
    lines = ["# Thing (thing)", ""]
    lines.append(BADGE["Date"].format(date=created))
    lines.append(BADGE["Author"])
    if ai:
        lines.append(BADGE["AI"])
    lines.append(BADGE["Design Status"].format(phase=phase, pc=PC[phase]))
    lines += [
        "", "---", "", "### 1. Introduction", "", "Intro.", "",
        "### 2. Requirements", "", "#### 2.1 Functional Requirements", "",
        # FR-1 uses the hyphen separator, FR-2 the older em dash (\u2014) one.
        f"- **FR-1 - Name**: {fr1}", "- **FR-2 \u2014 Other**: Needs y.", "",
        "### 4. Architecture", "", arch, "",
        "### 10. Revision History", "",
        "| Revision | Date | Author | Description |",
        "|:---------|:-----|:-------|:------------|",
    ]
    lines += [f"| {r[0]} | {r[1]} | {r[2]} | {r[3]} |" for r in rows]
    lines += ["", "---", "", "## References", ""]
    return "\n".join(lines)


def run_cli(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = docmeta.main(list(argv))
    return code, out.getvalue(), err.getvalue()


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.roster = self.root / "documentation" / "maintainers.json"
        (self.root / "documentation" / "p").mkdir(parents=True)
        self.roster.write_text(json.dumps(ROSTER))
        self.doc = self.root / "documentation" / "p" / "thing-design.md"
        env = {"DOCMETA_ROSTER": str(self.roster)}
        p = mock.patch.dict(os.environ, env)
        p.start()
        self.addCleanup(p.stop)
        self.addCleanup(self.tmp.cleanup)

    def write(self, text=None, **kw):
        self.doc.write_text(text if text is not None else make_doc(**kw))

    def git_commit(self):
        for cmd in (["init", "-q"], ["add", "-A"],
                    ["-c", "user.email=a@b", "-c", "user.name=t", "-c", "commit.gpgsign=false", "commit", "-qm", "x"]):
            subprocess.run(["git", *cmd], cwd=self.root, check=True, capture_output=True)

    def check(self, *extra):
        return run_cli("check", str(self.doc), *extra)

    def code_of(self, err):
        return [l.split()[1].rstrip(":") for l in err.splitlines() if l.startswith("error")]


class CheckTests(Base):
    def test_valid(self):
        self.write()
        code, _, err = self.check()
        self.assertEqual(code, 0, err)

    def test_failures(self):
        cases = {
            "E003": make_doc().replace("Author-@Lead", "Author-@Rev"),
            "E004": make_doc().replace(
                "Design%20Status-Draft-orange",
                "Design%20Status-Approved-brightgreen",
            ),
            "E005": make_doc().replace("| Revision | Date | Author | Description |",
                                       "| Revision | Date | Author | Extra | Description |"),
            "E006": make_doc(rows=[("1.0", "October 2, 2026", "@Lead", "a"),
                                   ("1.1", "October 1, 2026", "@Lead", "b")]),
            "E007": make_doc(rows=[("1.0", "October 1, 2026", "@Lead, Bot@Home", "a")]),
            "E008": make_doc().replace("Date-October_1,_2026", "Date-October_9,_2026"),
            "E010": make_doc(phase="Ready", ai=True),
            "E011": make_doc(rows=[("1.0", "October 1, 2026", "@Ghost", "a")]),
            "E015": make_doc(phase="Shipped",
                             rows=[("1.0", "October 1, 2026", "@Lead", "a"),
                                   ("1.1", "October 2, 2026", AGENT, "b")]),
            "E002": make_doc().replace(
                "Design%20Status-Draft-orange",
                "Doc%20Status-Approved-brightgreen",
            ),
        }
        for code, text in cases.items():
            with self.subTest(code=code):
                self.write(text)
                rc, _, err = self.check()
                self.assertEqual(rc, 1, err)
                self.assertIn(code, self.code_of(err), err)

    def test_legacy_flag_downgrades(self):
        self.write(make_doc().replace(
            "Design%20Status-Draft-orange",
            "Doc%20Status-Approved-brightgreen",
        ))
        rc, _, _ = self.check("--legacy")
        self.assertEqual(rc, 0)

    def test_unsigned_row_warns_in_review(self):
        self.write(rows=[("1.0", "October 1, 2026", AGENT, "a")])
        rc, _, err = self.check()
        self.assertEqual(rc, 0)
        self.assertIn("W001", err)

    def test_git_unrecorded_edit(self):
        self.write()
        self.git_commit()
        self.write(arch="Design B.")
        rc, _, err = self.check("--git")
        self.assertIn("E012", self.code_of(err), err)


class RevTests(Base):
    def test_agent_row_unsigned_and_rejects_handle(self):
        self.write()
        self.git_commit()
        rc, _, _ = run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Edit.")
        self.assertEqual(rc, 0)
        self.assertIn(f"| 1.1 |", self.doc.read_text())
        self.assertIn(f"| {AGENT} |", self.doc.read_text())
        rc, _, err = run_cli("rev", str(self.doc), "--agent", "@Lead", "--desc", "x")
        self.assertIn("E007", err)
        rc, _, err = run_cli("rev", str(self.doc), "--agent", "Bot@Home", "--desc", "x")
        self.assertIn("E007", err)

    def test_rev_refused_while_last_row_unsigned(self):
        self.write(rows=[("1.0", "October 1, 2026", "@Lead", "a"),
                         ("1.1", "October 2, 2026", AGENT, "b")])
        self.git_commit()
        rc, _, err = run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "New.")
        self.assertEqual(rc, 1)
        self.assertIn("E025", err)
        self.assertEqual(len(docmeta.Doc(self.doc).rows), 2)
        rc, _, err = run_cli("amend", str(self.doc), "--agent", AGENT, "--desc", "Corrected.")
        self.assertEqual(rc, 0, err)
        self.assertEqual(docmeta.Doc(self.doc).rows[-1]["desc"], "Corrected.")

    def test_major_on_requirement_change_and_phase_reset(self):
        self.write(phase="Ready")
        self.git_commit()
        self.doc.write_text(self.doc.read_text().replace("Needs x.", "Needs z."))
        rc, _, err = run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Reworded.")
        self.assertEqual(rc, 0, err)
        text = self.doc.read_text()
        self.assertIn("| 2.0 |", text)
        self.assertIn("Affects FR-1", text)
        self.assertIn("Design%20Status-Draft-orange", text)

    def test_minor_keeps_phase(self):
        self.write(phase="Ready")
        self.git_commit()
        text = self.doc.read_text().replace("## References", "## References\n\n[1] x.")
        self.doc.write_text(text)
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Ref.")
        out = self.doc.read_text()
        self.assertIn("| 1.1 |", out)
        self.assertIn("Design%20Status-Ready-brightgreen", out)

    def test_user_rev_needs_authorization(self):
        self.write()
        with mock.patch.object(docmeta, "is_tty", return_value=False):
            rc, _, err = run_cli("rev", str(self.doc), "--user", "@Rev", "--desc", "x")
        self.assertEqual(rc, 1)
        self.assertIn("E021", err)


class SignTests(Base):
    def setUp(self):
        super().setUp()
        self.write(rows=[("1.0", "October 1, 2026", "@Lead", "a"),
                         ("1.1", "October 2, 2026", AGENT, "b")])

    def ident(self, **c):
        base = {"emails": [], "names": [], "logins": []}
        base.update(c)
        return mock.patch.object(docmeta, "identity_candidates", return_value=base)

    def test_attest_with_matching_identity(self):
        with mock.patch.object(docmeta, "is_tty", return_value=False), self.ident(emails=["r@x.org"]):
            rc, _, err = run_cli("sign", str(self.doc), "--user", "@Rev", "--attest")
        self.assertEqual(rc, 0, err)
        self.assertIn(f"| @Rev, {AGENT} |", self.doc.read_text())

    def test_attest_cannot_sign_as_someone_else(self):
        with mock.patch.object(docmeta, "is_tty", return_value=False), self.ident(emails=["r@x.org"]):
            rc, _, err = run_cli("sign", str(self.doc), "--user", "@Lead", "--attest")
        self.assertEqual(rc, 1)
        self.assertIn("E020", err)

    def test_no_tty_no_attest(self):
        with mock.patch.object(docmeta, "is_tty", return_value=False):
            rc, _, err = run_cli("sign", str(self.doc), "--user", "@Rev")
        self.assertIn("E021", err)

    def test_user_outside_roster(self):
        with mock.patch.object(docmeta, "is_tty", return_value=False), self.ident(logins=["ghost"]):
            rc, _, err = run_cli("sign", str(self.doc), "--user", "@Ghost", "--attest")
        self.assertIn("E011", err)

    def test_tty_confirmation(self):
        with mock.patch.object(docmeta, "is_tty", return_value=True), mock.patch("builtins.input", return_value="y"):
            rc, _, _ = run_cli("sign", str(self.doc), "--user", "@Rev")
        self.assertEqual(rc, 0)
        with mock.patch.object(docmeta, "is_tty", return_value=True), mock.patch("builtins.input", return_value="n"):
            rc, _, err = run_cli("sign", str(self.doc), "--user", "@Rev", "--row", "1.0")
        self.assertEqual(rc, 1)


class WhoamiTests(Base):
    def test_exit_codes(self):
        def go(**c):
            base = {"emails": [], "names": [], "logins": []}
            base.update(c)
            with mock.patch.object(docmeta, "identity_candidates", return_value=base):
                return run_cli("whoami", "--cwd", str(self.root))[0]
        self.assertEqual(go(emails=["lead@x.org"]), 0)
        self.assertEqual(go(), 2)
        self.assertEqual(go(emails=["lead@x.org", "m@x.org"]), 3)
        self.assertEqual(go(logins=["lead"]), 0)


class ReadyTests(Base):
    def setUp(self):
        super().setUp()
        self.write()
        self.att = mock.patch.object(docmeta, "is_tty", return_value=False)
        self.att.start()
        self.addCleanup(self.att.stop)
        self.idp = mock.patch.object(
            docmeta, "identity_candidates",
            return_value={"emails": ["lead@x.org"], "names": [], "logins": []})
        self.idp.start()
        self.addCleanup(self.idp.stop)

    def ready(self, user="@Lead"):
        return run_cli("ready", str(self.doc), "--user", user, "--attest")

    def test_success(self):
        rc, _, err = self.ready()
        self.assertEqual(rc, 0, err)
        self.assertIn("Design%20Status-Ready-brightgreen", self.doc.read_text())
        self.assertEqual(run_cli("gate", str(self.doc), "implement")[0], 0)

    def test_each_precondition(self):
        # not Draft
        self.write(phase="Stale")
        self.assertIn("E040", self.ready()[2])
        # AI badge
        self.write(ai=True)
        self.assertIn("E010", self.ready()[2])
        # unsigned row
        self.write(rows=[("1.0", "October 1, 2026", AGENT, "a")])
        self.assertIn("E015", self.ready()[2])
        # non-maintainer
        self.write()
        with mock.patch.object(docmeta, "identity_candidates",
                               return_value={"emails": ["r@x.org"], "names": [], "logins": []}):
            self.assertIn("E003", self.ready("@Rev")[2])

    def test_gate(self):
        for phase in ("Draft", "Stale"):
            self.write(phase=phase)
            self.assertEqual(run_cli("gate", str(self.doc), "implement")[0], 1)
        self.write(phase="Ready", ai=True)
        self.assertEqual(run_cli("gate", str(self.doc), "implement")[0], 1)
        self.write(phase="Shipped")
        self.assertEqual(run_cli("gate", str(self.doc), "implement")[0], 0)


class TransitionTests(Base):
    def setUp(self):
        super().setUp()
        p = mock.patch.object(docmeta, "is_tty", return_value=False)
        p.start()
        self.addCleanup(p.stop)
        q = mock.patch.object(
            docmeta, "identity_candidates",
            return_value={"emails": ["m@x.org"], "names": [], "logins": []})
        q.start()
        self.addCleanup(q.stop)

    def go(self, cmd):
        return run_cli(cmd, str(self.doc), "--user", "@Maint", "--attest")

    def test_edges(self):
        self.write(phase="Stale")
        self.assertEqual(self.go("reopen")[0], 0)
        self.assertIn("Design%20Status-Draft-orange", self.doc.read_text())
        self.assertEqual(self.go("mark-stale")[0], 0)
        self.assertIn("Design%20Status-Stale-lightgrey", self.doc.read_text())
        self.assertIn("E040", self.go("mark-stale")[2])
        self.write(phase="Draft")
        self.assertIn("E040", self.go("reopen")[2])
        self.assertIn("E040", self.go("ship")[2])
        self.write(phase="Ready")
        self.assertEqual(self.go("ship")[0], 0)
        self.assertIn("Design%20Status-Shipped-blue", self.doc.read_text())
        self.assertEqual(self.go("mark-stale")[0], 0)


class UnsetAiTests(Base):
    def setUp(self):
        super().setUp()
        p = mock.patch.object(docmeta, "is_tty", return_value=False)
        p.start()
        self.addCleanup(p.stop)
        self.write(ai=True, rows=[("1.0", "October 1, 2026", AGENT, "Initial design document.")])
        self.git_commit()

    def ident(self, email):
        return mock.patch.object(
            docmeta, "identity_candidates",
            return_value={"emails": [email], "names": [], "logins": []})

    def test_human_removal_passes_git_check(self):
        with self.ident("m@x.org"):
            rc, _, err = run_cli("unset-ai", str(self.doc), "--user", "@Maint", "--attest")
        self.assertEqual(rc, 0, err)
        self.assertNotIn("AI-Generated", self.doc.read_text())
        rc, _, err = self.check("--git")
        self.assertEqual(rc, 0, err)

    def test_non_maintainer_refused(self):
        with self.ident("r@x.org"):
            rc, _, err = run_cli("unset-ai", str(self.doc), "--user", "@Rev", "--attest")
        self.assertIn("E003", err)

    def test_agent_hand_removal_fails_git_check(self):
        text = self.doc.read_text().replace("![AI Badge](https://img.shields.io/badge/AI-Generated-red)\n", "")
        self.doc.write_text(text)
        run_cli("amend", str(self.doc), "--agent", AGENT, "--desc", "Cleanup.")
        rc, _, err = self.check("--git")
        self.assertIn("E013", self.code_of(err), err)

    def test_hand_removal_without_row_fails(self):
        text = self.doc.read_text().replace("![AI Badge](https://img.shields.io/badge/AI-Generated-red)\n", "")
        self.doc.write_text(text)
        rc, _, err = self.check("--git")
        self.assertIn("E013", self.code_of(err), err)


class MigrateAndNewTests(Base):
    def test_migrate(self):
        legacy = make_doc().replace(
            BADGE["Design Status"].format(phase="Draft", pc="orange"),
            LEGACY_STATUS.format(v="Approved", c="brightgreen"),
        )
        legacy = legacy.replace("Date-October_1,_2026", "Date-May_1,_2020")
        self.write(legacy)
        rc, out, _ = run_cli("migrate", str(self.root / "documentation"))
        self.assertEqual(rc, 0)
        self.assertIn("Approved -> Stale", out)
        self.assertEqual(self.doc.read_text(), legacy)
        run_cli("migrate", str(self.root / "documentation"), "--write")
        new = self.doc.read_text()
        self.assertIn("Design%20Status-Stale-lightgrey", new)
        self.assertIn("Date-October_1,_2026", new)
        self.assertNotIn("Approved", new)
        self.assertNotIn("AI-Generated", new)
        rc, _, err = self.check()
        self.assertEqual(rc, 0, err)
        # body and revision table byte-identical
        norm = lambda t: "\n".join(l for l in t.split("\n") if l.strip())
        self.assertEqual(norm(docmeta.Doc(self.doc).body_without_meta()),
                         norm(docmeta.Doc(self.doc, legacy).body_without_meta()))

    def test_migrate_approval_badge_preserves_current_state(self):
        old = make_doc(phase="Ready").replace(
            BADGE["Design Status"].format(phase="Ready", pc="brightgreen"),
            BADGE["Legacy Approval"].format(phase="Ready", pc="brightgreen"),
        )
        self.write(old)
        rc, out, _ = run_cli("migrate", str(self.root / "documentation"), "--write")
        self.assertEqual(rc, 0)
        self.assertIn("Ready -> Ready", out)
        self.assertIn("Design%20Status-Ready-brightgreen", self.doc.read_text())
        self.assertNotIn("Approval-Ready", self.doc.read_text())
        self.assertEqual(self.check()[0], 0)

    def test_migrate_interim_header(self):
        interim = make_doc().replace(
            BADGE["Design Status"].format(phase="Draft", pc="orange"),
            BADGE["Legacy Approval"].format(
                phase="Implementation_Ready",
                pc="brightgreen",
            ) + "\n"
            + LEGACY_STATUS.format(v="No_Plan", c="lightgrey")
            + "\n![Prototype Badge](https://img.shields.io/badge/Prototype-Complete-lightgrey)",
        )
        self.write(interim)
        rc, out, _ = run_cli("migrate", str(self.root / "documentation"), "--write")
        self.assertIn("Implementation_Ready -> Ready", out)
        new = self.doc.read_text()
        self.assertIn("Design%20Status-Ready-brightgreen", new)
        self.assertNotIn("Doc%20Status", new)
        self.assertNotIn("Prototype", new)
        self.assertEqual(self.check()[0], 0)

    def test_new_from_template(self):
        tpl = ROOT / "cr-core" / "design-template.md"
        rc, out, err = run_cli("new", "p/other", "--user", "@Lead", "--repo", str(self.root),
                               "--template", str(tpl), "--ai", "--agent", AGENT)
        self.assertEqual(rc, 0, err)
        doc = self.root / "documentation" / "p" / "other-design.md"
        text = doc.read_text()
        self.assertIn("AI-Generated-red", text)
        self.assertIn("Design%20Status-Draft-orange", text)
        self.assertNotIn("Doc%20Status", text)
        self.assertIn(f"| {AGENT} | Initial design document. |", text)
        rc, _, err = run_cli("check", str(doc))
        self.assertEqual(rc, 0, err)
        rc, _, err = run_cli("new", "p/other", "--user", "@Lead", "--repo", str(self.root), "--template", str(tpl))
        self.assertIn("E050", err)
        rc, _, err = run_cli("new", "p/third", "--user", "@Rev", "--repo", str(self.root), "--template", str(tpl))
        self.assertIn("E003", err)


class AmendTests(Base):
    def test_rev_amend_unsigned_agent_row(self):
        self.write()
        self.git_commit()
        rc, _, _ = run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Initial edit.")
        self.assertEqual(rc, 0)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["rev"], "1.1")
        self.assertEqual(doc.rows[1]["desc"], "Initial edit.")

        rc, _, err = run_cli("rev", str(self.doc), "--amend", "--agent", AGENT, "--desc", "Amended edit.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["rev"], "1.1")
        self.assertEqual(doc.rows[1]["desc"], "Amended edit.")
        self.assertEqual(doc.badge("Date").value, "October_1,_2026")

    def test_amend_subcommand(self):
        self.write()
        self.git_commit()
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Edit 1.")
        rc, _, err = run_cli("amend", str(self.doc), "--agent", AGENT, "--desc", "Amended with subcommand.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["desc"], "Amended with subcommand.")

    def test_rev_amend_signed_row_rejected_for_agent(self):
        self.write()
        rc, _, err = run_cli("rev", str(self.doc), "--amend", "--agent", AGENT, "--desc", "Try amend signed.")
        self.assertEqual(rc, 1)
        self.assertIn("E024", err)

    def test_rev_amend_signed_row_allowed_for_user(self):
        self.write()
        self.git_commit()
        ident = {"emails": ["lead@x.org"], "names": [], "logins": []}
        with mock.patch.object(docmeta, "is_tty", return_value=False), \
             mock.patch.object(docmeta, "identity_candidates", return_value=ident):
            rc, _, err = run_cli("rev", str(self.doc), "--amend", "--user", "@Lead", "--attest", "--desc", "User amended.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 1)
        self.assertEqual(doc.rows[0]["desc"], "User amended.")

    def test_rev_amend_major_bump(self):
        self.write(phase="Ready")
        self.git_commit()
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Drafting.")
        self.doc.write_text(self.doc.read_text().replace("Needs x.", "Needs z."))
        rc, _, err = run_cli("rev", str(self.doc), "--amend", "--agent", AGENT, "--desc", "Major updates.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["rev"], "2.0")
        self.assertIn("Affects FR-1", doc.rows[1]["desc"])
        self.assertEqual(doc.phase, "Draft")


    def test_amend_committed_unsigned_row_across_commits(self):
        self.write()
        self.git_commit()
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Reworded FR-1.")
        self.doc.write_text(self.doc.read_text().replace("Needs x.", "Needs z."))
        run_cli("amend", str(self.doc), "--agent", AGENT)
        self.git_commit()
        self.doc.write_text(self.doc.read_text().replace("Intro.", "Intro changed."))
        rc, _, err = run_cli("amend", str(self.doc), "--agent", AGENT, "--desc", "Reworded requirements.")
        self.assertEqual(rc, 0, err)
        row = docmeta.Doc(self.doc).rows[-1]
        self.assertEqual((row["rev"], row["desc"]), ("2.0", "Reworded requirements. Affects FR-1."))
        self.git_commit()
        self.doc.write_text(self.doc.read_text().replace("Needs y.", "Needs w."))
        run_cli("amend", str(self.doc), "--agent", AGENT)
        row = docmeta.Doc(self.doc).rows[-1]
        self.assertEqual((row["rev"], row["desc"]), ("2.0", "Reworded requirements. Affects FR-1, FR-2."))
        self.assertEqual(self.check("--git")[0], 0)

    def test_amend_first_row_stays_1_0(self):
        self.write(rows=[("1.0", "October 1, 2026", AGENT, "Initial design document.")])
        self.git_commit()
        self.doc.write_text(self.doc.read_text().replace("Needs x.", "Needs z."))
        rc, _, err = run_cli("amend", str(self.doc), "--agent", AGENT)
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(doc.rows[0]["rev"], "1.0")
        self.assertEqual(doc.rows[0]["date"], "October 1, 2026")
        self.assertEqual(doc.badge("Date").value, "October_1,_2026")
        self.assertEqual(self.check("--git")[0], 0)

    def test_rev_amend_without_desc_keeps_existing(self):
        self.write()
        self.git_commit()
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Existing desc.")
        rc, _, err = run_cli("rev", str(self.doc), "--amend", "--agent", AGENT)
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["desc"], "Existing desc.")

    def test_rev_without_desc_fails(self):
        self.write()
        rc, _, err = run_cli("rev", str(self.doc), "--agent", AGENT)
        self.assertEqual(rc, 1)
        self.assertIn("E007", err)


class ConsolidateTests(Base):
    PARTS = [("1.0", "October 1, 2026", "@Lead", "Init."),
             ("1.1", "October 2, 2026", AGENT, "Part 1."),
             ("1.2", "October 3, 2026", AGENT, "Part 2. Affects FR-2."),
             ("1.3", "October 4, 2026", AGENT, "Part 3.")]

    def test_consolidate_unsigned_rows(self):
        self.write(rows=self.PARTS)
        self.git_commit()

        rc, _, err = run_cli("consolidate", str(self.doc), "--agent", AGENT)
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[0]["rev"], "1.0")
        self.assertEqual(doc.rows[1]["rev"], "1.1")
        self.assertEqual(doc.rows[1]["desc"], "Part 1; Part 2; Part 3. Affects FR-2.")
        self.assertEqual(doc.badge("Date").value, "October_1,_2026")

    def test_consolidate_with_desc_and_flag(self):
        self.write(rows=self.PARTS[:3])
        self.git_commit()
        rc, _, err = run_cli("rev", str(self.doc), "--consolidate", "--desc", "Combined parts 1 and 2.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["desc"], "Combined parts 1 and 2. Affects FR-2.")

    def test_consolidate_signed_row_rejected_without_user(self):
        self.write(rows=[("1.0", "October 1, 2026", "@Lead", "Init."),
                         ("1.1", "October 2, 2026", "@Lead", "Followup.")])
        rc, _, err = run_cli("consolidate", str(self.doc), "--from-rev", "1.0", "--agent", AGENT)
        self.assertEqual(rc, 1)
        self.assertIn("E024", err)

    def test_consolidate_all_unsigned_initial_draft(self):
        self.write(rows=[("1.0", "October 1, 2026", AGENT, "Init."),
                         ("1.1", "October 2, 2026", AGENT, "Followup.")])
        self.git_commit()
        rc, _, err = run_cli("consolidate", str(self.doc), "--agent", AGENT, "--desc", "Complete draft.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 1)
        self.assertEqual(doc.rows[0]["rev"], "1.0")
        self.assertEqual(doc.rows[0]["desc"], "Complete draft.")
        self.assertEqual(doc.rows[0]["date"], "October 1, 2026")
        self.assertEqual(doc.badge("Date").value, "October_1,_2026")

    def test_consolidate_no_unsigned_fails_without_from(self):
        self.write(rows=[("1.0", "October 1, 2026", "@Lead", "Init.")])
        rc, _, err = run_cli("consolidate", str(self.doc), "--agent", AGENT)
        self.assertEqual(rc, 1)
        self.assertIn("E023", err)

    def test_consolidate_single_row(self):
        self.write()
        self.git_commit()
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Only row.")
        rc, _, err = run_cli("consolidate", str(self.doc), "--agent", AGENT, "--desc", "Consolidated single.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertEqual(len(doc.rows), 2)
        self.assertEqual(doc.rows[1]["desc"], "Consolidated single.")


class GitCheckAmendConsolidateTests(Base):
    def test_git_check_passes_on_amend(self):
        self.write()
        self.git_commit()
        run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Rev 1.1")
        self.git_commit()
        self.doc.write_text(self.doc.read_text().replace("Intro.", "Intro changed."))
        rc, _, err = run_cli("rev", str(self.doc), "--amend", "--agent", AGENT, "--desc", "Rev 1.1 updated")
        self.assertEqual(rc, 0, err)
        code, _, err = self.check("--git")
        self.assertEqual(code, 0, err)

    def test_git_check_passes_on_consolidate(self):
        self.write(rows=ConsolidateTests.PARTS[:3])
        self.git_commit()
        rc, _, err = run_cli("consolidate", str(self.doc), "--desc", "Consolidated 1 and 2")
        self.assertEqual(rc, 0, err)
        code, _, err = self.check("--git")
        self.assertEqual(code, 0, err)


class CreationDateTests(Base):
    def test_badge_at_last_revision_date_fails(self):
        rows = [("1.0", "October 1, 2026", "@Lead", "a"), ("1.1", "October 2, 2026", "@Lead", "b")]
        self.write(make_doc(rows=rows).replace("Date-October_1,_2026", "Date-October_2,_2026"))
        rc, _, err = self.check()
        self.assertEqual(rc, 1)
        self.assertIn("E008", self.code_of(err), err)

    def test_rev_keeps_creation_date(self):
        self.write()
        self.git_commit()
        rc, _, err = run_cli("rev", str(self.doc), "--agent", AGENT, "--desc", "Edit.")
        self.assertEqual(rc, 0, err)
        doc = docmeta.Doc(self.doc)
        self.assertNotEqual(doc.rows[-1]["date"], "October 1, 2026")
        self.assertEqual(doc.badge("Date").value, "October_1,_2026")
        self.assertEqual(self.check("--git")[0], 0)

    def test_git_check_rejects_changed_creation_date(self):
        self.write()
        self.git_commit()
        self.write(make_doc(rows=[("1.0", "October 5, 2026", "@Lead", "Initial design document.")]))
        rc, _, err = self.check("--git")
        self.assertEqual(rc, 1)
        self.assertIn("E009", self.code_of(err), err)

    def test_migrate_resets_date_to_creation(self):
        rows = [("1.0", "October 1, 2026", "@Lead", "a"), ("1.1", "October 2, 2026", "@Lead", "b")]
        self.write(make_doc(rows=rows).replace("Date-October_1,_2026", "Date-October_2,_2026"))
        run_cli("migrate", str(self.root / "documentation"), "--write")
        self.assertEqual(docmeta.Doc(self.doc).badge("Date").value, "October_1,_2026")
        self.assertEqual(self.check()[0], 0)


class PromptTextTests(unittest.TestCase):
    """No command or skill text may reference retired phase names or hand-edit badges."""

    BANNED = ("status-approved", "Doc%20Status", "status-draft", "status-reviewed",
              "Implementation_Ready", "In_Review", "Prototype Badge", "docmeta prototype",
              "docmeta sync", "cr-track")

    def test_banned_strings(self):
        hits = []
        for base in ("commands", "skills", "cr-core"):
            for f in (ROOT / base).rglob("*"):
                if f.suffix == ".md" and "tests" not in f.parts:
                    t = f.read_text()
                    hits += [(str(f.relative_to(ROOT)), s) for s in self.BANNED if s in t]
        self.assertEqual(hits, [])


if __name__ == "__main__":
    unittest.main()
