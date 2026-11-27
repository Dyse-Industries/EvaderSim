"""Run: python3 -m unittest discover -s skills/cr-source-check/tests"""

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import check_sources as cs  # noqa: E402

BIB = r"""
@misc{STM32F4ds,
  citeauthor = {ST}, worktype = {website}, author = {{STMicroelectronics}},
  title = {STM32F405xx Datasheet}, year = {2023}, url = {https://example.com/ds.pdf}, urldate = {2026-10-01}
}
@techreport{RM0090,
  citeauthor = {ST}, worktype = {techreport}, author = {{STMicroelectronics}},
  title = {RM0090 Reference Manual}, year = {2021}, url = {https://example.com/rm.pdf}
}
@misc{SpecOpen,
  citeauthor = {X}, worktype = {website}, author = {{X}},
  title = {Widget Bus Specification}, year = {2020}, url = {https://example.com/spec}, urldate = {2026-10-01}
}
@techreport{PaidStd,
  citeauthor = {IEC}, worktype = {techreport}, author = {{IEC}},
  title = {Functional safety specification}, year = {2010}, access = {restricted}, url = {https://example.com/paid}
}
@book{PrintManual,
  citeauthor = {Y}, worktype = {book}, author = {Y}, title = {Compiler Manual}, year = {2000}, doi = {10.1/x}
}
@article{Paper,
  citeauthor = {Z}, worktype = {journal}, author = {Z}, title = {On the Specification of Filters}, year = {2019}, doi = {10.1/y}
}
@misc{Plain,
  citeauthor = {P}, worktype = {website}, author = {P}, title = {A blog post}, year = {2024}, url = {https://example.com/b}, urldate = {2026-10-01}
}
@misc{Forced,
  citeauthor = {F}, worktype = {website}, author = {F}, title = {Pin map}, doctype = {datasheet}, year = {2024}, url = {https://example.com/f}, urldate = {2026-10-01}
}
@misc{Excluded,
  citeauthor = {E}, worktype = {website}, author = {E}, title = {Reference Manual overview}, doctype = {other}, year = {2024}, url = {https://example.com/e}, urldate = {2026-10-01}
}
"""


def run(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = cs.main(list(argv))
    return code, out.getvalue(), err.getvalue()


class T(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name) / "documentation" / "p" / "research"
        self.dir.mkdir(parents=True)
        self.bib = self.dir / "s.bib"
        self.bib.write_text(BIB)

    def rows(self, *extra):
        code, out, _ = run(str(self.bib), "--json", *extra)
        return code, {r["key"]: r for r in json.loads(out)["sources"]}

    def test_classification(self):
        _, rows = self.rows()
        self.assertEqual(set(rows), {"STM32F4ds", "RM0090", "SpecOpen", "PaidStd", "PrintManual", "Forced"})
        self.assertEqual(rows["STM32F4ds"]["kind"], "datasheet")
        self.assertEqual(rows["RM0090"]["kind"], "manual")
        self.assertEqual(rows["SpecOpen"]["kind"], "spec")

    def test_open_rule(self):
        code, rows = self.rows()
        self.assertEqual(code, 1)
        self.assertEqual({k for k, r in rows.items() if r["missing"]}, {"STM32F4ds", "RM0090", "SpecOpen", "Forced"})
        self.assertFalse(rows["PaidStd"]["open"])
        self.assertFalse(rows["PrintManual"]["open"])

    def test_copies_satisfy(self):
        (self.dir / "STM32F4ds.pdf").write_bytes(b"%PDF")
        (self.dir / "RM0090").mkdir()
        (self.dir / "RM0090" / "part1.pdf").write_bytes(b"x")
        (self.dir / "SpecOpen.html").write_text("<html>")
        (self.dir / "Forced.txt").write_text("pins")
        code, rows = self.rows()
        self.assertEqual(code, 0)
        self.assertTrue(all(not r["missing"] for r in rows.values()))

    def test_empty_and_ignored_files_do_not_count(self):
        (self.dir / "STM32F4ds.pdf").write_bytes(b"")
        (self.dir / "RM0090.json").write_text("{}")
        (self.dir / "SpecOpen.bib").write_text("")
        _, rows = self.rows()
        for k in ("STM32F4ds", "RM0090", "SpecOpen"):
            self.assertTrue(rows[k]["missing"], k)

    def test_shared_dir_and_file_field(self):
        shared = Path(self.tmp.name) / "documentation" / "research"
        shared.mkdir(parents=True)
        (shared / "STM32F4ds.pdf").write_bytes(b"%PDF")
        _, rows = self.rows("--shared", str(shared))
        self.assertFalse(rows["STM32F4ds"]["missing"])
        self.bib.write_text(BIB.replace("title = {Pin map}", "title = {Pin map}, file = {pins/map.pdf}"))
        (self.dir / "pins").mkdir()
        (self.dir / "pins" / "map.pdf").write_bytes(b"x")
        _, rows = self.rows()
        self.assertFalse(rows["Forced"]["missing"])

    def test_text_output_and_usage(self):
        code, out, err = run(str(self.bib))
        self.assertEqual(code, 1)
        self.assertIn("MISSING: datasheet STM32F4ds", out)
        self.assertIn("4 open source document(s)", err)
        self.assertEqual(run(str(self.dir / "nope.bib"))[0], 2)


if __name__ == "__main__":
    unittest.main()
