---
name: cr-library
description: >
  Build or update the research document library: copy the local source copies
  and fetch the open PDFs that one repository's research .bib files cite into
  a library folder (one folder per research topic, one file per document) with
  an index.csv row per document. Use when the user asks to build, update or
  sync the research library. Runs a script; never copies, fetches, renames or
  deletes library files by hand.
allowed-tools: Bash Read
---

# cr-library

One repository per run. The library folder is a local path the user syncs to
Google Drive; the script knows nothing about Drive.

## Run

```bash
python3 "/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-library/scripts/library.py" <repo> [--out DIR] [--no-fetch] [--dry-run] [--json]
```

`<repo>` is the repository root. `--out` defaults to `$CR_LIBRARY`; if neither
is set, ask the user for the library folder. On a library this script has not
written before, run `--dry-run` first and show the user the planned actions.

Exit 0: done. Exit 1: no research pairs under `<repo>`. Exit 2: usage or I/O
error, including a library folder inside the repository.

## What the script guarantees

- One file per document, deduplicated by DOI, then URL, then title and year,
  then file content. Filenames have no spaces.
- A document lives in the folder of the first topic that cites it and never
  moves. `index.csv` records the file and every citing topic.
- Source order: the local copy beside the `.bib`, else the entry's `url` when
  it serves a PDF. Otherwise the row keeps the URL (`link`) or has none
  (`restricted`).
- It never writes into the repository, never deletes, moves or links library
  files and never saves a fetched file beside a `.bib`.

## Hard rules

- Run the script. Do not copy, download, rename or delete library files by hand.
- Do not edit `index.csv`; each run rewrites it.
- Do not change research files to make a fetch succeed.

## Report

Counts per status. Then one line per `link` row whose `doctype` is datasheet,
manual or spec: bib key, title, URL. Then the orphans the script lists
(documents no topic cites any more), without acting on them. Do not paste the
index.
