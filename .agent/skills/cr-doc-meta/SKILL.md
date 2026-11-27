---
name: cr-doc-meta
description: >
  Header, phase and revision-history operations for design docs via
  docmeta.py. Use whenever a command creates, edits, reviews, gates or reports on
  a design doc header (Date, Author, AI, Design Status) or its
  section 10 revision table, and to recognize which human is in the session.
  Scripts decide; the model never edits badges, phases or revision numbers.
allowed-tools: Bash Read Glob
---

# cr-doc-meta

Grammar, phase graph and error codes live in the script `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-doc-meta/scripts/docmeta.py`;
its refusals name the rule. Roster: `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/maintainers.json`. Repositories carry no roster.

## Hard rules

- Never hand-edit a badge, a phase, the AI mark or a revision number. Call the
  script. A script refusal is final: report it, do not work around it.
- The Date badge is the creation date (the date of revision 1.0). It never
  changes; the script keeps it and refuses a changed one (E008, E009).
- Never write a handle into a row on your own authority. `rev --agent` writes an
  unsigned row with your own name only. A human signs it.
- Never run `ready`, `reopen`, `mark-stale`, `unset-ai`, `sign`, `rev --user`,
  `amend --user` or `consolidate --user` without the recognition protocol below.
- Never amend or consolidate a signed revision row with an agent. Agents may
  only amend or consolidate unsigned revision rows.
- Never remove the AI badge by editing the file. Only `unset-ai` does, and only
  for a maintainer.
- Your agent name is your own display name and version.

## Recognizing the user (the agent's responsibility)

The script gathers evidence. The agent never guesses from the conversation.

1. Run `python3 /Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-doc-meta/scripts/docmeta.py whoami --cwd <root>`. It reads `git config
   user.email` and `user.name`, the `gh` login and `GITHUB_ACTOR`, and matches
   them against the roster.
   - Exit 0, one match: the recognized handle.
   - Exit 2, none: the git identity is not in the roster.
   - Exit 3, several: ambiguous.
2. Invoke `cr-prompt-gate` (header `Sign-off`). State the recognized handle, the
   action and, for `sign`, the revision rows with their descriptions. Options:
   Confirm as `@handle` / I am someone else (user types a roster handle) / Stop.
   For exit 2 or 3 offer the roster handles instead.
3. Only after Confirm, run the command with `--user @handle --attest`.
   `--attest` is accepted only when the handle equals the recognized git or gh
   identity. If the user named a different handle, the script refuses: stop
   and report it. Never hand the user a command to run.
4. Report the result in one line. Do not sign for several people in one session.

The attestation is the user's answer to the prompt. It is not cryptographic.

## Calls

| Need | Call |
|:-----|:-----|
| New doc | `new <project>/<slug> --user @h --repo <root> [--ai --agent NAME]` |
| Edit while the last row is unsigned | `amend <doc> --agent NAME [--desc "<sentence>"]` (or `rev --amend`), then `check --git` |
| Edit after the last row is signed | `rev <doc> --agent NAME --desc "<sentence>"`, then `check --git` |
| Fold unsigned rows at the end into one | `consolidate <doc> --agent NAME --desc "<sentence>"` (or `rev --consolidate`) |
| User reviewed the rows | `sign <doc> --user @h --attest` (protocol above) |
| Implementation gate | `gate <doc> implement` |
| Status for `cr-resolve-topic` and `/cr-info` | `status <doc> --json` |
| Human decisions | `ready`, `ship`, `reopen`, `mark-stale`, `unset-ai` (protocol above) |

`rev` assigns the number, bumps major for requirement or §4 changes (and returns
a Ready or Shipped doc to `Draft`), and appends affected requirement IDs.
`--desc` is one sentence. Leave the IDs to the script.

## Revision discipline

A revision row stays open until a human signs it off. The script enforces this: `rev` refuses while the last row is unsigned (E025), and an agent cannot amend a signed row (E024).

- The last row is unsigned: amend it (`amend` or `rev --amend`), whichever branch or session added it. `docmeta new --ai` starts the table with an unsigned row.
- Several unsigned rows end the table: `consolidate` them into one row and pass a new `--desc`.
- The last row is signed: add one row (`rev`). Later edits amend that row until it is signed.

`--desc` is one sentence of at most 20 words naming the net change the row records. A new document uses `Initial design document.` On amend or consolidate, that sentence replaces the old description and covers every change in the row, not only the latest edit. The script keeps the requirement IDs the row already lists.

Write the sentence as the document change itself: `Added the link graph export.` Leave out prompt history, review-comment logs, draft backstory, pipeline wording, and a list of each edit.

## After any write

Run `check --git` on the doc. Exit 1: list the errors in the handoff. Do not
patch the file by hand to satisfy the checker.
