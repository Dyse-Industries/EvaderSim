---
name: cr-project-checks
description: >
  Run the project's checks and the dependency-tree check before adopting a
  third-party package. Use as the /cr-implement quality gate, in /cr-review
  implement, and before a design adopts a package. The commands
  come from the Checks part of the Project section in the contract.
allowed-tools: Bash Read
---

# cr-project-checks

Commands: the **Checks** part of the Project section in `GEMINI.md`. Run them
as written. Do not substitute raw commands for the ones listed there.

## Quality gate (`/cr-implement`, `/cr-review … implement`)

Run the Project section's quality gate. Report what failed. Do not declare the
phase done while it fails.

## Package adoption (`/cr-design-doc`)

Before a design adopts a third-party package, run the Project section's
dependency-tree command, or read the package's own manifest when it is not in
the workspace yet. Record mandatory transitive dependencies as a tradeoff in
the design, as ordinary prose. Check that the package is current, not a
superseded fork.

An adoption with no tree or manifest check is **blocking** on design review.
If the human must choose native vs adopt, invoke `cr-prompt-gate` (package
adoption). Do not add the package in `/cr-implement` unless the
`Ready` design names it.
