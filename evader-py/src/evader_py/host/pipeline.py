"""Generic thread-pooled stage runner for pre-run (Declare->Fit->Synthesize) and parallel stages.

No model base class: components register plain callables for the stages they participate in.
Each stage executes in a ``ThreadPoolExecutor`` and joins at a stage barrier before the next
stage begins. Post-run steps run through the ``evader`` command (``evader_py.cli``).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Any

from evader_py.host.descriptors import write_descriptor


@dataclass(frozen=True)
class StageHooks:
    """Plain callable hooks for one pre-run component (omit stages it does not implement)."""

    name: str
    declare: Callable[[Mapping[str, Any]], dict[str, Any]] | None = None
    fit: (
        Callable[[Mapping[str, Any], Mapping[str, Any], Mapping[str, Any]], dict[str, Any]] | None
    ) = None
    synthesize: (
        Callable[[Mapping[str, Any], Mapping[str, Any], Mapping[str, Any]], dict[str, Any]] | None
    ) = None


def run_stage_pool(
    tasks: Sequence[tuple[str, Callable[[], Any]]],
    max_workers: int | None = None,
) -> dict[str, Any]:
    """Execute ``(name, fn)`` tasks in a thread pool and wait for all to complete (stage barrier)."""
    if not tasks:
        return {}
    workers = max(1, min(len(tasks), max_workers or len(tasks)))
    if workers == 1:
        return {name: fn() for name, fn in tasks}
    with ThreadPoolExecutor(max_workers=workers) as executor:
        futures = [(name, executor.submit(fn)) for name, fn in tasks]
        return {name: fut.result() for name, fut in futures}


def run_prerun(
    design_cfg: Mapping[str, Any],
    components: Sequence[StageHooks],
    *,
    models_dir: Path | None = None,
    max_workers: int | None = None,
) -> dict[str, dict[str, Any]]:
    """Run ``Declare`` -> barrier -> ``Fit`` -> barrier -> ``Synthesize`` across ``components``.

    Returns the final resolved descriptor/config dict per component, and writes
    ``models/<name>.json`` for any component whose final output is a descriptor dict
    (contains ``"name"`` and ``"base"``) when ``models_dir`` is given.
    """
    specs_cfg = design_cfg.get("specs") or {}
    captures_cfg = design_cfg.get("captures") or {}
    targets_cfg = design_cfg.get("targets") or {}

    # Stage 1: Declare (all must finish before any Fit starts)
    declared = run_stage_pool(
        [
            (c.name, partial(c.declare, specs_cfg.get(c.name, {})))
            for c in components
            if c.declare is not None
        ],
        max_workers,
    )

    # Stage 2: Fit (all must finish before any Synthesize starts)
    fitted = dict(declared)
    fit_out = run_stage_pool(
        [
            (
                c.name,
                partial(c.fit, declared.get(c.name, {}), captures_cfg.get(c.name, {}), declared),
            )
            for c in components
            if c.fit is not None
        ],
        max_workers,
    )
    fitted.update(fit_out)

    # Stage 3: Synthesize
    resolved = dict(fitted)
    synth_out = run_stage_pool(
        [
            (
                c.name,
                partial(c.synthesize, fitted.get(c.name, {}), targets_cfg.get(c.name, {}), fitted),
            )
            for c in components
            if c.synthesize is not None
        ],
        max_workers,
    )
    resolved.update(synth_out)

    if models_dir is not None:
        models_dir.mkdir(parents=True, exist_ok=True)
        for name, obj in resolved.items():
            if isinstance(obj, dict) and "name" in obj and "base" in obj:
                write_descriptor(obj, models_dir / f"{name}.json")

    return resolved
