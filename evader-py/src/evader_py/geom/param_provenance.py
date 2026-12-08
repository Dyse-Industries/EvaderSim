#!/usr/bin/env python
"""One row of a parameter record a developer can print or store."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass


@dataclass(frozen=True)
class Record:
    """Name, value, unit, status, source, and meaning of one parameter."""

    name: str
    value: str
    unit: str
    status: str
    source: str
    meaning: str


def format_records(rows: Sequence[Record]) -> str:
    """Text table. Status and source are on each row."""
    if not rows:
        return ""
    name_w = max(len(row.name) for row in rows)
    value_w = max(len(row.value) for row in rows)
    unit_w = max(len(row.unit) for row in rows)
    status_w = max(len(row.status) for row in rows)
    header = (
        f"{'name':<{name_w}}  {'value':>{value_w}}  {'unit':<{unit_w}}  "
        f"{'status':<{status_w}}  meaning"
    )
    rule = f"{'':-<{name_w}}  {'':->{value_w}}  {'':-<{unit_w}}  {'':-<{status_w}}  {'':-<8}"
    lines = [header, rule]
    for row in rows:
        lines.append(
            f"{row.name:<{name_w}}  {row.value:>{value_w}}  {row.unit:<{unit_w}}  "
            f"{row.status:<{status_w}}  {row.meaning}"
        )
    return "\n".join(lines)
