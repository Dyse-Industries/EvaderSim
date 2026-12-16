"""JSON save and load for frozen parameter dataclasses."""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from typing import Any, Self


def _tuples(value: Any) -> Any:
    return tuple(_tuples(v) for v in value) if isinstance(value, list) else value


class JsonParams:
    """``to_json``/``from_json`` and ``save``/``load`` for a dataclass of plain fields."""

    def to_json(self) -> str:
        """The fields as a JSON object."""
        return json.dumps(asdict(self))  # type: ignore[call-overload]

    @classmethod
    def from_json(cls, text: str) -> Self:
        """The dataclass from a JSON object; lists become tuples."""
        return cls(**{k: _tuples(v) for k, v in json.loads(text).items()})

    def save(self, path: str | Path) -> None:
        """Write ``to_json`` to ``path``."""
        Path(path).write_text(self.to_json() + "\n", encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> Self:
        """Read a dataclass written by ``save``."""
        return cls.from_json(Path(path).read_text(encoding="utf-8"))
