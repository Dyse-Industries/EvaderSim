"""Pydantic base model with JSON file path helpers."""

from __future__ import annotations

from pathlib import Path
from typing import Self

from pydantic import BaseModel, ConfigDict


class EvaderModel(BaseModel):
    """Frozen Pydantic model with ``save``/``load`` path wrappers."""

    model_config = ConfigDict(frozen=True)

    def save(self, path: str | Path) -> None:
        """Write JSON to ``path``."""
        Path(path).write_text(self.model_dump_json(indent=2) + "\n", encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> Self:
        """Read a model written by ``save``."""
        return cls.model_validate_json(Path(path).read_text(encoding="utf-8"))
