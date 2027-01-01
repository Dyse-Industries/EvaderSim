"""Pydantic base model with JSON file path helpers."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import Any, Self

from pydantic import BaseModel, ConfigDict


class EvaderModel(BaseModel):
    """Frozen Pydantic model with ``save``/``load`` path wrappers."""

    model_config = ConfigDict(
        frozen=True, extra="forbid", allow_inf_nan=False, validate_default=True
    )

    def model_copy(self, *, update: Mapping[str, Any] | None = None, deep: bool = False) -> Self:
        """Copy through the validators. Pydantic's own copy skips them and keeps cached arrays."""
        base = super().model_copy(deep=deep)
        fields = {name: getattr(base, name) for name in type(self).model_fields}
        return type(self).model_validate({**fields, **(update or {})})

    def save(self, path: str | Path) -> None:
        """Write JSON to ``path``."""
        Path(path).write_text(self.model_dump_json(indent=2) + "\n", encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> Self:
        """Read a model written by ``save``."""
        return cls.model_validate_json(Path(path).read_text(encoding="utf-8"))
