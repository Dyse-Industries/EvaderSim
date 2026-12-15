"""Generic ROS 2 action Goal schema extraction and option application.

Introspects compiled ``rosidl`` Goal classes (or plain test doubles with
``get_fields_and_field_types``) into JSON-serializable field descriptors for
the operator UI, and validates/applies operator option dicts onto fresh Goal
instances before any vehicle latch or active goal is touched.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

_FLOAT_TYPES = frozenset({"float", "double", "float32", "float64"})
_INT_TYPES = frozenset(
    {"int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64", "octet", "byte"}
)
_BOOL_TYPES = frozenset({"boolean", "bool"})
_SKIP_MESSAGES = frozenset({"std_msgs/Header", "std_msgs/msg/Header"})


def _parse_sequence(ros_type: str) -> tuple[bool, str]:
    """Return ``(is_array, element_type)`` for ROS sequence/array type strings."""
    if ros_type.startswith("sequence<") and ros_type.endswith(">"):
        inner = ros_type[len("sequence<") : -1].split(",", 1)[0].strip()
        return True, inner
    if "[" in ros_type and ros_type.endswith("]"):
        return True, ros_type.split("[", 1)[0].strip()
    return False, ros_type


def _is_string_type(ros_type: str) -> bool:
    return ros_type == "string" or ros_type.startswith("string<") or ros_type.startswith("wstring")


def _extract_constants(msg_cls: type[Any]) -> dict[str, Any]:
    """Collect public uppercase ROS message constants (e.g. BUILTIN, MODE_*)."""
    out: dict[str, Any] = {}
    for name in dir(msg_cls):
        if not name or name.startswith("_") or name != name.upper():
            continue
        if name in ("SLOT_TYPES",):
            continue
        val = getattr(msg_cls, name, None)
        if isinstance(val, (bool, int, float, str)):
            out[name] = val
    return out


def _describe_fields(
    proto: Any,
    *,
    prefix: str = "",
    builtin_hints: Mapping[str, Any] | None = None,
) -> list[dict[str, Any]]:
    """Recursively describe fields on a ROS message prototype instance."""
    hints = builtin_hints or {}
    fields: list[dict[str, Any]] = []
    field_types = proto.get_fields_and_field_types()
    for name, raw_type in field_types.items():
        path = f"{prefix}.{name}" if prefix else name
        val = getattr(proto, name)
        is_array, elem_type = _parse_sequence(raw_type)
        if is_array:
            kind = (
                "float"
                if elem_type in _FLOAT_TYPES
                else (
                    "int"
                    if elem_type in _INT_TYPES
                    else ("bool" if elem_type in _BOOL_TYPES else "string")
                )
            )
            entry: dict[str, Any] = {
                "name": name,
                "path": path,
                "kind": "array",
                "item": kind,
                "default": list(val),
            }
            if path in hints:
                entry["hint"] = hints[path]
            fields.append(entry)
            continue
        if raw_type in _FLOAT_TYPES:
            entry = {"name": name, "path": path, "kind": "float", "default": float(val)}
            if path in hints:
                entry["hint"] = hints[path]
            fields.append(entry)
        elif raw_type in _INT_TYPES:
            entry = {"name": name, "path": path, "kind": "int", "default": int(val)}
            if path in hints:
                entry["hint"] = hints[path]
            fields.append(entry)
        elif raw_type in _BOOL_TYPES:
            entry = {"name": name, "path": path, "kind": "bool", "default": bool(val)}
            if path in hints:
                entry["hint"] = hints[path]
            fields.append(entry)
        elif _is_string_type(raw_type):
            entry = {"name": name, "path": path, "kind": "string", "default": str(val)}
            if path in hints:
                entry["hint"] = hints[path]
            fields.append(entry)
        elif raw_type in _SKIP_MESSAGES:
            continue
        elif hasattr(val, "get_fields_and_field_types"):
            sub = _describe_fields(val, prefix=path, builtin_hints=hints)
            if sub:
                fields.append({"name": name, "path": path, "kind": "group", "fields": sub})
    return fields


def describe_goal(
    name: str,
    label: str,
    vehicle: str,
    goal_cls: type[Any],
    *,
    builtin_hints: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Build one JSON-serializable action descriptor from a ROS Goal class."""
    proto = goal_cls()
    return {
        "name": name,
        "label": label,
        "vehicle": vehicle,
        "fields": _describe_fields(proto, builtin_hints=builtin_hints),
        "constants": _extract_constants(goal_cls),
    }


def _index_fields(fields: list[dict[str, Any]]) -> dict[str, dict[str, Any]]:
    """Flatten schema fields into a ``{dotted_path: descriptor}`` lookup."""
    out: dict[str, dict[str, Any]] = {}
    for field in fields:
        if field["kind"] == "group":
            out.update(_index_fields(field["fields"]))
        else:
            out[field["path"]] = field
    return out


def _coerce(value: Any, desc: dict[str, Any]) -> Any:
    """Validate and coerce one scalar or array value against its field descriptor."""
    kind = desc["kind"]
    path = desc["path"]
    if kind == "float":
        if isinstance(value, bool):
            raise ValueError(f"{path} must be a number")
        out = float(value)
        if not math.isfinite(out):
            raise ValueError(f"{path} must be finite")
        return out
    if kind == "int":
        if isinstance(value, bool):
            raise ValueError(f"{path} must be an integer")
        if isinstance(value, float) and not value.is_integer():
            raise ValueError(f"{path} must be an integer")
        return int(value)
    if kind == "bool":
        if isinstance(value, bool):
            return value
        raise ValueError(f"{path} must be a boolean")
    if kind == "string":
        if not isinstance(value, str):
            raise ValueError(f"{path} must be a string")
        return value
    if kind == "array":
        if not isinstance(value, list):
            raise ValueError(f"{path} must be a list")
        item_desc = {"kind": desc["item"], "path": f"{path}[]"}
        return [_coerce(v, item_desc) for v in value]
    raise ValueError(f"unsupported field kind {kind!r} for {path}")


def _set_dotted(obj: Any, path: str, value: Any) -> None:
    """Assign ``value`` on a nested ROS message using a dotted field path."""
    parts = path.split(".")
    cur = obj
    for part in parts[:-1]:
        cur = getattr(cur, part)
    setattr(cur, parts[-1], value)


def apply_options(goal: Any, options: Mapping[str, Any] | None, schema: dict[str, Any]) -> Any:
    """Validate ``options`` (flat dotted keys) against ``schema`` and apply them to ``goal``.

    ``None`` or empty-string values are skipped so the field keeps its builtin default.
    Raises ``ValueError`` on unknown keys or invalid types/non-finite numbers.
    """
    if not options:
        return goal
    if not isinstance(options, Mapping):
        raise ValueError("options must be an object")
    index = _index_fields(schema["fields"])
    coerced: list[tuple[str, Any]] = []
    for key, raw in options.items():
        if key not in index:
            raise ValueError(f"unknown option {key!r} for action {schema['name']!r}")
        if raw is None or (
            isinstance(raw, str) and raw.strip() == "" and index[key]["kind"] != "string"
        ):
            continue
        coerced.append((key, _coerce(raw, index[key])))
    for path, val in coerced:
        _set_dotted(goal, path, val)
    return goal
