"""Shared logger for operator modules; rebound to the ROS node logger when available.

Stdlib ``logging`` is the fallback for ``--no-ros`` and unit tests. After
``bind(node.get_logger())``, messages go to ``/rosout`` under ``operator_bridge``.
"""

from __future__ import annotations

import logging
from typing import Any

_fallback = logging.getLogger("evader_operator")
_backend: Any = _fallback


def bind(ros_logger: Any) -> None:
    """Use a ROS node logger for subsequent messages."""
    global _backend
    _backend = ros_logger


def _format(msg: str, args: tuple[Any, ...]) -> str:
    """Apply ``%`` formatting when callers pass args (stdlib style)."""
    if not args:
        return msg
    return msg % args


def debug(msg: str, *args: Any, **kwargs: Any) -> None:
    """Log at debug."""
    _backend.debug(_format(msg, args), **kwargs)


def info(msg: str, *args: Any, **kwargs: Any) -> None:
    """Log at info."""
    _backend.info(_format(msg, args), **kwargs)


def warning(msg: str, *args: Any, **kwargs: Any) -> None:
    """Log at warning."""
    warn = getattr(_backend, "warning", None) or _backend.warn
    warn(_format(msg, args), **kwargs)


def warn(msg: str, *args: Any, **kwargs: Any) -> None:
    """Log at warning (alias)."""
    warning(msg, *args, **kwargs)


def error(msg: str, *args: Any, **kwargs: Any) -> None:
    """Log at error."""
    _backend.error(_format(msg, args), **kwargs)


def exception(msg: str, *args: Any, **kwargs: Any) -> None:
    """Log an error with exception info when the backend supports it."""
    text = _format(msg, args)
    exc = getattr(_backend, "exception", None)
    if exc is not None and _backend is _fallback:
        exc(text, **kwargs)
        return
    _backend.error(text, **kwargs)
