"""Run the tests from this checkout's ``src/`` whether or not evader-py is installed.

``sys.path`` covers in-process imports; ``PYTHONPATH`` covers the tests that start
``python -m evader_py`` in a subprocess.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

SRC = str(Path(__file__).resolve().parents[1] / "src")

if SRC not in sys.path:
    sys.path.insert(0, SRC)
_paths = os.environ.get("PYTHONPATH", "").split(os.pathsep)
if SRC not in _paths:
    os.environ["PYTHONPATH"] = os.pathsep.join(p for p in [SRC, *_paths] if p)
