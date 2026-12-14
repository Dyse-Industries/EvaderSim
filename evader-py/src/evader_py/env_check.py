"""Confirm this interpreter has evader-py installed."""

import importlib.metadata as md
import sys


def check_dist(dist: str) -> bool:
    """Check that a distribution is installed."""
    try:
        md.distribution(dist)
    except md.PackageNotFoundError:
        sys.stderr.write(f"{dist} not installed\n")
        return False
    return True


def check_import(mod: str) -> bool:
    """Check that a module imports."""
    try:
        __import__(mod)
    except (ImportError, OSError) as e:
        sys.stderr.write(f"import failed: {e}\n")
        return False
    return True


def main() -> int:
    """Run evader-py environment checks."""
    ok = check_dist("evader-py")
    ok &= check_import("evader_py.cli")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
