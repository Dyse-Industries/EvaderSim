#!/usr/bin/env python3
"""Companion image: evader packages installed, pip NumPy and OpenCV ahead of apt's."""

import importlib
import importlib.metadata as md
import sys


def _load_pins(dist_name: str) -> dict[str, str]:
    """Exact ``==`` pins in a distribution's requirements, by lower-case name."""
    try:
        reqs = md.requires(dist_name) or ()
    except md.PackageNotFoundError:
        return {}

    pins: dict[str, str] = {}
    for req in reqs:
        spec = req.split(";")[0].strip()
        if "==" in spec:
            name, version = spec.split("==", 1)
            pins[name.split("[")[0].strip().lower()] = version.strip()
    return pins


def try_dists(dists: list[str]) -> bool:
    """Check that each distribution is installed."""
    for dist in dists:
        try:
            md.distribution(dist)
        except md.PackageNotFoundError:
            sys.stderr.write(f"{dist} not installed\n")
            return False
    return True


def try_imports(mods: list[str]) -> bool:
    """Check that each module imports."""
    for mod in mods:
        try:
            __import__(mod)
        except ImportError as e:
            sys.stderr.write(f"import failed: {e}\n")
            return False
    return True


def check_evader_pinned_version(dist: str, mod_name: str, reqs: dict[str, str]) -> bool:
    """Check that the imported module's version is evader-py's pin."""
    target_version = reqs.get(dist)
    if target_version is None:
        sys.stderr.write(f"evader-py has no pinned version for {dist}\n")
        return False

    mod = importlib.import_module(mod_name)
    # OpenCV wheels append a build number (5.1.0.95) that cv2.__version__ omits
    if mod.__version__ != ".".join(target_version.split(".")[:3]):
        sys.stderr.write(
            f"\nfound {mod_name} {mod.__version__} at {mod.__file__}: "
            f"evader-py expects {dist}=={target_version}\n"
        )
        return False
    return True


def main() -> int:
    """Return 0 when the evader packages and the pinned NumPy and OpenCV are in place."""
    if not try_dists(["evader-py", "evadersim-py"]):
        return 1

    if not try_imports(["cv2", "numpy", "evader_py"]):
        return 1

    pins = _load_pins("evader-py")
    ok = check_evader_pinned_version("numpy", "numpy", pins)
    ok &= check_evader_pinned_version("opencv-python-headless", "cv2", pins)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
