"""Confirm this interpreter has evadersim-py installed."""

import importlib.metadata as md
import importlib.resources
import sys

_ASSET_FILES = (
    "assets/worlds/air_ground.sdf",
    "assets/worlds/offroad_drive.sdf",
    "assets/params/uav.parm",
    "assets/params/ugv.parm",
    "assets/params/ugv_sim.parm",
    "assets/params/sitl_nolog.parm",
)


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


def check_assets(pkg: str, files: tuple[str, ...]) -> bool:
    """Check that package data files are present."""
    root = importlib.resources.files(pkg)
    missing = [rel for rel in files if not (root / rel).is_file()]
    for rel in missing:
        sys.stderr.write(f"{pkg}: missing {rel}\n")
    return not missing


def main() -> int:
    """Run evadersim-py environment checks."""
    if not (check_dist("evadersim-py") and check_import("evadersim_py")):
        return 1
    return 0 if check_assets("evadersim_py", _ASSET_FILES) else 1


if __name__ == "__main__":
    raise SystemExit(main())
