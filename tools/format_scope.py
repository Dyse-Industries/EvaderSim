#!/usr/bin/env python3
"""Report which trees use the root formatter, and format those trees."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
if sys.version_info < (3, 11):
    _venv_python = _ROOT / ".venv" / "bin" / "python"
    if _venv_python.is_file() and os.environ.get("FORMAT_SCOPE_REEXEC") != "1":
        os.environ["FORMAT_SCOPE_REEXEC"] = "1"
        os.execv(str(_venv_python), [str(_venv_python), *sys.argv])
    sys.stderr.write(
        "Python 3.11 or newer is required. Create the host venv with 3.11+\n"
        "and install requirements-dev.txt. See documentation/developers.md.\n"
    )
    raise SystemExit(0 if "--file" in sys.argv else 1)

ROOT = _ROOT
OVERRIDES = ROOT / "format-overrides.txt"
RUFF_CONFIG = ROOT / "ruff.toml"
CLANG_FORMAT = ROOT / ".clang-format"

PY_SUFFIXES = {".py"}
CPP_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}
FORMATTER_NAMES = {"ruff.toml", ".ruff.toml", ".clang-format", "pyproject.toml"}
WALK_SKIP = {
    ".git",
    ".venv",
    "venv",
    "__pycache__",
    ".ruff_cache",
    ".mypy_cache",
    ".pytest_cache",
    "node_modules",
    "notebooks",
}

INSTALL = (
    "ruff is not installed. From the repository root:\n"
    "  .venv/bin/pip install -r requirements-dev.txt\n"
    "See documentation/developers.md.\n"
)


def main(argv: list[str]) -> int:
    """Print the scope report, and format when asked."""
    if "--file" in argv:
        return format_file(Path(argv[argv.index("--file") + 1]))
    report = render_report()
    sys.stdout.write(report)
    if "--apply" in argv:
        return apply_tree()
    return 0


def subprojects() -> list[Path]:
    """Return evader-py, sim, and each ROS package."""
    found: list[Path] = []
    for name in ("evader-py", "sim"):
        path = ROOT / name
        if path.is_dir():
            found.append(path)
    ros_src = ROOT / "ros" / "src"
    if ros_src.is_dir():
        for package in sorted(ros_src.iterdir()):
            if (package / "package.xml").is_file():
                found.append(package)
    return found


def owned_formatter_dirs() -> list[Path]:
    """Return directories below the root that carry their own formatter."""
    found: list[Path] = []
    for current, filenames in _walk():
        if current == ROOT:
            continue
        for name in filenames:
            if name in FORMATTER_NAMES and _is_formatter(current / name):
                found.append(current)
                break
    return sorted(set(found))


def render_report() -> str:
    """Return one status row per sub-project and owned-formatter directory."""
    owned = owned_formatter_dirs()
    forced = _overrides()
    lines = ["format scope"]
    seen: set[Path] = set()
    for project in subprojects():
        lines.append(_row(project, owned, forced))
        seen.add(project)
    for directory in owned:
        if directory not in seen:
            lines.append(_row(directory, owned, forced))
    if not lines[1:]:
        lines.append("  (no sub-projects)")
    return "\n".join(lines) + "\n"


def format_file(path: Path) -> int:
    """Format one file, or report that its tree is skipped."""
    resolved = path if path.is_absolute() else ROOT / path
    status, why = _classify(resolved, owned_formatter_dirs(), _overrides())
    if status == "skip":
        sys.stderr.write(f"skip  {_rel(resolved)}  {why}\n")
        return 0
    if resolved.suffix in PY_SUFFIXES:
        return _ruff_on([resolved], fix=True, check=False)
    if resolved.suffix in CPP_SUFFIXES:
        return _clang_format_files([resolved], missing_is_error=False)
    return 0


def apply_tree() -> int:
    """Format every in-scope file, then run the Python check."""
    code = _ruff_on([ROOT], fix=True, check=True)
    code |= _clang_format_tree()
    return code


def _row(directory: Path, owned: list[Path], forced: set[Path]) -> str:
    """Return the report line for one directory."""
    status, why = _classify(directory, owned, forced)
    suffix = f"  {why}" if why else ""
    return f"  {status:<8} {_rel(directory)}{suffix}"


def _classify(path: Path, owned: list[Path], forced: set[Path]) -> tuple[str, str]:
    """Return root, skip, or override, and the formatter filename when there is one."""
    nearest: Path | None = None
    for directory in owned:
        covers = path == directory or directory in path.parents
        closer = nearest is None or len(directory.parts) > len(nearest.parts)
        if covers and closer:
            nearest = directory
    if nearest is None:
        return "root", ""
    if any(path == item or item in path.parents for item in forced):
        return "override", _formatter_name(nearest)
    return "skip", _formatter_name(nearest)


def _overrides() -> set[Path]:
    """Return the directories listed in format-overrides.txt."""
    if not OVERRIDES.is_file():
        return set()
    found: set[Path] = set()
    for raw in OVERRIDES.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if line:
            found.add((ROOT / line).resolve())
    return found


def _formatter_name(directory: Path) -> str:
    """Return the formatter config filename in a directory."""
    for name in ("ruff.toml", ".ruff.toml", ".clang-format", "pyproject.toml"):
        candidate = directory / name
        if candidate.is_file() and _is_formatter(candidate):
            return name
    return "formatter config"


def _is_formatter(path: Path) -> bool:
    """Return whether this file is a formatter config of its own."""
    if path.parent == ROOT:
        return False
    if path.name in {"ruff.toml", ".ruff.toml", ".clang-format"}:
        return True
    if path.name != "pyproject.toml":
        return False
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("[tool.ruff") or stripped.startswith("[tool.black"):
            return True
    return False


def _walk() -> list[tuple[Path, list[str]]]:
    """Walk the repo, pruning caches, notebooks, and generated trees."""
    found: list[tuple[Path, list[str]]] = []
    for dirpath, dirnames, filenames in os.walk(ROOT):
        current = Path(dirpath)
        dirnames[:] = sorted(
            name
            for name in dirnames
            if name not in WALK_SKIP and not name.startswith(".") and not _excluded(current / name)
        )
        found.append((current, filenames))
    return found


def _excluded(path: Path) -> bool:
    """Return whether a path is a generated tree the formatter never enters."""
    try:
        parts = path.relative_to(ROOT).parts
    except ValueError:
        return True
    prefixes = (
        ("ros", "build"),
        ("ros", "install"),
        ("ros", "log"),
        ("sim", "results"),
        ("target",),
    )
    return any(parts[: len(prefix)] == prefix for prefix in prefixes)


def _skip_dirs() -> list[Path]:
    """Return owned-formatter directories the root run leaves alone."""
    owned = owned_formatter_dirs()
    forced = _overrides()
    skipped: list[Path] = []
    for directory in owned:
        status, _why = _classify(directory, owned, forced)
        if status == "skip":
            skipped.append(directory)
    return skipped


def _ruff_on(paths: list[Path], *, fix: bool, check: bool) -> int:
    """Run Ruff on paths. A missing binary fails a tree run and ignores one file."""
    binary = _ruff_binary()
    if binary is None:
        sys.stderr.write(INSTALL)
        return 0 if paths != [ROOT] else 1
    code = 0
    if fix:
        code |= _run(_ruff_args(binary, "check", "--fix-only", paths))
        code |= _run(_ruff_args(binary, "format", None, paths))
    if check:
        code |= _run(_ruff_args(binary, "check", None, paths))
    return code


def _ruff_args(binary: Path, command: str, flag: str | None, paths: list[Path]) -> list[str]:
    """Build a Ruff command that uses the root config and skips owned trees."""
    args = [str(binary), command, "--config", str(RUFF_CONFIG)]
    if flag is not None:
        args.append(flag)
    for directory in _skip_dirs():
        args.extend(["--extend-exclude", _rel(directory)])
    args.extend(str(path) for path in paths)
    return args


def _ruff_binary() -> Path | None:
    """Return a Ruff binary that runs, preferring the host venv."""
    candidates = [ROOT / ".venv" / "bin" / "ruff"]
    found = shutil.which("ruff")
    if found is not None:
        candidates.append(Path(found))
    for candidate in candidates:
        if _runs(candidate, "version"):
            return candidate
    return None


def _clang_format_tree() -> int:
    """Format in-scope C and C++ files. No sources and no binary is success."""
    files = _cpp_files()
    if not files:
        return 0
    return _clang_format_files(files, missing_is_error=True)


def _clang_format_files(files: list[Path], *, missing_is_error: bool) -> int:
    """Format C and C++ files. A missing binary fails a tree run only."""
    binary = shutil.which("clang-format")
    if binary is None:
        sys.stderr.write("clang-format is not on PATH. C++ files were not formatted.\n")
        return 1 if missing_is_error else 0
    owned = owned_formatter_dirs()
    forced = _overrides()
    code = 0
    for path in files:
        status, _why = _classify(path, owned, forced)
        style = f"file:{CLANG_FORMAT}" if status == "override" else "file"
        code |= _run([binary, f"-style={style}", "-i", str(path)])
    return code


def _cpp_files() -> list[Path]:
    """Return in-scope C and C++ sources."""
    owned = owned_formatter_dirs()
    forced = _overrides()
    files: list[Path] = []
    for current, filenames in _walk():
        for name in filenames:
            path = current / name
            if path.suffix not in CPP_SUFFIXES:
                continue
            status, _why = _classify(path, owned, forced)
            if status != "skip":
                files.append(path)
    return files


def _runs(binary: Path, *args: str) -> bool:
    """Return whether a binary exists and accepts these arguments."""
    if not binary.is_file():
        return False
    try:
        result = subprocess.run([str(binary), *args], capture_output=True, timeout=20, check=False)
    except OSError:
        return False
    return result.returncode == 0


def _run(args: list[str]) -> int:
    """Run a command from the repo root and return its exit code."""
    completed = subprocess.run(args, cwd=ROOT, check=False)
    return completed.returncode


def _rel(path: Path) -> str:
    """Return a path relative to the repo root when it is inside the repo."""
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
