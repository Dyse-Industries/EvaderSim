"""Manifest hashing, weights-tag path resolution, and ``cohort_id`` derivation.

Pure stdlib: does not import model implementations, NumPy, or learned-model loaders.
"""

from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path
from typing import Any

# Rover descriptions (Gazebo spawns them; the companion publishes them on /ugv/robot_description).
ROVER_DESCRIPTION_MODELS = "ros/src/evader_description/models"

# Bump when the keys of the run manifest change; `evadersim prune --stale` reads it.
MANIFEST_SCHEMA = 1


class WeightsVersionError(LookupError):
    """Raised when a requested component weight version or artifact does not exist."""


class WeightsIntegrityError(ValueError):
    """Raised when a weights file's computed SHA-256 differs from its declared digest."""


def canonical_sha256(obj: Any) -> str:
    """Return hex SHA-256 of ``obj`` using canonical sorted-key JSON encoding."""
    payload = json.dumps(obj, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def file_sha256(path: Path) -> str:
    """Return hex SHA-256 of ``path`` from its raw bytes."""
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_weights_path(
    weights_root: Path,
    component: str,
    version: str,
    artifact: str | None = None,
) -> Path:
    """Resolve ``(component, version)`` to its weights directory or named artifact path.

    Returns a ``Path`` without loading weights. Raises ``WeightsVersionError`` if the
    version directory (or requested artifact) does not exist rather than falling back.
    """
    if not component or not version:
        raise WeightsVersionError("component and version must be non-empty")
    version_dir = weights_root / component / version
    if not version_dir.is_dir():
        raise WeightsVersionError(
            f"unknown weights version {version!r} for component {component!r}"
        )
    if artifact is None:
        return version_dir
    artifact_path = version_dir / artifact
    if not artifact_path.is_file():
        raise WeightsVersionError(
            f"missing artifact {artifact!r} in weights version {version!r} for {component!r}"
        )
    return artifact_path


def descriptor_hashes(desc: dict[str, Any], *, base_dir: Path | None = None) -> dict[str, Any]:
    """Compute content hashes for one descriptor and verify any available external weights.

    - Declared ``weights.sha256`` vs. computed bytes mismatch raises ``WeightsIntegrityError``.
    - Missing weights file leaves ``weights_status`` as ``"unverified"``.
    """
    weights = desc.get("weights")
    weights_sha: str | None = None
    weights_status: str | None = None
    if isinstance(weights, dict):
        declared = str(weights["sha256"]) if weights.get("sha256") else None
        wpath: Path | None = None
        if weights.get("path"):
            candidate = Path(str(weights["path"]))
            if not candidate.is_absolute() and base_dir is not None:
                candidate = base_dir / candidate
            wpath = candidate

        if wpath is not None and wpath.is_file():
            computed = file_sha256(wpath)
            if declared is not None and computed != declared:
                raise WeightsIntegrityError(
                    f"weights digest mismatch for {wpath}: declared {declared}, computed {computed}"
                )
            weights_sha = computed
            weights_status = "verified"
        else:
            weights_sha = declared
            weights_status = "unverified"

    out: dict[str, Any] = {
        "base": str(desc["base"]),
        "params_sha256": canonical_sha256(desc.get("params", {})),
        "noise_sha256": canonical_sha256(desc["noise"]) if "noise" in desc else None,
        "weights_sha256": weights_sha,
    }
    if weights_status is not None:
        out["weights_status"] = weights_status
    return out


def _git_info(repo_root: Path) -> dict[str, Any]:
    commit = "unknown"
    dirty: bool | None = None
    try:
        res = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=repo_root,
            check=False,
            capture_output=True,
            text=True,
        )
        if res.returncode == 0 and res.stdout.strip():
            commit = res.stdout.strip()
        st = subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=repo_root,
            check=False,
            capture_output=True,
            text=True,
        )
        if st.returncode == 0:
            dirty = bool(st.stdout.strip())
    except OSError:
        pass
    return {"git_commit": commit, "git_dirty": dirty}


def collect_env_sw(
    repo_root: Path,
    *,
    world_file: str | Path | None = None,
    image_digests: dict[str, str] | None = None,
    rover_model: str | None = None,
) -> dict[str, Any]:
    """Collect environment (world, SDFs, ArduPilot parms, images) and software (git) identity.

    When ``rover_model`` is set, also records the active rover SDF path/hash so two
    runs that spawn different vehicles get distinct ``cohort_id`` values even though
    every ``models/*/model.sdf`` is listed under ``model_sdfs``.
    """
    sim_assets = repo_root / "sim" / "assets"
    model_sdfs: dict[str, str] = {
        str(path.relative_to(repo_root)): file_sha256(path)
        for models_dir, pattern in (
            (sim_assets / "models", "*/model.sdf"),
            (repo_root / ROVER_DESCRIPTION_MODELS, "*/model.urdf"),
        )
        for path in sorted(models_dir.glob(pattern))
    }

    parms: dict[str, str] = {}
    if (sim_assets / "params").is_dir():
        for parm in sorted((sim_assets / "params").glob("*.parm")):
            rel = str(parm.relative_to(repo_root))
            parms[rel] = file_sha256(parm)

    world_rel: str | None = None
    world_sha: str | None = None
    if world_file is not None:
        wp = Path(world_file)
        if not wp.is_file() and str(world_file).startswith("/sim/"):
            wp = repo_root / "sim" / str(world_file).removeprefix("/sim/")
        elif not wp.is_absolute():
            wp = repo_root / wp
        if wp.is_file():
            try:
                world_rel = str(wp.resolve().relative_to(repo_root.resolve()))
            except ValueError:
                world_rel = str(wp)
            world_sha = file_sha256(wp)
        else:
            world_rel = str(world_file)

    active_model = rover_model or "evadersim_rover"
    rover_sdf_rel = f"{ROVER_DESCRIPTION_MODELS}/{active_model}/model.urdf"
    rover_sdf_path = repo_root / rover_sdf_rel
    rover_sdf_sha = file_sha256(rover_sdf_path) if rover_sdf_path.is_file() else None

    return {
        "env": {
            "world_file": world_rel,
            "world_sha256": world_sha,
            "rover_model": active_model,
            "rover_sdf": rover_sdf_rel if rover_sdf_sha is not None else None,
            "rover_sdf_sha256": rover_sdf_sha,
            "model_sdfs": model_sdfs,
            "ardupilot_parms": parms,
            "image_digests": dict(image_digests or {}),
        },
        "sw": _git_info(repo_root),
    }


def find_env_sw_for_bag(bag_path: Path) -> dict[str, Any] | None:
    """Locate ``env_manifest.json`` written beside a sim run's ``run.json`` if present."""
    candidates = [
        bag_path.parent / "env_manifest.json",
        bag_path.parent.parent / "env_manifest.json",
        bag_path.parent.parent.parent / "env_manifest.json",
    ]
    for path in candidates:
        if path.is_file():
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                if isinstance(data, dict) and "env" in data and "sw" in data:
                    return data
            except (OSError, json.JSONDecodeError):
                continue
    return None


def build_run_manifest(
    run_id: str,
    descriptors: dict[str, dict[str, Any]],
    *,
    base_dir: Path | None = None,
    env_sw: dict[str, Any] | None = None,
    source: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Build ``manifest.json`` for one run and derive ``cohort_id``.

    ``cohort_id`` always hashes model descriptors. When both env and sw are present they
    are folded into the same hash; otherwise they are recorded as null and runs still
    cohort by model content.
    """
    model_hashes = {
        name: descriptor_hashes(desc, base_dir=base_dir)
        for name, desc in sorted(descriptors.items())
    }

    if env_sw and env_sw.get("env") is not None and env_sw.get("sw") is not None:
        env = env_sw["env"]
        sw = env_sw["sw"]
        payload: dict[str, Any] = {"model": model_hashes, "env": env, "sw": sw}
    else:
        env = None
        sw = None
        payload = {"model": model_hashes}

    cohort_id = canonical_sha256(payload)[:16]

    manifest: dict[str, Any] = {
        "schema": MANIFEST_SCHEMA,
        "run_id": run_id,
        "cohort_id": cohort_id,
        "model": model_hashes,
        "env": env,
        "sw": sw,
    }
    if source is not None:
        manifest["source"] = dict(source)
    return manifest


def write_manifest(path: Path, manifest: dict[str, Any]) -> None:
    """Write ``manifest.json`` to ``path``."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(manifest, handle, indent=2)
        handle.write("\n")
