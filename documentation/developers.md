# Developers

Completions and doc pop-ups for the companion nodes come from a dev container. The sim does not run it, and a normal window on the Mac does not see `rclpy`.

```mermaid
flowchart LR
  repo[Repo on the Mac]
  ide[evader-companion ide]
  companion[evader-companion dev]
  sim[sim compose]
  repo -->|bind mount at /workspace| ide
  companion -->|base image| ide
  sim -->|runs| companion
```

`evader-companion:ide` is `evader-companion:dev` plus `git`. Cursor's language server runs in that container. The repository is bind-mounted at `/workspace`. [sim/compose.yaml](../sim/compose.yaml) and [ros/compose.yaml](../ros/compose.yaml) keep using `evader-companion:dev`. `./evadersim sim` does not start the editor container.

The host `.venv` is for host tools and pytest (`matplotlib`, `mcap` via `evader-py[analyze]`). The container interpreter is `/opt/.venv/bin/python`: NumPy, OpenCV, and `evader-py` as the companion image pins them.

## Open it

Build the companion image first, from `sim/`:

```bash
./evadersim build companion
```

In Cursor, **Dev Containers: Reopen in Container**. After a companion rebuild, **Dev Containers: Rebuild Container**. The `ide` tag does not follow the base tag until that rebuild.

The container does not set `ROS_DOMAIN_ID` and it is not on the sim network. The sim uses domain 11.

## Why the environment is on the image

[ros/docker/entrypoint.sh](../ros/docker/entrypoint.sh) sources the ROS setup files and reinstalls `evader-py` on every start. The editor image clears that entrypoint. Cursor starts the language server and the terminals with `docker exec`, and `docker exec` inherits `ENV` from the image and `containerEnv` from [.devcontainer/devcontainer.json](../.devcontainer/devcontainer.json). It does not inherit variables a shell sourced and then `exec`'d.

Those `ENV` lines are the entrypoint's environment:

```bash
docker run --rm evader-companion:dev printenv
```

`PYTHONPATH` is the exception. It is set only in the dev container, because the mounted tree exists only there, and it has to come first:

1. `/workspace/evader-py`
2. `/workspace/sim/evadersim-py`
3. `/workspace/ros/src/evader_interfaces` (includes `evader_msg_io`)
4. `/workspace/ros/src/evader_estimation`
5. `/workspace/ros/src/evader_perception`
6. `/workspace/ros/src/evader_guidance`
7. `/workspace/ros/src/evader_operator`
8. `/opt/evader/lib/python3.12/site-packages`
9. `/opt/ros/jazzy/lib/python3.12/site-packages`
10. `/opt/evader-py`

The same list is `python.analysis.extraPaths`. Edits in the mount win over the copy baked into the image. `evader_interfaces` is `ament_cmake`: its Python modules exist only in the install prefix, so a change to a message shows up in the editor after the companion image is rebuilt and the dev container is rebuilt from it.

`LD_LIBRARY_PATH` in the editor image names `aarch64-linux-gnu`, which is what this companion image printed. Recapture `printenv` when the companion environment changes, and put the new values in [.devcontainer/Dockerfile](../.devcontainer/Dockerfile).

`./evadersim` builds the companion image as the host user. The editor image keeps that user. There is no `pyrightconfig.json` at the repository root: those Linux paths would be wrong in a window that is not the dev container.

Members that exist only on a pybind extension have no Python source. The wrappers and the generated messages do.

## Style

Python has a floor and two runtimes. [`evader-py/pyproject.toml`](../evader-py/pyproject.toml) requires 3.11 or newer. The host `.venv` is that interpreter, for host tools and pytest. The `python3` shipped with macOS may be older than 3.11, so it is not the interpreter for this repo. The companion image and the sim image are Ubuntu 24.04, so they run 3.12: `/opt/.venv/bin/python` in the companion, `python3` in the Gazebo image. A newer host venv is allowed. It does not raise the floor. Ruff's `target-version` is `py311`, so a rewrite stays valid on 3.11 and on the 3.12 images.

Ruff formats Python. The formatting matches Black: 100 columns, 4-space indent, double quotes. clang-format formats C and C++ in the ROS 2 style (Google, 100 columns, 2-space indent). The configs are `ruff.toml`, `.clang-format`, and `.editorconfig` at the repo root. Ruff is a host tool. The companion image does not install it.

```bash
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/pre-commit install
```

Save formats the open Python or C/C++ file. The dev container installs the Ruff and clang-format extensions; reopen the container after this file changes so those extensions install. An agent edit runs `.cursor/hooks/format.sh` on that file. A commit runs `ruff check --fix` and `ruff format` against the staged Python files (pre-commit). On save, the editor uses the root `ruff.toml`. `clang-format` has to be on `PATH` before a C++ file is formatted (`brew install clang-format`). There are no C++ sources yet.

A package that owns its own formatter is listed in `ruff.toml` `extend-exclude` so the root run leaves it alone. Generated trees (`ros/build`, `sim/results`, …) are excluded the same way.

The check also requires all of the following. The formatter rewrites layout and imports. It does not add the missing annotations or docstrings, convert existing `os.path` calls, remove a `print`, or split a complex function.

- An annotation on every parameter and every return, including tests and private functions. `self` and `cls` are not annotated. `Any` is allowed.
- A docstring on every module, class, function, and method, including `__init__` and magic methods. One sentence is enough. `Args` and `Returns` sections are not required, and the existing paragraphs stay in their present voice. Mathematical symbols in that prose stay.
- Filesystem paths use `pathlib`. `os.path` and the `open` builtin fail the check.
- McCabe complexity at most 15. A function stays within 8 arguments, 8 returns, 16 branches, and 60 statements.
- No `print`. A ROS node logs with `get_logger()`. Other code returns the message or the result to its caller.
