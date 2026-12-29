# Contributing

Completions and doc pop-ups for the companion nodes come from a dev container. The sim does not run it, and a normal window on the Mac does not see `rclpy`.

```mermaid
flowchart LR
  repo[Repo on the Mac]
  ide["editor image"]
  ros["evader:ros"]
  sim[sim compose]
  repo -->|bind mount at /workspace| ide
  ros -->|base image| ide
  sim -->|runs| ros
```

The editor image is `evader:ros` plus git, pymavlink, and Ruff. The ROS image supplies the Gazebo Python bindings. Cursor's language server runs in that container. The repository is bind-mounted at `/workspace`. [`evadersim-py/docker/compose.yaml`](evadersim-py/docker/compose.yaml) and [`ros/compose.yaml`](ros/compose.yaml) use `evader:ros`. `evadersim sim` does not start the editor container.

The host `.venv` is for host tools and pytest. Pip installs the packages editable and reads dependencies from each package:

```bash
python3 -m venv .venv
.venv/bin/pip install \
  -e "./evader-py[companion,property]" \
  -e "./evadersim-py[test]" \
  -e ./ros/src/evader_description \
  -e ./ros/src/evader_guidance \
  -e ./ros/src/evader_estimation \
  -e ./ros/src/evader_perception \
  -e ./ros/src/evader_operator \
  -e ./ros/src/evader_interfaces
```

Run the tests from the repository root:

```bash
source .venv/bin/activate
pytest
```

In the ROS container, `pytest` from the repository root also runs the ROS node tests.

The container interpreter is `/usr/bin/python3`; the editable packages are installed into the user's site-packages.

## Open it

Build the ROS image first:

```bash
evadersim build companion
```

In Cursor, **Dev Containers: Reopen in Container**. After an image rebuild, **Dev Containers: Rebuild Container**. The editor image does not follow `evader:ros` until that rebuild.

The container does not set `ROS_DOMAIN_ID` and it is not on the sim network. The sim uses domain 11.

## Why the environment is on the image

[`ros/docker/entrypoint.sh`](ros/docker/entrypoint.sh) sources the ROS setup files. The editor image clears that entrypoint. Cursor starts the language server and the terminals with `docker exec`, and `docker exec` inherits `ENV` from the image. It does not inherit variables a shell sourced and then `exec`'d.

The dev container's `postCreateCommand` installs the Python packages editable from the mount, so an edit of those trees is what the editor imports. Its `PYTHONPATH` includes the generated message install and ROS/Gazebo vendor packages, but excludes `/ws/build` so it does not shadow editable sources. `evader_interfaces` messages are generated into the image install, so a message change shows up after the ROS image is rebuilt and the dev container is rebuilt from it.

The editor image copies the sourced ROS paths into `ENV` because language-server processes use `docker exec`. Refresh the ROS, Python, and library paths in [`.devcontainer/Dockerfile`](.devcontainer/Dockerfile) when the companion environment changes.

`evadersim` builds `evader:ros` as the host user. The editor image keeps that user. There is no `pyrightconfig.json` at the repository root: those Linux paths would be wrong in a window that is not the dev container.

Members that exist only on a pybind extension have no Python source. The wrappers and the generated messages do.

## Style

Python has a floor and two runtimes. [`evader-py/pyproject.toml`](evader-py/pyproject.toml) requires 3.12 or newer. The companion image uses `/usr/bin/python3`; the sim image uses `/opt/.venv/bin/python`. Both images are Ubuntu 24.04 and run Python 3.12. A newer host venv is allowed. It does not raise the floor.

Ruff formats Python. The formatting matches Black: 100 columns, 4-space indent, double quotes. clang-format formats C and C++ in the ROS 2 style (Google, 100 columns, 2-space indent). The configs are `ruff.toml`, `.clang-format`, and `.editorconfig` at the repo root. Ruff is installed in the host venv and editor image; the companion image does not install it.

```bash
.venv/bin/pip install -e "./evader-py[dev]"
.venv/bin/pre-commit install
```

Save formats the open Python or C/C++ file. The dev container installs the Ruff and clang-format extensions; reopen the container after this file changes so those extensions install. A commit runs `ruff check --fix` and `ruff format` against the staged Python files (pre-commit). On save, the editor uses the root `ruff.toml`. `clang-format` has to be on `PATH` before a C++ file is formatted (`brew install clang-format`). There are no C++ sources yet.

A package that owns its own formatter is listed in `ruff.toml` `extend-exclude` so the root run leaves it alone. Generated trees (`ros/build`, `sim`, …) are excluded the same way.

The check also requires all of the following. The formatter rewrites layout and imports. It does not add the missing annotations or docstrings, convert existing `os.path` calls, remove a `print`, or split a complex function.

- An annotation on every parameter and every return, including tests and private functions. `self` and `cls` are not annotated. `Any` is allowed.
- A docstring on every module, class, function, and method, including `__init__` and magic methods. One sentence is enough. `Args` and `Returns` sections are not required, and the existing paragraphs stay in their present voice. Mathematical symbols in that prose stay.
- Filesystem paths use `pathlib`. `os.path` and the `open` builtin fail the check.
- McCabe complexity at most 15. A function stays within 8 arguments, 8 returns, 16 branches, and 60 statements.
- No `print`. A ROS node logs with `get_logger()`. Other code returns the message or the result to its caller.
