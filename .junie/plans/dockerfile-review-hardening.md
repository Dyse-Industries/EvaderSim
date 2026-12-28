---
sessionId: session-261228-195415-tazl
---

# Requirements

### Goal
Propose a higher-security container contract, apply the primary `.devcontainer/Dockerfile` cleanup and conditionally narrow Git's safe-directory exception in `sim/docker/Dockerfile`, then build-test the changes. Preserve existing runtime identity contracts unless separately approved.

### Scope
- Cover `.devcontainer/Dockerfile`, `evader-py/docker/Dockerfile`, `ros/docker/Dockerfile`, and `sim/docker/Dockerfile`, plus the Compose and devcontainer configuration that determines their use.
- Prioritize the duplicated root/non-root `sudo` branches in `.devcontainer/Dockerfile`.
- Preserve documented image roles, multi-architecture builds, pinned source references, and intentional root/host-user behavior.

# Technical Design

### Current Implementation
- `.devcontainer/Dockerfile` uses separate `id -u` branches for apt/git operations and the Ruff symlink; `devcontainer.json` builds it from `evader:ros` and retains that image's user.
- `ros/docker/Dockerfile` has `companion` and `companion-headless` targets. Its configurable UID/GID creation grants the selected user `NOPASSWD:ALL`; Compose and `documentation/compose.md` describe distinct host-user and root use cases.
- `sim/docker/Dockerfile` has `sitl` and `gazebo` stages and sets global Git `safe.directory` to `*` during the ArduPilot build.
- `evader-py/docker/Dockerfile` uses `analysis` and `tex` stages. The Dockerfiles already consistently remove apt package lists after installation.

### Proposed Review Output
- Recommend replacing the repeated branches in `.devcontainer/Dockerfile` with a `SUDO` prefix resolved once per `RUN` (empty when unavailable, otherwise the available `sudo` command), then reuse it for privileged operations.
- Assess whether `sim/docker/Dockerfile` can scope Git's `safe.directory` exception to `/ardupilot`; recommend narrowing only if the existing build still works.
- Record the broad passwordless sudo rule in `ros/docker/Dockerfile` as a security trade-off, but do not remove or narrow it without confirming the devcontainer use case.
- Do not impose non-root runtime defaults or otherwise change the field, simulation, and headless image contracts; document any further hardening candidates separately from low-risk cleanup.
- Propose a least-privilege alternative that avoids placing user passwords in images or runtime configuration, and leaves host permission changes to administrators; do not implement this broader contract without approval.

# Validation

### Review Checks
- Trace each Dockerfile to its build invocation and Compose/devcontainer consumer, including the `companion-headless` target.
- Verify recommendations against `documentation/compose.md` and the documented runtime identity requirements.
- Validate the changed Dockerfile targets and relevant Compose configuration; do not treat a review-only pass as a successful image build.

# Delivery Steps

### ✓ Step 1: Inventory Dockerfile contracts and concrete findings
The review identifies each image's build targets, consumers, and behavior constraints before recommending changes.
- Inspect the four Dockerfiles alongside `.devcontainer/devcontainer.json`, `sim/compose.yaml`, `ros/compose.yaml`, and the headless Compose overrides.
- Cross-check image roles and user/root expectations against `documentation/compose.md` and the documented build commands.
- Record low-risk cleanup opportunities separately from security trade-offs that could change runtime behavior.

### ✓ Step 2: Deliver prioritized cleanup and hardening recommendations
A concise review report ranks specific recommendations and states their behavioral boundaries.
- Present the `SUDO` prefix simplification for `.devcontainer/Dockerfile` as the primary cleanup.
- Assess narrowing `safe.directory '*'` in `sim/docker/Dockerfile` and flag the passwordless sudo rule in `ros/docker/Dockerfile` without changing either contract implicitly.
- Include validation checks for the affected Dockerfile targets and Compose configurations if implementation is approved later.

### ✓ Step 3: Propose a higher-security container contract
The alternative contract explains least-privilege runtime identity and why container-injected user credentials are not the preferred control.
- State the proposal before editing Dockerfiles.
- Keep the existing ROS sudo rule and documented runtime identities unchanged pending approval.

### ✓ Step 4: Apply the primary cleanup and conditional hardening
The `.devcontainer` privilege branches are simplified and the simulator Git trust exception is narrowed only if build validation supports it.
- Reuse a per-`RUN` `SUDO` prefix for privileged operations in `.devcontainer/Dockerfile`.
- Attempt to scope Git `safe.directory` to `/ardupilot` in `sim/docker/Dockerfile`; retain the wildcard if the build requires it.

### ✓ Step 5: Build-test and report
Build validation covers the changed targets and reports any environment limitation or failure without changing image contracts.
- Build the devcontainer image and the `sitl` target; run relevant Compose configuration checks where available.
- Summarize changes, test evidence, and any remaining security decision.