# ADR-0003: Python and environments

**Status:** Accepted (2026-12-15)

## Context

Milestone 1 requires Python, NumPy, Pinocchio (including `coal` for later whole-arm collision checks), MeshCat, and `motorbridge==0.6.1` working cleanly on both Windows (offline development) and Ubuntu (control host). Later, WP2 requires LeRobot and PyTorch for datasets and SmolVLA. Seeed's `reBotArm_control_py` requires Python < 3.12 and has no LICENSE file (so it is read only, never installed). PyPI's `pin` package has no Windows wheels, whereas `conda-forge` provides `win-64` and `linux-64` Python 3.13 builds of Pinocchio (3.9.0 and 4.0.0) compiled with `coal`. `motorbridge`, `pupil-apriltags`, and `pyrealsense2` provide cp313 wheels, and LeRobot 0.7.x requires Python ≥ 3.12 and lists 3.13.

## Options considered

- **Python 3.13 + Pinocchio 3.9 from `conda-forge` + separate `hivelab-vla` env for WP2:** Matches our project template (D3), runs on Windows and Ubuntu with `coal`, and isolates heavy ML dependencies.
- **Python 3.12 everywhere:** Rejected — Seeed uses 3.12, but our template chose 3.13 and nothing in M1 requires 3.12.
- **Single environment including PyTorch and LeRobot:** Rejected — heavy environment where PyTorch or LeRobot updates would touch the control path.
- **PyPI `pin` or Pinocchio 4.0:** PyPI `pin` has no Windows wheels; Pinocchio 4.0 waits until tested against Seeed's examples.

## Decision

We use **Python 3.13** in the `hivelab` conda environment (`channels: [conda-forge, nodefaults]`), with **Pinocchio 3.9** from `conda-forge` and `motorbridge==0.6.1` and `meshcat` from pip. Moving from Pinocchio 3.9 to 4.0 is deferred until 4.0 is tested against Seeed's examples. LeRobot and PyTorch live in a separate **`hivelab-vla`** environment for WP2. `reBotArm_control_py` is not installed.

## Consequences

- One pinned `environment.yml` reproduces the control and simulation environment on both Windows and Ubuntu, with `coal` available for WP1d whole-arm collision checking.
- ML dependency updates in WP2 cannot break the real-time control path.
- Trade-off: two conda environments must be maintained once WP2 begins, and Pinocchio 4.0 is deferred until verified.
