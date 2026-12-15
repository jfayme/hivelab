# Step 01: Environment, smoke test, ADRs

- **Master plan:** `../foundation.md` (Inc 1)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 30-45 min

## 0. Handoff
- **Build:** `Gemini` (Orchestrator: Neon planner at Extra, Hydrogen executor at High) · **Tests:** none beyond the smoke tests; Claude reviews ADR-0005 and ADR-0006.
- **Branch:** `feat/setup` from `main`, after `feat/foundation-gate1` is merged (the ADRs are written from that version of `foundation.md`).
- **Read first:** this file, `./progress.md`, `../foundation.md` sections 3-6, `AGENTS.md`, `environment.yml`, `tests/test_smoke.py`, `docs/adr/README.md`.
- **After the commit:** Claude reviews ADR-0005 and ADR-0006 on the committed branch against `../foundation.md` section 6; fixes go in a follow-up commit.
- **To start, send:** `Build docs/plans/foundation/01-environment-adrs.md following plan-roadmap Mode 4.`

## 1. Goal
Make Pinocchio and MeshCat importable in the `hivelab` environment on Windows and Ubuntu, and record the six foundation decisions as ADRs, so Inc 2 (robot model) can load the URDF.

## 2. Known Answers Needed
- None: this step computes no quantity.
- Builds on: `environment.yml` with Python 3.13, numpy, pandas, pytest, hypothesis, ruff, pre-commit and `motorbridge==0.6.1` (commit `e50a7bd`); `tests/test_smoke.py`, which imports `hivelab` and `motorbridge`; `docs/adr/README.md`, which has no records yet.

## 3. Design Decisions and Scope
- `environment.yml`: add `pinocchio=3.9` under the conda-forge dependencies, and `meshcat` under `pip:`. Keep `channels: [conda-forge, nodefaults]`.
  - Pinocchio from conda-forge, not PyPI: the PyPI `pin` package has no Windows wheels, and conda-forge's build includes coal, which the later whole-arm collision check needs (`foundation.md` section 3, ADR-0003).
  - Pinned to 3.9, not 4.0: 4.0 waits until it is tested against Seeed's examples (ADR-0003).
- `tests/test_smoke.py`: add `test_kinematics_imports` (`import pinocchio`) and `test_viewer_imports` (`import meshcat`), in the existing style.
- `docs/adr/0001-architecture.md` … `docs/adr/0006-low-level-control-and-stop-behaviour.md`, one per row of `foundation.md` section 5. Each has: Status (Accepted, date), Context, Options considered, Decision, Consequences. The content comes from `foundation.md` sections 3-6 only; add nothing new.
  - 0002: Ubuntu 24.04 for everything that talks to the arm; Windows for offline work only.
  - 0005: states the remaining risk: if the process dies, `canTimeout` = 0 leaves the motors holding.
  - 0006: velocity feed-forward; gravity feed-forward at the commanded q; feedback from status frames (active report with torque off); the two-layer fault response; PP/CSP as the fallback.
- `docs/adr/README.md`: add an index table (number, title, status, date).
- Nothing else changes. About 150 lines, mostly ADR prose.

## 4. Steps (10-25 min Each)
1. **Environment:** edit `environment.yml`; run `conda env update -n hivelab -f environment.yml --prune` on Windows (the env lives in `D:\Conda\envs\hivelab`). Deliverable: both imports work and `motorbridge` still imports.
2. **Smoke tests:** add the two tests. Deliverable: 4 smoke tests pass.
3. **ADRs 0001-0004:** from `foundation.md` sections 3-5. Deliverable: four files plus the index.
4. **ADRs 0005-0006:** from `foundation.md` section 6. Deliverable: two files.

**How we prove it works:**
- `conda activate hivelab; python -c "import pinocchio, meshcat; print(pinocchio.__version__)"` prints 3.9.x.
- `pytest -q -m "not slow and not hardware"`: all pass, including the 4 smoke tests.
- `ruff check .` and `ruff format --check .`: clean.
- After the commit, Claude's review: ADR-0005 and ADR-0006 add, drop or change no decision in `foundation.md` section 6.

## 5. Science-Critical
No. It adds dependencies and records decisions already made; it sets no limit, so it goes on a `feat/` branch.

## 6. Risks
- conda-forge may resolve `pinocchio=3.9` together with a different numpy; check that `motorbridge` still imports after `--prune`.
- If `meshcat` from pip conflicts with conda packages, stop and report rather than switching channels.
- An ADR that re-opens or rewords a decision would silently change the design: anything that looks undecided or wrong goes under section 7, and the step stops there.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
