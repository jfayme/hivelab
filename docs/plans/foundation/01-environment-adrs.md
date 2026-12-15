# Step 01: Environment, smoke test, ADRs

- **Master plan:** `../foundation.md` (Inc 1)
- **Progress log:** `./progress.md`
- **Estimated session:** 30-45 min
- **Build / Test split:** Build: `Gemini` · Review: `Claude` (ADR-0005 and ADR-0006). The smoke test is the test; it needs no second author.
- **Science-critical (`sci-` branch)?** No. It adds dependencies and records decisions already made; it sets no limit. Branch `feat/setup` from `main`, after `feat/foundation-gate1` is merged (the ADRs are written from that version of `foundation.md`).
- **Status:** `PLANNED`, approved by you on 2026-12-15

## 1. Goal & Big-Picture Connection
Make Pinocchio and MeshCat importable in the `hivelab` environment on Windows and Ubuntu, and record the six foundation decisions as ADRs, so Inc 2 (robot model) can load the URDF.

## 2. Starting Point & Pre-Requisites
- `environment.yml` already has Python 3.13, numpy, pandas, pytest, hypothesis, ruff, pre-commit and `motorbridge==0.6.1` (commit `e50a7bd`).
- `tests/test_smoke.py` imports `hivelab` and `motorbridge`.
- `docs/adr/README.md` exists with no records.
- No known answers are needed.

## 3. Design & Scope (about 150 lines, mostly ADR prose)
- `environment.yml`: add `pinocchio=3.9` under conda-forge dependencies (it has win-64 and linux-64 py313 builds and is built with coal); add `meshcat` under `pip:`. Keep `channels: [conda-forge, nodefaults]`.
- `tests/test_smoke.py`: add `test_kinematics_imports` (`import pinocchio`) and `test_viewer_imports` (`import meshcat`), in the existing style.
- `docs/adr/0001-architecture.md` … `0006-low-level-control-and-stop-behaviour.md`, one per row of `foundation.md` section 5. Each has: Status (Accepted, date), Context, Options considered, Decision, Consequences. Take the content from `foundation.md` sections 3-6 only; add nothing new.
  - 0002 states Ubuntu 24.04 for everything that talks to the arm and Windows for offline work only.
  - 0005 states the remaining risk: if the process dies, `canTimeout` = 0 leaves the motors holding.
  - 0006 states velocity feed-forward, gravity feed-forward at the commanded q, feedback from status frames (active report with torque off), the two-layer fault response, and PP/CSP as the fallback.
- `docs/adr/README.md`: add an index table (number, title, status, date).

## 4. Mini-Steps (10-25 min Each)
1. **Environment:** edit `environment.yml`; run `conda env update -n hivelab -f environment.yml --prune` on Windows (the env lives in `D:\Conda\envs\hivelab`). Deliverable: both imports work.
2. **Smoke test:** add the two tests. Deliverable: 4 smoke tests pass.
3. **ADRs 0001-0004:** short records from sections 4-5. Deliverable: four files plus the index.
4. **ADRs 0005-0006:** from section 6. Deliverable: two files.
5. **Commit and record:** one commit on `feat/setup` (no co-author line); update `./progress.md` (Inc 1 → `DONE` only if every check in section 5 passed, with the commit SHA and the test output). Do not push or merge. Claude then reviews ADR-0005 and ADR-0006 on the committed branch (one writer per branch at a time).

## 5. How We Prove It Works
- `conda activate hivelab; python -c "import pinocchio, meshcat; print(pinocchio.__version__)"` prints 3.9.x.
- `pytest -q -m "not slow and not hardware"`: all pass (4 smoke tests).
- `ruff check .` and `ruff format --check .`: clean.
- Claude's review of ADR-0005 and ADR-0006 against `foundation.md` section 6: no decision added, dropped or changed.

## 6. Risks & Open Questions for Review
- conda-forge may resolve `pinocchio=3.9` to a build that pulls a different numpy; check that `motorbridge` still imports after `--prune`.
- If `meshcat` from pip conflicts with conda packages, stop and report rather than switching channels.
- ADRs must record decisions, not re-open them: anything that looks undecided or wrong goes under "Questions for Claude" below, and the step stops there.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
