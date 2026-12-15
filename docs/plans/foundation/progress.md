# Progress: foundation and first milestone (M1, guarded joint move)

- **Master plan:** `../foundation.md`
- **Last updated:** 2026-12-15
- **Overall progress:** 0 / 14 increments complete (0%); Gate 1 passed 2026-12-15
- **Current focus:** Inc 1 — Environment, smoke test, ADRs (`IN PROGRESS`; built and locally verified in `0dff0d7` on `feat/setup`, awaiting Claude's review of ADR-0005 and ADR-0006)
- **Next human gate:** Gate 2 — Offline sign-off (after Inc 9)
- **Active branch:** `feat/setup` (Inc 1); Inc 2-13 on `sci-guarded-move`
- **HTML dashboard (local):** `.lavish/foundation-roadmap.html`
- **Open before Inc 5:** question 10 (measured-speed threshold); `feedback,jump_max` = 0.025 rad + Gate 1 source/date merged into `main` as `6af45ec`

## Gate Status

| Gate | Name | After | Status |
|---|---|---|---|
| 1 | Plan and architecture sign-off | — | PASSED 2026-12-15 |
| 2 | Offline sign-off (sim, sci-review, pose A) | Inc 9 | UPCOMING |
| 3 | M0 at the arm, torque off | Inc 10 | UPCOMING |
| 4 | Go / no-go before power | Inc 12 | UPCOMING |
| 5 | M1 accepted, merge to `main` | Inc 13 | UPCOMING |

## Step Status Table

| Step | Title | Phase | Owner (build / test) | Status | Sub-Plan | Commit | Verified |
|---|---|---|---|---|---|---|---|
| 1 | Environment, smoke test, ADRs | 1 · offline | Gemini / Claude | IN PROGRESS | [01-environment-adrs.md](./01-environment-adrs.md) | `0dff0d7` | `pinocchio` 3.9.0, `pytest` 4 passed, `ruff` + pre-commit clean; awaiting Claude ADR-0005/0006 review |
| 2 | Robot model | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 3 | Backend contract | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 4 | Limits loader | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 5 | Safety gate | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 6 | Trajectory | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 7 | Simulated arm and fault injector | 1 · offline | Gemini / Claude | PENDING | — | — | — |
| 8a | `move_joints` command | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 8b | `ArmController` session | 1 · offline | Claude / Gemini | PENDING | — | — | — |
| 9 | `hivelab mirror` | 1 · offline | Gemini / Claude | PENDING | — | — | — |
| 10 | `MotorBridgeArm`, read-only | 2 · Ubuntu, torque off | Claude / Gemini | PENDING | — | — | — |
| 11 | `MotorBridgeArm`, commands | 3 · Ubuntu, powered | Claude / Gemini | PENDING | — | — | — |
| 12 | `hivelab move-joints` | 3 · Ubuntu, powered | Gemini / Claude | PENDING | — | — | — |
| 13 | M1 bring-up at the bench | 3 · Ubuntu, powered | You + Claude | PENDING | — | — | — |

## Step Log (What Has Been Done & Where We Are)

### Gate 1 — Plan and architecture sign-off (`PASSED` · 2026-12-15)
- **What was done:** Gemini reviewed `foundation.md`; you decided H1-H4, the roadmap and M4. Claude applied them to `foundation.md` and fixed references in `AGENTS.md`, `robot-setup.md` and `robot-limits-explained.md`.
- **Commit / Branch:** `090ae4a` on `feat/foundation-gate1`, merged into `main` as `d4b7e25`.
- **Deviations / Notes for later steps:** sub-plans are written one increment ahead (plan-roadmap rule), so only Inc 1 has one.

### Inc 1 — Environment, smoke test, ADRs (`IN PROGRESS` · 2026-12-15)
- **Sub-plan:** [01-environment-adrs.md](./01-environment-adrs.md)
- **Approved:** 2026-12-15 (rewritten the same day to the new sub-plan template, with a Handoff block; scope unchanged)
- **What was done:** Added `pinocchio=3.9` (conda-forge) and `meshcat` (pip) to `environment.yml` and updated `D:\Conda\envs\hivelab` (`--prune`); added `test_kinematics_imports` and `test_viewer_imports` to `tests/test_smoke.py`; wrote `docs/adr/0001-architecture.md` through `docs/adr/0006-low-level-control-and-stop-behaviour.md` from `foundation.md` sections 3-6 and added the index table in `docs/adr/README.md`.
- **Commit / Branch:** `0dff0d7` on `feat/setup`
- **Verification:** `python -c "import pinocchio, meshcat, motorbridge; print(pinocchio.__version__)"` printed `3.9.0`; `pytest -q -m "not slow and not hardware"` passed (`4 passed, 2 warnings in 2.97s`); `ruff check .` (`All checks passed!`) and `ruff format --check .` (`31 files already formatted`); pre-commit hooks on staged files all passed.
- **Remaining in this step:** Claude reviews ADR-0005 and ADR-0006 on `feat/setup` against `foundation.md` section 6 (fixes go in a follow-up commit; mark `DONE` once review passes).
- **Deviations / Notes for later steps:** None. Third-party deprecation warnings observed on import (`hppfcl` → `coal` inside Pinocchio 3.9; `zmq.eventloop.ioloop` inside `meshcat` 0.3.2); `numpy` resolved to 2.5.5 and `motorbridge==0.6.1` imports cleanly after `--prune`.
- **Blockers / Decisions needed:** none.
