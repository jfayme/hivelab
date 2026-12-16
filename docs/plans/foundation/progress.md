# Progress: foundation and first milestone (M1, guarded joint move)

- **Master plan:** `../foundation.md`
- **Last updated:** 2026-12-16
- **Overall progress:** 2 / 14 increments complete (14%); Gate 1 passed 2026-12-15
- **Current focus:** Inc 3 — Backend contract (`PLANNED`; pre-check findings applied, awaiting Gemini's re-check, then your approval of the sub-plan and D4)
- **Next human gate:** Gate 2 — Offline sign-off (after Inc 9)
- **Active branch:** `sci-foundation` for the whole plan (renamed from `feat/setup` on 2026-12-16; one branch per plan, workflow v2)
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
| 1 | Environment, smoke test, ADRs | 1 · offline | Gemini / Claude | DONE | [01-environment-adrs.md](./01-environment-adrs.md) | `0dff0d7`, `5e71e69` | 2026-12-16 with Smart App Control off: `pinocchio` 3.9.0, `pytest` 4 passed, `ruff` clean |
| 2 | Robot model | 1 · offline | Claude / Gemini | DONE | [02-robot-model.md](./02-robot-model.md) | `2a57317`, `00f5975` | `pytest tests/test_robot_model.py`: 26 passed, 1 skipped (FK TCP Gate 3); fast suite: 30 passed, 1 skipped; `ruff` + pre-commit clean |
| 3 | Backend contract | 1 · offline | Claude / Gemini | PLANNED | [03-backend-contract.md](./03-backend-contract.md) | — | — |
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

### Inc 1 — Environment, smoke test, ADRs (`DONE` · 2026-12-16)
- **Sub-plan:** [01-environment-adrs.md](./01-environment-adrs.md)
- **Approved:** 2026-12-15 (rewritten the same day to the new sub-plan template, with a Handoff block; scope unchanged)
- **What was done:** Added `pinocchio=3.9` (conda-forge) and `meshcat` (pip) to `environment.yml` and updated `D:\Conda\envs\hivelab` (`--prune`); added `test_kinematics_imports` and `test_viewer_imports` to `tests/test_smoke.py`; wrote `docs/adr/0001-architecture.md` through `docs/adr/0006-low-level-control-and-stop-behaviour.md` from `foundation.md` sections 3-6 and added the index table in `docs/adr/README.md`.
- **Commit / Branch:** `0dff0d7` on `feat/setup` (now `sci-foundation`)
- **Verification:** `python -c "import pinocchio, meshcat, motorbridge; print(pinocchio.__version__)"` printed `3.9.0`; `pytest -q -m "not slow and not hardware"` passed (`4 passed, 2 warnings in 2.97s`); `ruff check .` (`All checks passed!`) and `ruff format --check .` (`31 files already formatted`); pre-commit hooks on staged files all passed.
- **Review (Claude, 2026-12-16):** ADR-0005 and ADR-0006 checked against `foundation.md` sections 3-6 and `robot_limits.csv` (69 rows): every limit, gain, temperature and threshold matches. No blocker or major issue. Two wording fixes in the review commit: ADR-0006 now states the 2026-12-11 bad reading as "J5 read 1.7e-18 rad while sitting at 0.0425 rad"; ADR-0005 says the only *automatic* park is the Class A event (the human may still choose park at session close).
- **Re-run (Claude, 2026-12-16):** `import pinocchio` fails: `DLL load failed ... An Application Control policy has blocked this file`. The Code Integrity log shows Smart App Control (state On) blocking `Library\bin\sdformat14.dll` and `octomap.dll` (and once `DLLs\pyexpat.pyd`) since 12:28 today; no blocks on 2026-12-15. `pytest -q -m "not slow and not hardware"`: 1 failed (`test_kinematics_imports`), 3 passed. `ruff check .` and `ruff format --check .` clean; `meshcat` and `motorbridge` import.
- **Resolution (2026-12-16):** you turned Smart App Control off (state now `Off`). Re-run by Claude: `import pinocchio` prints `3.9.0`; `pytest -q -m "not slow and not hardware"`: 4 passed, 2 warnings; `ruff check .`: all checks passed; `ruff format --check .`: 31 files already formatted; `pre-commit run --all-files`: every hook passes except `protect-known-answers`, which by design fails whenever `tests/known_answers/` is in the file set (`--all-files` always includes it; on staged files it passes, as Inc 1 touches nothing there).
- **Deviations / Notes for later steps:** None. Third-party deprecation warnings observed on import (`hppfcl` → `coal` inside Pinocchio 3.9; `zmq.eventloop.ioloop` inside `meshcat` 0.3.2); `numpy` resolved to 2.5.5 and `motorbridge==0.6.1` imports cleanly after `--prune`.
- **Blockers / Decisions needed:** none. Note for later steps: with Smart App Control on, Windows blocked unsigned conda DLLs by reputation (passed 2026-12-15, failed 2026-12-16); keep it off on this laptop, or expect the same failure after a reinstall.

### Inc 2 — Robot model (`DONE` · 2026-12-16)
- **Sub-plan:** [02-robot-model.md](./02-robot-model.md)
- **Pre-check (sci-):** FIX FIRST (Gemini, `5f2b935`); findings applied by Claude (`198c258`); re-check PASS (Gemini, `18d5f31`)
- **Approved:** 2026-12-16
- **TCP rows:** deferred by you on 2026-12-16 to when the arm is in use: measured at Gate 3, the first session at the arm (torque off), as `foundation.md` plans. Until then the FK known-answer test is skipped, with its reason shown.
- **What was done (build, Claude):** copied `ReBot_Arm_RS.urdf` and its CERN-OHL-W-2.0 `LICENSE` byte-identical into `src/hivelab/assets/rebot_b601_rs/` with `SOURCE.md`; added `[tool.setuptools.package-data]`; wrote `src/hivelab/robot/model.py` (`JOINT_NAMES`, `TCP_FRAME`, `GRAVITY_M_S2 = 9.81`, `URDF_PATH`, `fk_tcp`, `joint_origins_m`, `gravity_torque_nm`; fingers locked with `buildReducedModel`; the loader raises on a missing joint or frame name).
- **What was done (tests, Gemini):** wrote `tests/test_robot_model.py` covering `robot_gravity.csv` known-answer torques (`GRAVITY_M_S2 = 9.81` cited), J1 vertical-axis zero torque (Hypothesis) and J5 zero-pose bound (`<= 1e-4 N·m`), `q1` gravity independence, FK `SO(3)` / homogeneous row `[0, 0, 0, 1]`, `q1` tool-height and radial-distance invariance about joint 1's axis, rigid tool offset from joint 6, 0-indexed `joint_origins_m` order/chain-invariance and rigid link lengths across all 6 joints, binary URDF SHA-256 vs `SOURCE.md`, invalid shape/non-finite `ValueError` checks, fresh-copy isolation, and `robot_geometry.csv` FK known answers (skipped until TCP rows exist).
- **Commit / Branch:** `2a57317` (build), `00f5975` (tests) on `sci-foundation`
- **Verification (build):** `pytest -q -m "not slow and not hardware"`: 4 passed (the step's own tests are Gemini's, still to write); `ruff check .`: all checks passed; `ruff format --check .`: 35 files already formatted; pre-commit on the staged files: all passed. Builder sanity run (not a test): `gravity_torque_nm(zeros(6))` = [0, 1.0229, 6.9806, 1.8773, 0, -0.0252] N·m, inside the `robot_gravity.csv` tolerance; bad shapes, NaN and inf raise `ValueError` in all three functions; a misspelt frame or joint name raises at load; the committed URDF blob's sha256 is `537a2f5a…`, equal to upstream.
- **Verification (tests):** `pytest tests/test_robot_model.py -q -rs`: `26 passed, 1 skipped, 1 warning in 2.27s` (`SKIPPED: robot_geometry.csv has no TCP rows yet (added at Gate 3)`); `pytest -q -m "not slow and not hardware"`: `30 passed, 1 skipped, 2 warnings in 2.64s`; `ruff check .`: `All checks passed!`; `ruff format --check .`: `36 files already formatted`; `pre-commit run` on staged `tests/test_robot_model.py`: `ruff`, `ruff-format`, `check-added-large-files`, `detect-private-key` all passed.
- **Deviations / Notes for later steps:**
  - `.gitattributes` gained two `-text` lines for the copied URDF and `LICENSE` (noted by builder); tests hash `URDF_PATH.read_bytes()`.
  - `joint1` is offset from `base_link` origin by `(-0.00034283, -0.00098683, 0.075) m` in `ReBot_Arm_RS.urdf`, so rotating `q1` preserves horizontal distance from `joint1`'s vertical axis (`origins[0, :2]`) to `1e-12 m` (distance from `(0, 0)` varies by ~1–2 mm).
- **Step sci-review (Gemini, diff mode, 2026-12-16):** SAFE TO MERGE (0 BLOCKER, 0 MAJOR, 3 MINOR) on `2a57317` and `00f5975`. MINOR: (1) `model.py` re-checks neither `existFrame(TCP_FRAME)` nor `nq == nv == 6` on the reduced model; (2) `_checked_q` coerces bool and numeric-string input to floats; (3) a rare flake risk in `test_joint_origins_order_and_chain_invariance`: joint 6's origin can pass within about 1e-6 m of joint 1's axis, so its displacement for a 0.2 rad step can fall below the 1e-6 m threshold. Proposed as a follow-up (Claude: 1-2; Gemini: 3 and a test for 2), awaiting your go-ahead.
- **Remaining in this step:** your review of the diff (phase 8).

### Inc 3 — Backend contract (`PLANNED` · 2026-12-16)
- **Sub-plan:** [03-backend-contract.md](./03-backend-contract.md)
- **Pre-check (sci-):** FIX FIRST (Gemini, `97711d9`: 1 MAJOR, 3 MINOR); findings applied by Claude, with new decision D4 (`enable(tau_ff_nm)`); re-check by Gemini pending
- **Approved:** awaiting approval
- **Decisions:** D1-D3 approved by you on 2026-12-16 (as recommended). D4 (`enable()` takes the gravity feed-forward) awaits your approval with the sub-plan.
