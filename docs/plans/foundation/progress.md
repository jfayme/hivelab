# Progress: foundation and first milestone (M1, guarded joint move)

- **Master plan:** `../foundation.md`
- **Last updated:** 2026-12-16
- **Overall progress:** 3 / 14 increments complete (21%); Gate 1 passed 2026-12-15
- **Current focus:** Inc 4 — Limits loader (`PLANNED`; D1-D4 accepted, pre-check `PASS` in `f0cef32`, awaiting your approval). Step 02 & 03 minor-findings follow-up `DONE` (`bae2e95`, `eddbebc`)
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
| 3 | Backend contract | 1 · offline | Claude / Gemini | DONE | [03-backend-contract.md](./03-backend-contract.md) | `46295d0`, `38280a0`, `c7a6431` | `pytest tests/test_backend_contract.py`: 87 passed; fast suite: 117 passed, 1 skipped (FK TCP Gate 3); `ruff` + pre-commit clean |
| 4 | Limits loader | 1 · offline | Claude / Gemini | PLANNED | [04-limits-loader.md](./04-limits-loader.md) | — | — |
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
- **Step sci-review (Gemini, diff mode, 2026-12-16):** SAFE TO MERGE (0 BLOCKER, 0 MAJOR, 3 MINOR) on `2a57317` and `00f5975`. MINOR: (1) `model.py` re-checks neither `existFrame(TCP_FRAME)` nor `nq == nv == 6` on the reduced model; (2) `_checked_q` coerces bool and numeric-string input to floats; (3) a rare flake risk in `test_joint_origins_order_and_chain_invariance`: joint 6's origin can pass within about 1e-6 m of joint 1's axis, so its displacement for a 0.2 rad step can fall below the 1e-6 m threshold. Follow-up approved by you on 2026-12-16: see "Follow-up — sci-review minor findings, steps 02 and 03" below.
- **Remaining in this step:** your review of the diff (phase 8).

### Inc 3 — Backend contract (`DONE` · 2026-12-16)
- **Sub-plan:** [03-backend-contract.md](./03-backend-contract.md)
- **Pre-check (sci-):** FIX FIRST (Gemini, `97711d9`: 1 MAJOR, 3 MINOR); findings applied by Claude (`86b78ee`), with new decision D4 (`enable(tau_ff_nm)`); re-check PASS (Gemini, `348adce`)
- **Approved:** 2026-12-16, with D4
- **Decisions:** D1-D3 approved by you on 2026-12-16 (as recommended); D4 approved with the sub-plan. Your correction to D4's rationale: at the folded park pose the arm stacks mechanically and cannot sag, so D4 is needed for enabling away from the stacked rest pose, for holding before the first command, and so bring-up can pass 0/50/100% feed-forward. Applied in the sub-plan: the earlier claim of a 0.07 rad sag on J3 at park is withdrawn; away from rest J2 can need 14.2 N·m inside the workspace, a 0.14 rad sag at kp = 100 N·m/rad without D4.
- **What was done (build, Claude):** `src/hivelab/arm/__init__.py` (empty) and `src/hivelab/arm/backend.py`: `N_JOINTS`; the frozen `JointState` (each array checked for shape and type, copied in and stored read-only; `read_time_s` must be a finite real number, stored as `float`); `StopBehaviour`; `FaultClass` (A, B, BACKSTOP); the `runtime_checkable` `ArmBackend` Protocol with the section 3 contract in its docstrings, including the re-check's build note (`enable` states the same `ValueError` check as `command_position`). `foundation.md` Inc 3, 5, 10 and 11 aligned with D1-D4; in Inc 11 the bring-up feed-forward scale now also covers the `enable()` feed-forward, so a flipped sign cannot double gravity at switch-on.
- **What was done (tests, Gemini):** wrote `tests/test_backend_contract.py` verifying `N_JOINTS == 6`, valid `JointState` construction from lists and arrays (`float64` / integer `(6,)` arrays, `float` `read_time_s`), `ValueError` on shapes `(5,)`, `(7,)` and `(6, 1)` across all 6 array fields, `TypeError` on float or overflowing `uint64` values in `seq`/`fault_flags`, acceptance of `NaN`/`inf`/`±1e300` in float array fields, `TypeError` for bool and string arrays across all array fields, `read_time_s` validation (`NaN`/`inf` -> `ValueError`, `bool`/string/`None`/list -> `TypeError`, `int` stored as `float`), `FrozenInstanceError` on field reassignment and read-only array immutability (`writeable is False`, element assignment raises `ValueError`), defensive array copying (caller array remains writable and mutating it leaves `JointState` unchanged), identity-based `eq=False` comparison, `StopBehaviour` values vs `tests/known_answers/robot_limits.csv` (`fault,stop_behaviour`), `FaultClass` members `{A, B, BACKSTOP}`, and `ArmBackend` runtime protocol checks (`isinstance` passes with all four methods, fails when `stop` is missing).
- **Commit / Branch:** `46295d0` (build), `38280a0` (tests), `c7a6431` (fault-class rename) on `sci-foundation`
- **Rename (Claude, 2026-12-16, at your request):** `FaultClass.A` and `FaultClass.B` became `SAFE_PARK` and `STOP_AND_ALERT` (values `safe_park`, `stop_and_alert`; `BACKSTOP` unchanged), so each class names what the session does after the fault. The letters carried no meaning where they are used and suggested a ranking that does not exist. Labels only, no change in behaviour. Applied in `backend.py`, Gemini's `test_fault_class_has_exactly_the_three_responses` (edited by Claude with your OK, so code and test change in one commit), `foundation.md` (H1, section 6, Inc 3, 8b, Gate 2 drills), ADR-0005, ADR-0006 and the sub-plan (D2 records the rename). Section 6 and ADR-0006 note the old names once. Your source note in `robot_limits.csv` ("Class A thermal …") stays as a dated record. Verification: `pytest -q -m "not slow and not hardware"`: `117 passed, 1 skipped, 2 warnings`; `ruff check .`: `All checks passed!`; `ruff format --check .`: `40 files already formatted`; pre-commit on the staged files: all passed.
- **Verification (build):** `pytest -q -m "not slow and not hardware"`: `30 passed, 1 skipped, 2 warnings` (the step's own tests are Gemini's, still to write); `ruff check .`: `All checks passed!`; `ruff format --check .`: `39 files already formatted`; pre-commit on the staged files: all passed. Builder sanity run (not a test): every section 3 rule behaved as written. Shapes (5,) and (6, 1) raise `ValueError`. A float `seq`, a bool array, a string array and a uint64 value above the int64 range raise `TypeError`. `read_time_s` NaN raises `ValueError`, `True` or a string raises `TypeError`, and an int is stored as `float`. NaN, inf and 1e300 are accepted. Arrays are copied in and read-only, fields cannot be reassigned, the `StopBehaviour` values equal the CSV row's allowed set, and the Protocol check gives True for all four methods and False without `stop`.
- **Verification (tests):** `pytest tests/test_backend_contract.py -q`: `87 passed in 0.96s`; `pytest -q -m "not slow and not hardware"`: `117 passed, 1 skipped, 2 warnings in 2.79s` (skipped test is Inc 2 `test_fk_tcp_known_answers` pending Gate 3 TCP rows); `ruff check .`: `All checks passed!`; `ruff format --check .`: `40 files already formatted`; `pre-commit run --files tests/test_backend_contract.py`: all hooks passed (`ruff`, `ruff-format`, `check-added-large-files`, `detect-private-key`).
- **Deviations / Notes for later steps:**
  - `backend.py` is about 210 lines, not the planned 120; the difference is the contract text in the docstrings.
  - `ruff format --check .` had failed since `22712a3` on the Python block inside this sub-plan: ruff 0.17.7 (the environment's) formats code blocks in Markdown, while the pre-commit `ruff-format` hook (pinned to ruff v0.8.0) skips `.md` files, so only the full check catches it. Fixed in `46295d0` by running `ruff format` on the file (comment alignment only). Later sub-plans with Python blocks: run `ruff format` on them before committing.
  - The contract leaves three exception types to the backends, as the sub-plan says ("the refusal paths with the backends"): `read_state` when it cannot read, an `enable` refusal, and `TORQUE_OFF` when it cannot be sent. Inc 7 and Inc 10-11 name them and test every docstring rule.
  - Inc 13: your statement that the folded arm is stacked at park confirms what Inc 13 stage 2 states as "may be sitting on its stops"; that wording is updated when Inc 13's sub-plan is written.
- **Step sci-review (Gemini, diff mode, 2026-12-16):** SAFE TO MERGE (0 BLOCKER, 0 MAJOR, 2 MINOR) on `46295d0` and `38280a0`. MINOR: (1) the comment in `backend.py` lines 42-44 says "safe" casting rejects a uint64 value above the int64 range, but it rejects every uint64 array, whatever its values (fail-closed either way); (2) `test_backend_contract.py` lines 208-209 assert `StopBehaviour.HOLD` instead of the row's `expected` value, so a deliberate change of `fault,stop_behaviour` would fail the test. Scope: the review did not cover the rename `c7a6431` (its checklist names `FaultClass (A, B, BACKSTOP)`); the rename changes labels only and is left to your diff review. Follow-up approved by you on 2026-12-16: see the next section.
- **Remaining in this step:** your diff review (phase 8), including `c7a6431`.

### Follow-up — sci-review minor findings, steps 02 and 03 (`DONE` · 2026-12-16)
- **Approved:** by you on 2026-12-16 (all five MINOR findings; Claude fixes the code, Gemini the tests, so tests of Claude's code stay with the other model).
- **Done (Claude), `bae2e95`:** step 02 finding 1: `_load_model` now checks `nq == nv == 6` and `existFrame(TCP_FRAME)` on the reduced model it returns (the names alone do not fix the size: Pinocchio gives a URDF "continuous" joint nq = 2, nv = 1, checked). Step 02 finding 2: `_checked_q` raises `TypeError` for bool, string or object input and still accepts integer and float input; the module docstring says so. Step 03 finding 1: the `backend.py` comment now says "safe" casting refuses every uint64 array, whatever its values. Verification: `pytest -q -m "not slow and not hardware"`: `117 passed, 1 skipped, 2 warnings`; `ruff check .`: `All checks passed!`; `ruff format --check .`: `41 files already formatted`; pre-commit on the staged files: all passed. Sanity run (not a test): reduced model nq = nv = 6 with the tool frame present; `gravity_torque_nm([0]*6)` = [0, 1.0229, 6.9806, 1.8773, 0, -0.0252] N·m, unchanged; `[True]*6`, `["0.5"]*6` and an object array raise `TypeError`.
- **Done (Gemini), `eddbebc`:**
  1. Confirmed `bae2e95` resolves step 02 findings 1–2 (`_load_model` checks `nq == nv == 6` and `existFrame(TCP_FRAME)` on the reduced model; `_checked_q` rejects bool, string and object inputs with `TypeError` while keeping int/float support) and step 03 finding 1 (`backend.py` comment accurately describes dtype-level `"safe"` rejection of `uint64`).
  2. Step 02 finding 3 (`tests/test_robot_model.py`): kept upstream-invariance (`<= 1e-12`) across random Hypothesis poses in `test_joint_origins_order_and_chain_invariance`, and moved the `> 1e-6 m` downstream-motion check into `test_joint_origins_downstream_move_at_fixed_poses` at 3 fixed non-singular poses (no thresholds loosened).
  3. Step 02 finding 2 (`tests/test_robot_model.py`): added `test_non_numeric_and_bool_q_raises_type_error` (bool list, bool ndarray, string list, object ndarray across `fk_tcp`, `joint_origins_m`, `gravity_torque_nm`) and `test_integer_list_q_matches_float_zeros` (`[0] * 6` matches `np.zeros(6)`).
  4. Step 03 finding 2 (`tests/test_backend_contract.py`): updated `test_stop_behaviour_matches_known_answers_csv` to assert `isinstance(parsed, StopBehaviour)` and `parsed.value == row["expected"]` (instead of hardcoding `StopBehaviour.HOLD`), and added `np.arange(N_JOINTS, dtype=np.uint64)` to `test_joint_state_rejects_float_and_overflowing_int_fields`.
- **Verification (tests):** `pytest -q -m "not slow and not hardware"`: `137 passed, 1 skipped, 2 warnings in 3.11s` (skipped test is Inc 2 `test_fk_tcp_known_answers`, pending Gate 3 TCP rows); `ruff check .`: `All checks passed!`; `ruff format --check .`: `41 files already formatted`; `pre-commit run --files tests/test_robot_model.py tests/test_backend_contract.py`: all hooks passed. Not pushed (awaiting human decision on first push of `sci-foundation`).

### Inc 4 — Limits loader (`PLANNED` · 2026-12-16)
- **Sub-plan:** [04-limits-loader.md](./04-limits-loader.md)
- **Pre-check (sci-):** PASS (Gemini, `f0cef32`: 0 BLOCKER, 0 MAJOR, 3 MINOR)
- **Approved:** 2026-12-16 (D1-D4 unchanged by the pre-check)
- **Decisions:** D1 named fields; D2 unit column checked; D3 tolerance 0 and provenance filled; D4 contradictory values refused at load: accepted by you on 2026-12-16, before the pre-check. If the pre-check changes any of them, they come back to you. Question 10's row, if any, arrives with Inc 5.
