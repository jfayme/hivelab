# Step 7′: Name the limits by the space they act in

- **Master plan:** `../foundation.md` (Inc 7′, added 2026-12-17; built after Inc 7, before Inc 8a)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 75–90 min (build about 45 min, your CSV edit about 10 min, tests about 25 min)

## 0. Handoff
- **Build:** `Gemini` (Orchestrator: Carbon planner, Hydrogen executor at High; a sci- step) · **CSV edit and commit:** you · **Tests:** `Claude` (Opus, xhigh)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file; `src/hivelab/safety/limits.py` (`_PER_JOINT_ROWS`, `_SCALAR_ROWS`, `RobotLimits`); `tests/known_answers/robot_limits.csv`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/07p-limit-space-names.md with sci-review (sub-plan mode).`
  2. After Inc 7 is `DONE` and you approve this plan, to Gemini (Orchestrator, Carbon planner): `Build docs/plans/foundation/07p-limit-space-names.md following plan-roadmap Mode 4. Stop before committing (step 4).`
  3. You: the CSV edit and the commit of step 4.
  4. To Claude: `Test docs/plans/foundation/07p-limit-space-names.md following plan-roadmap Mode 4 (tests).`
  5. To Claude: `Run sci-review on step 7′ of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
1. Name every limit by the space it constrains, in the standard terms of Lynch and Park, so a reader of the gate, its refusal messages and the CSV sees at once whether a check acts on the joint angles directly or on the tool through forward kinematics (and so depends on the URDF model, verified only at Gate 3).
2. Regroup all fixed station, hardware and physical constants currently scattered across modules (`N_JOINTS`, `JOINT_NAMES`, `TCP_FRAME`, `GRAVITY_M_S2`, `CONTROL_PERIOD_S`, `PROTOCOL_*_MAX`, `_FLOOR_FIRST_JOINT`) into one single source of truth.
3. Enforce both conventions project-wide in `AGENTS.md` (which `CLAUDE.md` includes via `@AGENTS.md`) for the remainder of the project: the 3-bucket constants rule and Lynch & Park (*Modern Robotics*) robotics naming.

## 2. Known Answers Needed
- No value changes. Every `expected`, `tolerance`, `unit`, `source`, `verified_by` and `date` cell of `robot_limits.csv` stays as it is; only the `input` and `quantity` cells of the renamed rows change.
- Terms (Lynch and Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press 2017, section 2.5, and chapter 10 for obstacles):
  - **Joint space:** the joint coordinates q₁…q₆; for this open chain of revolute joints, the coordinates of the configuration space.
  - **Task space:** the space in which the task is described, here the tool point (`gripper_end`) position and, later, its orientation.
  - **Workspace:** the set of tool configurations the arm can reach. A property of the robot, not a region we choose; so no limit is called "workspace".

## 3. Design Decisions and Scope

Renamed CSV rows (your edit) and fields (`limits.py`); the field is still `input` and `quantity` joined, with the unit last:

| Old row | New row | New field |
|---|---|---|
| `workspace,x_min` … `workspace,z_max` (6 rows) | `task_space,x_min` … `task_space,z_max` | `task_space_x_min_m` … `task_space_z_max_m` |
| `workspace,reach_max` | `task_space,reach_max` | `task_space_reach_max_m` |
| `workspace,base_keepout_radius` | `task_space,base_keepout_radius` | `task_space_base_keepout_radius_m` |
| `tcp,speed_max` | `task_space,tcp_speed_max` | `task_space_tcp_speed_max_m_s` |
| `workspace,joint_z_min` | `arm_clearance,joint_z_min` | `arm_clearance_joint_z_min_m` |

Renamed fields only (the `jointN` rows already say joint space; the CSV does not change): `position_min_rad`, `position_max_rad`, `velocity_max_rad_s`, `acceleration_max_rad_s2` and `gravity_ff_max_nm` gain the prefix `joint_` (for example `joint_velocity_max_rad_s`).

Unchanged: `park_pose,jointN` and `park,z_clear` (park route settings whose names already say what they are), the MIT gains, `settle,joint_error_max`, `tracking,*`, `feedback,*`, `motor,*`, `fault,stop_behaviour`. The coming `feedback,speed_max` row (Inc 5b) is a joint-space limit on measured joint speed; its name stays as you decided.

Decisions (**for your approval**):
- **D1. Lynch and Park's terms; "workspace" is not used for a limit.** Our tool box, reach and keep-out are a region of task space that you chose, not the arm's workspace. Rejected: keeping `workspace`, which a robotics reader takes to mean the reachable set.
- **D2. Three groups, not two.** The floor on the origins of joints 3-6 constrains intermediate arm joints against the bench, not the tool tip, so it is neither a joint-space angle limit nor a task-space tool limit; Lynch and Park (Ch. 10) treat it as an obstacle (the table). **Approved name (2026-12-17):** `arm_clearance,joint_z_min` → `arm_clearance_joint_z_min_m` (clearer to newcomers than bare `links`, and honestly names that joint 3-6 origins are checked rather than full 3D link meshes).
- **D3. Flat names with a prefix.** `limits.task_space_z_min_m`, `limits.joint_velocity_max_rad_s`. Rejected: nested groups (`limits.task_space.z_min_m`), which change the loader's structure and every access for no gain in safety.
- **D4. No translation table; CSV and code change in one commit.** The loader refuses unknown rows, so the renamed CSV and the renamed `limits.py` must land together, and only you may commit the CSV. Rejected: the loader accepting old and new names, which keeps both vocabularies alive.
- **D5. Living documents are updated; dated records are not.** Updated: `foundation.md` (section 6 and the cards from Inc 8a on), ADR-0005 (one sentence with the three terms and their source), `docs/plans/robot-limits-explained.md`, `AGENTS.md` (D7 below), and the docstrings and messages of `limits.py`, `gate.py` and `trajectory.py`. Left as written: sub-plans 04-07, past `progress.md` entries, the notebooks, and the `source` text of the CSV rows (dated records of your decisions).
- **D6. One single source of truth for fixed station, hardware and physical constants** (requested and format chosen by you on 2026-12-17: **`src/hivelab/constants.py`**). Move the fixed station/hardware/physical constants scattered across `backend.py`, `model.py`, `trajectory.py` and `gate.py` — `N_JOINTS`, `JOINT_NAMES`, `TCP_FRAME`, `GRAVITY_M_S2`, `CONTROL_PERIOD_S`, `PROTOCOL_Q_MAX_RAD`, `PROTOCOL_DQ_MAX_RAD_S`, `PROTOCOL_TAU_MAX_NM`, and `FLOOR_FIRST_JOINT` (and later CAN motor IDs, host ID and bitrate in Inc 10) — into `src/hivelab/constants.py`, each with its SI unit in the name, read-only NumPy arrays, exact `4 * math.pi`, zero parser overhead, zero import cycles, and its source cited. Rejected: `station.toml` (adds parser boilerplate for fixed factory/physics facts). Pure mathematical identities (`15/8`, `10/√3`) and algorithm-local guards (`_JOINT_CAP_GUARD = 1e-9`) stay private inside the module that implements their formula. Human safety limits and bench measurements stay strictly in `tests/known_answers/*.csv`.
- **D7. Enforce both project-wide rules in `AGENTS.md`** (requested by you on 2026-12-17; `CLAUDE.md` starts with `@AGENTS.md`, so updating `AGENTS.md` enforces both rules for Claude and Gemini across the rest of the project):
  1. **Three-bucket constants rule:** (a) human-decided safety limits & bench measurements live only in `tests/known_answers/*.csv`; (b) fixed station, hardware and physical constants live only in `src/hivelab/constants.py`, never redefined in feature modules (no re-exports); (c) pure mathematical identities and algorithm-local guards stay private next to their formula.
  2. **Standard robotics naming (Lynch and Park):** use conventional robotics terminology from Lynch and Park, *Modern Robotics: Mechanics, Planning, and Control* (Cambridge University Press, 2017) — e.g., *joint space* ($q_1 \dots q_6$), *task space* (tool-frame pose/velocity), *arm clearance* (intermediate-joint obstacle clearance), and *workspace* strictly for the robot's reachable set, never for a chosen limit region.
- **Out of scope:** a tool-orientation limit (tool tilt for open vials, M2). It is the missing task-space limit; it gets its own row and step when M2 needs it.

## 4. Steps (10-25 min Each)
1. **Centralize station constants** (Gemini, D6 + Pre-check Minors 1–2): create `src/hivelab/constants.py` holding `N_JOINTS`, `JOINT_NAMES`, `TCP_FRAME`, `GRAVITY_M_S2`, `CONTROL_PERIOD_S`, `PROTOCOL_Q_MAX_RAD`, `PROTOCOL_DQ_MAX_RAD_S`, `PROTOCOL_TAU_MAX_NM`, and `FLOOR_FIRST_JOINT = 3` (with an explicit docstring stating 1-based joint numbering `joint3..joint6`) with exact sources and read-only NumPy arrays; import them directly from `hivelab.constants` in `backend.py`, `model.py`, `trajectory.py`, `gate.py`, `limits.py`, `sim.py`, and all 6 test files (`test_backend_contract.py`, `test_robot_model.py`, `test_limits.py`, `test_gate.py`, `test_trajectory.py`, `test_sim_arm.py`) with **no re-exports** in old modules.
2. **Code rename** (Gemini, D1–D4 + Pre-check Minors 1 & 3): update `_PER_JOINT_ROWS`, `_SCALAR_ROWS`, `_POSITIVE_FIELDS`, `_contradictions` and `RobotLimits` in `limits.py`; every use and refusal message in `gate.py`, `trajectory.py`, `sim.py` (if any); and strictly mechanical symbol renames only (no expected values or assertion logic changed) in all 6 existing test files (`test_limits.py`, `test_gate.py`, `test_trajectory.py`, `test_sim_arm.py`, `test_backend_contract.py`, `test_robot_model.py`). A pure rename: no logic, order or value changes.
3. **Documents & project rules** (Gemini, D5, D7): D5's living documents plus `AGENTS.md` (adding the 3-bucket constants rule naming `src/hivelab/constants.py` and the Lynch & Park *Modern Robotics* naming convention; confirm `CLAUDE.md` inherits via `@AGENTS.md`).
4. **CSV and commit** (you): rename the `input` and `quantity` cells of the ten rows in section 3, run `pytest -q -m "not slow and not hardware"`, then commit everything with `ALLOW_KNOWN_ANSWERS=1`.
5. **Tests** (Claude): the loader refuses each old row name; no `RobotLimits` field contains `workspace`; centralized constants are imported from `hivelab.constants` with read-only arrays, exact values, and `JOINT_NAMES[FLOOR_FIRST_JOINT - 1] == "joint3"`; every test still passes with unchanged expected values.

**How we prove it works:** `git diff tests/known_answers/robot_limits.csv` shows only the 10 `input` and `quantity` pairs changed; `pytest -q -m "not slow and not hardware"` passes with the same counts as before the step plus Claude's new tests; searching `src/` and `tests/` (`git grep` / `Select-String`) finds zero `workspace_` names and zero leftover unprefixed `tcp_speed_max_m_s`, `position_min_rad`, `position_max_rad`, `velocity_max_rad_s`, `acceleration_max_rad_s2`, or `gravity_ff_max_nm` references; `ruff check .` and `ruff format --check .` pass.

## 5. Science-Critical
Yes. It touches the limits file and every safety check that reads it. A rename that maps a row to the wrong field (for example `x_min` to `x_max`) would change a limit silently; the unchanged test suite and the field-by-field CSV diff catch that. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-17, `sci-review` sub-plan mode):

Verified all 10 renamed CSV rows against `tests/known_answers/robot_limits.csv` (lines 26–34 and 61) and all 5 renamed per-joint fields against `src/hivelab/safety/limits.py` (`_PER_JOINT_ROWS`, `_SCALAR_ROWS`, `_POSITIVE_FIELDS`, `RobotLimits`, `_contradictions`); confirmed zero numeric values, tolerances, units, or provenance entries change and that the human remains the sole editor/committer of `robot_limits.csv`. Verified Lynch and Park (*Modern Robotics*, 2017, §2.5 & Ch. 10) definitions of *joint space*, *task space*, *workspace*, and link obstacles, verified all 9 fixed constants to centralize in `src/hivelab/constants.py` (`N_JOINTS`, `JOINT_NAMES`, `TCP_FRAME`, `GRAVITY_M_S2 = 9.81`, `CONTROL_PERIOD_S = 0.02`, `PROTOCOL_Q/DQ/TAU_MAX`, `FLOOR_FIRST_JOINT = 3`) carry exact cited sources and SI units with zero import cycles, and confirmed fail-closed behaviour (D4: no dual-name translation table).

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §4 (Steps 1–2, lines 59–60) | Step 4.2 omits `tests/test_backend_contract.py` (whose lines 381–384 read `limits.position_max_rad`, `position_min_rad`, `velocity_max_rad_s`, and `gravity_ff_max_nm`), and Step 4.1 leaves open whether `backend.py`, `model.py`, and `trajectory.py` re-export centralized constants or whether all imports switch directly to `hivelab.constants` (affecting `tests/test_robot_model.py` too). | Omitting `test_backend_contract.py` would fail `pytest` at the human's Step 4.4 commit; leaving the re-export policy open risks builder/tester disagreement and keeps two import paths alive. | Add `tests/test_backend_contract.py` (and `tests/test_robot_model.py`) to Step 4.1–4.2 and pick one import policy before building (recommended: no re-exports — import directly from `hivelab.constants` everywhere in `src/` and `tests/`, matching D4's single-vocabulary rule). |
| MINOR | §3 (D6/D7, lines 52–59) | D7 (line 54) and Step 4.1 (line 59) still carry leftover `"or station.toml"` wording even though D6 is locked to `src/hivelab/constants.py`; and `FLOOR_FIRST_JOINT = 3` moves from private `_FLOOR_FIRST_JOINT` in `gate.py` to public `constants.py` without making its 1-based numbering explicit in its name or invariant check. | Stale `"or station.toml"` wording in `AGENTS.md` could confuse future agents; an unstated 1-based vs 0-based convention on `FLOOR_FIRST_JOINT` risks an off-by-one that would silently skip checking joint 3's height above the table. | Remove `"or station.toml"` from D7 and Step 4.1 (name `src/hivelab/constants.py` only), and either name the constant `FLOOR_FIRST_JOINT_NUMBER = 3` (or `FLOOR_FIRST_JOINT_INDEX = 2`) or keep `FLOOR_FIRST_JOINT = 3` with an explicit 1-based docstring + test check (`JOINT_NAMES[FLOOR_FIRST_JOINT - 1] == "joint3"`). |
| MINOR | §0 & §4 (lines 13–15, 59–63) | Step 4.2 asks the builder (Gemini) to rename field/import references inside existing `tests/*.py` files so the human's atomic Step 4.4 commit (D4) passes `pytest`, whereas standard Mode 4 keeps builders out of `tests/`. | Clarifying the one-time boundary avoids a Mode 4 conflict while preserving independent verification: Gemini touches existing tests strictly for mechanical symbol renames (zero value or assertion-logic changes), and Claude adds all new Step 7′ tests in Step 4.5 and independently `sci-review`s the full diff. | Confirm in the approval record that Gemini applies mechanical renames only to the 6 existing test files before the human's Step 4.4 commit, and Claude writes the new Step 7′ verification tests in Step 4.5. |
| MINOR | §4 (line 65) | The proof-of-work grep checks only `"workspace_"` (and uses POSIX `grep`), which would miss any leftover unprefixed `tcp_speed_max_m_s`, `position_min_rad`, `position_max_rad`, `velocity_max_rad_s`, `acceleration_max_rad_s2`, or `gravity_ff_max_nm` in `src/` (including `gate.py` refusal strings) or `tests/`. | A missed refusal-message string in `gate.py` would silently keep old limit names in live safety alerts while the `"workspace_"` check passes. | Check every old row and field name across `src/` and `tests/` with `git grep` (or PowerShell `Select-String`) and inspect `git diff tests/known_answers/robot_limits.csv` to verify only the 10 `input`/`quantity` pairs changed. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 4 MINOR — scientifically sound, zero limit values change, and ready for human review and approval alongside D2's link-floor name choice and the D6 re-export choice.)*

## 6. Risks
- **A swapped mapping** (above). The loader's tests check every field against its CSV value; Claude's review compares the old and new `_SCALAR_ROWS` line by line.
- **Gemini's or your work in progress** that uses an old name after the rename fails loudly (unknown row, missing attribute), never silently.
- **Stop condition:** you prefer other names; the table in section 3 then changes before the build.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
