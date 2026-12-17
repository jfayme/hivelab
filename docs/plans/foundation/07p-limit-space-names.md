# Step 7′: Name the limits by the space they act in

- **Master plan:** `../foundation.md` (Inc 7′, added 2026-12-17; built after Inc 7, before Inc 8a)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 60 min (build about 30 min, your CSV edit about 10 min, tests about 20 min)

## 0. Handoff
- **Build:** `Gemini` (Orchestrator: Carbon planner, Hydrogen executor at High; a sci- step) · **CSV edit and commit:** you · **Tests:** `Claude` (Opus, xhigh)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file; `src/hivelab/safety/limits.py` (`_PER_JOINT_ROWS`, `_SCALAR_ROWS`, `RobotLimits`); `tests/known_answers/robot_limits.csv`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/07p-limit-space-names.md with sci-review (sub-plan mode).`
  2. After Inc 7 is `DONE` and you approve this plan, to Gemini (Orchestrator, Carbon planner): `Build docs/plans/foundation/07p-limit-space-names.md following plan-roadmap Mode 4. Stop before committing (step 3).`
  3. You: the CSV edit and the commit of step 3.
  4. To Claude: `Test docs/plans/foundation/07p-limit-space-names.md following plan-roadmap Mode 4 (tests).`
  5. To Claude: `Run sci-review on step 7′ of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Name every limit by the space it constrains, in the standard terms of Lynch and Park, so a reader of the gate, its refusal messages and the CSV sees at once whether a check acts on the joint angles directly or on the tool through forward kinematics (and so depends on the URDF model, verified only at Gate 3).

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
| `workspace,joint_z_min` | `links,origin_z_min` | `links_origin_z_min_m` |

Renamed fields only (the `jointN` rows already say joint space; the CSV does not change): `position_min_rad`, `position_max_rad`, `velocity_max_rad_s`, `acceleration_max_rad_s2` and `gravity_ff_max_nm` gain the prefix `joint_` (for example `joint_velocity_max_rad_s`).

Unchanged: `park_pose,jointN` and `park,z_clear` (park route settings whose names already say what they are), the MIT gains, `settle,joint_error_max`, `tracking,*`, `feedback,*`, `motor,*`, `fault,stop_behaviour`. The coming `feedback,speed_max` row (Inc 5b) is a joint-space limit on measured joint speed; its name stays as you decided.

Decisions (**for your approval**):
- **D1. Lynch and Park's terms; "workspace" is not used for a limit.** Our tool box, reach and keep-out are a region of task space that you chose, not the arm's workspace. Rejected: keeping `workspace`, which a robotics reader takes to mean the reachable set.
- **D2. Three groups, not two.** The floor on the origins of joints 3-6 constrains intermediate links, not the tool, so it is neither a joint-space nor a task-space limit; Lynch and Park treat it as an obstacle (the table) mapped into configuration space. Its group `links` says what it acts on. **Your choice of name**: `links,origin_z_min` (proposed) or `link_clearance,z_min`.
- **D3. Flat names with a prefix.** `limits.task_space_z_min_m`, `limits.joint_velocity_max_rad_s`. Rejected: nested groups (`limits.task_space.z_min_m`), which change the loader's structure and every access for no gain in safety.
- **D4. No translation table; CSV and code change in one commit.** The loader refuses unknown rows, so the renamed CSV and the renamed `limits.py` must land together, and only you may commit the CSV. Rejected: the loader accepting old and new names, which keeps both vocabularies alive.
- **D5. Living documents are updated; dated records are not.** Updated: `foundation.md` (section 6 and the cards from Inc 8a on), ADR-0005 (one sentence with the three terms and their source), `docs/plans/robot-limits-explained.md`, and the docstrings and messages of `limits.py`, `gate.py` and `trajectory.py`. Left as written: sub-plans 04-07, past `progress.md` entries, the notebooks, and the `source` text of the CSV rows (dated records of your decisions).
- **Out of scope:** a tool-orientation limit (tool tilt for open vials, M2). It is the missing task-space limit; it gets its own row and step when M2 needs it.

## 4. Steps (10-25 min Each)
1. **Code** (Gemini): `_PER_JOINT_ROWS`, `_SCALAR_ROWS`, `_POSITIVE_FIELDS` and `RobotLimits` in `limits.py`; every use in `gate.py`, `trajectory.py`, `sim.py` (if any) and their tests (`test_limits.py`, `test_gate.py`, `test_trajectory.py`, `test_sim_arm.py`). A pure rename: no logic, order or value changes.
2. **Documents** (Gemini): D5's living documents.
3. **CSV and commit** (you): rename the `input` and `quantity` cells of the ten rows in section 3, run `pytest -q -m "not slow and not hardware"`, then commit everything with `ALLOW_KNOWN_ANSWERS=1`.
4. **Tests** (Claude): the loader refuses each old row name; no `RobotLimits` field contains `workspace`; every test still passes with unchanged expected values.

**How we prove it works:** `git diff` of the CSV shows only `input` and `quantity` cells changed; `pytest -q -m "not slow and not hardware"` passes with the same counts as before the step plus Claude's new tests; `grep -rn "workspace_" src tests` finds nothing; `ruff check .` and `ruff format --check .` pass.

## 5. Science-Critical
Yes. It touches the limits file and every safety check that reads it. A rename that maps a row to the wrong field (for example `x_min` to `x_max`) would change a limit silently; the unchanged test suite and the field-by-field CSV diff catch that. Branch `sci-foundation`.

## 6. Risks
- **A swapped mapping** (above). The loader's tests check every field against its CSV value; Claude's review compares the old and new `_SCALAR_ROWS` line by line.
- **Gemini's or your work in progress** that uses an old name after the rename fails loudly (unknown row, missing attribute), never silently.
- **Stop condition:** you prefer other names; the table in section 3 then changes before the build.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
