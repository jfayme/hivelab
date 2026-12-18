# Step 09c: Pose A in the limits file (Gate 2)

- **Master plan:** `../foundation.md` (Gate 2; Inc 12, `--to park|A`; Inc 13, stage 3)
- **Origin:** Inc 9 decision Q2 (2026-12-18): pose A is stored as named rows `pose_a,joint1..6` in `tests/known_answers/robot_limits.csv`, by the three-bucket rule (a human bench target).
- **Progress and approval:** `./progress.md`
- **Estimated session:** build about 25 min (Claude, about 25 lines and two one-line test updates); your CSV edit about 10 min; tests about 30 min (Gemini).
- **When:** once you have chosen pose A with `hivelab mirror --pose-rad ...`. It does not depend on 09b; either can go first.

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High) · **Pre-check and sci-review:** `Gemini` (Neon at High)
- **Branch:** `sci-foundation`
- **Read first:** this file; `./progress.md`; `../foundation.md` Gate 2 and Inc 12; `src/hivelab/safety/limits.py` (`_numeric_row_table`, `_PER_JOINT_FIELDS`, `RobotLimits`, `_contradictions`); `tests/test_limits.py`; `tests/test_limit_names.py`; `src/hivelab/mirror.py` `preview_pose`.
- **Prompts, in order:**
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/09c-pose-a.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval and once you have chosen pose A: `Build docs/plans/foundation/09c-pose-a.md following plan-roadmap Mode 4. Stop before committing (step 2 is mine).`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/09c-pose-a.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 09c of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Store pose A, the M1 bench target you approve at Gate 2, as six rows of yours in `robot_limits.csv`, loaded as `RobotLimits.pose_a_rad`. Inc 12's `--to A` and Inc 13's stage 3 then read the same approved values, and a test checks Gate 2's criterion on them.

## 2. Known Answers Needed
- **From you: the six angles of pose A, in rad**, chosen in `hivelab mirror`. Gate 2's criterion (`../foundation.md`): it passes `check_target`, and every waypoint of the move from A to the park pose passes `check_waypoint` (the safe park's own check, 8b R2). `hivelab mirror --pose-rad q1 ... q6` prints both checks.
- **The rows** (yours to write; agents never change this file):

  ```
  pose_a,joint1,<q1>,0,rad,<source>,<verified_by>,<date>
  pose_a,joint2,<q2>,0,rad,<source>,<verified_by>,<date>
  ...
  pose_a,joint6,<q6>,0,rad,<source>,<verified_by>,<date>
  ```

  - `input` is `pose_a` and `quantity` is `jointN`, written the other way round like `park_pose`'s rows;
  - `expected` is the angle in rad; `tolerance` 0 (the loader refuses any other); `unit` rad;
  - `source`, for example: `human decision 2026-12-xx (Gate 2): previewed in hivelab mirror; passes check_target and the path to park_pose`;
  - at the same edit, add the file's missing final newline (05b sci-review MINOR 5, still open).
- **A pose already previewed:** `0 0.3 0.5 0 0 0` passes both checks (09 build notes; tool at (0.2875, 0, 0.3889) m). It shows the format, not a recommendation: pose A is yours to choose.

## 3. Design Decisions and Scope
**Files:**
- `src/hivelab/safety/limits.py`:
  - `table[("pose_a", joint)] = ("pose_a_rad", k, "rad")` next to the park pose's line;
  - `"pose_a_rad"` in `_PER_JOINT_FIELDS`;
  - the field `pose_a_rad: np.ndarray` after `park_pose_rad`, read-only like the others, described in the docstring;
  - in `_contradictions`, the same range check as `park_pose_rad`.
- `AGENTS.md`, under Units and frames: "the park pose and pose A keep their names, without `joint_`".
- Two existing tests that list the per-joint fields by hand must change with the field, as in 7′: `_PER_JOINT_FIELDS` and the park-pose row branch in `tests/test_limits.py`, and `unprefixed_arrays` in `tests/test_limit_names.py`. The builder changes those lines in the build so the suite stays green, and says so; Gemini checks them.

**Decisions:**
- **D1. Where it lives: `RobotLimits.pose_a_rad`,** from your rows (your decision Q2). It keeps its own name, as `park_pose_rad` does.
- **D2. The loader checks only the joint ranges.** `check_target` and the path to park need the robot model and the gate, and both import `limits.py`. Gate 2's criterion is therefore a test on the committed rows (step 3), and Inc 12 still runs `check_target` and `check_path` before moving to A, as every move does.
  - Rejected: checking the criterion at load time. It would create an import cycle, and a model change would then show up as a limits file the loader refuses.
- **D3. The rows are required, as every row is;** there is no default pose A. Until your rows exist, the loader refuses the file, so Claude's change and your rows land in one commit (08b's pattern).
- **D4. Both directions of the path are checked:** park to A (stage 3's first move) and A to park (the safe park, 8b R2). Each is a `min_jerk_trajectory` checked with `check_path`, as `preview_pose` does for A to park. The two are the same positions in reverse order, but checking both costs nothing and assumes no symmetry.

## 4. Steps
1. **Build** (Claude, about 20 min): the files above.
   - Builder check: with your rows in a scratch copy of the CSV, `load_limits(copy)` gives `pose_a_rad`. A pose A outside joint 3's range is refused, naming `pose_a_rad` and joint 3.
   - Stop before committing.
2. **Your rows and the commit** (you, about 10 min):
   - add the six rows and the final newline;
   - run `pytest -q -m "not slow and not hardware"`;
   - commit Claude's files and the rows together with `$env:ALLOW_KNOWN_ANSWERS = "1"`, then `Remove-Item Env:ALLOW_KNOWN_ANSWERS`.
3. **Tests** (Gemini, about 30 min), in `tests/test_limits.py` and a new `tests/test_pose_a.py`:
   - **Loading:**
     - the six rows load into `pose_a_rad` in joint order, read-only;
     - a missing, duplicate or nonzero-tolerance `pose_a` row is refused, naming the row;
     - a value outside a joint's range is refused, naming `pose_a_rad` and the joint.
   - **Gate 2's criterion on the committed values:**
     - `check_target(limits.pose_a_rad, limits)` passes;
     - `check_path` passes on `min_jerk_trajectory` from park to A, and from A to park;
     - `preview_pose(limits.pose_a_rad, limits)` reports that both checks pass.

**How we prove it works:**
- `pytest tests/test_limits.py tests/test_limit_names.py tests/test_pose_a.py`;
- `pytest -q -m "not slow and not hardware"`;
- `ruff check .` and `ruff format --check .`; the pre-commit hooks.

## 5. Science-Critical
Yes. It adds a human target to the safety limits file and its loader, and Inc 12 moves the powered arm to it. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-18, `sci-review` sub-plan mode):

Verified zero invented values (`tests/known_answers/` untouched; the 6 `pose_a,joint1..6` values come exclusively from the human after Gate 2 preview in `hivelab mirror`, with `tolerance=0`, `unit=rad`, `verified_by`, and ISO `date`), verified SI units and naming alignment (`RobotLimits.pose_a_rad`, documented in `AGENTS.md` matching `park_pose_rad`), verified fail-closed loading (`load_limits` checks shape, finiteness, and `[joint_position_min_rad, joint_position_max_rad]` without creating a `limits ↔ gate` import cycle), verified Gate 2's bidirectional criterion (`check_target` + `check_path` park→A and A→park in independent Gemini tests `tests/test_pose_a.py`), and verified tight single-session scope (~25 lines). Three minor build notes to apply during implementation:

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 (`tests/test_limits.py:90`) | §3 lists updating `_PER_JOINT_FIELDS` and the `park_pose` branch in `tests/test_limits.py`, plus `unprefixed_arrays` in `tests/test_limit_names.py`, but omits `assert len(csv_rows) == 76` at `tests/test_limits.py:90`. | Adding the 6 `pose_a` rows raises row count from 76 to 82, so step 2's test run would fail on line 90 unless the builder updates it alongside the field lists. | Include `len(csv_rows) == 82` in step 1's list of one-line test updates (and have Gemini verify the exact line diff in step 3). |
| MINOR | §2 (line 36) & §4 step 2 | Reminds the human to add the trailing newline (`05b` MINOR 5) and states `0 0.3 0.5 0 0 0` is only a format example, not a recommendation. | Keeps CSV provenance clean and confirms row count moves `76 → 82` under `ALLOW_KNOWN_ANSWERS=1`. | Note `76 → 82` rows explicitly in step 2; zero impact on code behaviour. |
| MINOR | §3 D4 & §4 step 3 | When Pose A equals `park_pose_rad` (`min_jerk_trajectory` returns 0 waypoints), `check_path` passes vacuously; `test_pose_a.py` should still verify `check_path` works cleanly on both directions (and reject any non-passing copy in a negative check or confirm `q_pose != park`). | Ensures the bidirectional check in `test_pose_a.py` stays meaningful regardless of which angles the human picks at Gate 2. | Also assert `preview_pose` matches `check_target` and `check_path` on `limits.pose_a_rad` (already listed in step 3). |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 3 MINOR — scientifically sound, clean 3-bucket compliance, avoids import cycles, independent Gemini tests; ready for human approval once Pose A is chosen in `hivelab mirror`.)*

## 6. Risks
- **A pose that passes the gate but is not conservative at the bench** (near the deck, a cable or a clamp). The gate knows only the limits; your review in MeshCat is the check, and stage 3 starts with the deck empty (Gate 4's checklist).
- **A later limits change** (a smaller task-space box, for example) can make the stored pose A fail. The Gate 2 test then fails loudly, which is wanted.
- **Runs recorded before the rows exist** carry limits text without `pose_a`. The replay (09b) refuses them, naming the missing row (09b section 6). No powered run exists before this step.

## 7. Questions for Claude
(Left empty; the implementer fills it.)

## Review notes

- **R1 (2026-12-18 — Schema Approval, Build Deferred):** Human approved the `09c-pose-a.md` schema (`D1–D4`) and all three `sci-review` pre-check minor notes (`1c2613e`), and directed **building Step 09b first** while the human previews candidates in `hivelab mirror --pose-rad ...` to choose the 6 `pose_a` angles.
- **Note on folded rest pose (`park_pose`):** The folded zero/rest pose `[0, 0, 0, 0, 0, 0]` is already `park_pose` in `tests/known_answers/robot_limits.csv`. Pose A must be an off-park pose passing `check_target` and `park <-> A` `check_path`: setting `pose_a == park_pose` yields `Δq = 0`, `N = 0` waypoints in `min_jerk_trajectory`, and zero arm motion in Inc 12 (`--to A`) and Inc 13 Stage 3 (`10 cycles of park -> pose A -> park`).
