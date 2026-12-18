# Step 04: Limits loader

- **Master plan:** `../foundation.md` (Inc 4)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 60-75 min (build about 40 min, tests about 30 min)

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file, `./progress.md`, `../foundation.md` section 6 (how the code uses each limit) and Inc 4, 5, 6, 8a and 12; `tests/known_answers/robot_limits.csv` and `tests/known_answers/README.md`; `src/hivelab/arm/backend.py` (`StopBehaviour`, the read-only array pattern of `JointState`).
- **Prompts, in order** (you paste each to the named model):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/04-limits-loader.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/04-limits-loader.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/04-limits-loader.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 04 of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Turn `tests/known_answers/robot_limits.csv` into one checked, read-only `RobotLimits` object carrying the file's SHA-256, so the gate (Inc 5), the trajectory (Inc 6), `move_joints` (Inc 8a) and the CLI (Inc 12) take every safety limit from your file and from nowhere else.

## 2. Known Answers Needed
- Builds on: Inc 3 (`46295d0`, rename `c7a6431`): `hivelab.arm.backend.StopBehaviour` with the values `hold`, `damp`, `torque_off`. `src/hivelab/safety/` does not exist yet.
- `tests/known_answers/robot_limits.csv`, all 69 rows, last changed in `e18980e` (2026-12-15). Every row is verified by JFA and dated 2026-12-11, 2026-12-14 or 2026-12-15, and every tolerance is 0. The file is UTF-8 without a BOM, with LF line endings kept by `.gitattributes`, so its SHA-256 is the same on Windows and Ubuntu. The tests read the expected values from this file; none are typed into the tests.
- Question 10 (the measured-speed threshold) is still open. If you choose option (b), its new row and its field arrive together in Inc 5: the loader's key set grows with the code that reads it (the Inc 4 card), so this step loads today's 69 rows.

## 3. Design Decisions and Scope

Files:
- `src/hivelab/safety/__init__.py` (empty) and `src/hivelab/safety/limits.py` (about 160 lines, about half of it the field list and the row table).
- `docs/plans/foundation.md`: the Inc 4 card names the checks below (two lines; same commit).

Public interface of `hivelab.safety.limits`. Each field is its CSV row, `input` and `quantity` joined, with the unit at the end (AGENTS.md); the per-joint rows (`joint1`-`joint6`, and `park_pose,jointN`) become one (6,) array. So a reader finds the row from the field name.
```python
LIMITS_PATH: Path  # <repo>/tests/known_answers/robot_limits.csv


@dataclass(frozen=True, eq=False)
class RobotLimits:
    # Per joint: (6,) float arrays, joints 1-6 in order, read-only.
    position_min_rad: np.ndarray
    position_max_rad: np.ndarray
    velocity_max_rad_s: np.ndarray
    acceleration_max_rad_s2: np.ndarray
    mit_kp_nm_per_rad: np.ndarray
    mit_kd_nm_s_per_rad: np.ndarray
    gravity_ff_max_nm: np.ndarray
    park_pose_rad: np.ndarray
    # Scalars.
    tcp_speed_max_m_s: float
    workspace_x_min_m: float
    workspace_x_max_m: float
    workspace_y_min_m: float
    workspace_y_max_m: float
    workspace_z_min_m: float
    workspace_z_max_m: float
    workspace_reach_max_m: float
    workspace_base_keepout_radius_m: float
    workspace_joint_z_min_m: float
    park_z_clear_m: float
    settle_joint_error_max_rad: float
    tracking_joint_error_max_rad: float
    tracking_grace_s: float
    feedback_age_max_s: float
    feedback_jump_max_rad: float
    motor_temperature_warn_c: float
    motor_temperature_park_and_cool_c: float
    motor_temperature_final_c: float
    motor_temperature_resume_c: float
    fault_stop_behaviour: StopBehaviour
    # Provenance.
    sha256: str  # hex digest of the file's bytes: the same bytes that were parsed
    path: Path


def load_limits(path: Path = LIMITS_PATH) -> RobotLimits: ...
```

Decisions beyond the Inc 4 card (accepted by you on 2026-12-16, before the pre-check):
- **D1. Named fields, not a dictionary keyed by row.** A misspelt field fails at once, in ruff and in the first test that touches it; a misspelt dictionary key fails only when that line runs, possibly mid-move. The units sit in the names. Rejected: `dict[(input, quantity)] -> float`.
- **D2. The unit column is checked.** Each row's `unit` must equal its field's unit: `rad`, `rad/s`, `rad/s^2`, `m`, `m/s`, `N*m/rad`, `N*m*s/rad`, `N*m`, `s` or `degC`. On the `fault,stop_behaviour` row, the allowed set `hold|damp|torque_off` must equal `StopBehaviour`'s values. A row edited to degrees, or to N·m where N·m/rad belongs, is refused instead of read as radians. Rejected: ignoring the column, which is how a unit mix-up would pass silently.
- **D3. The tolerance must be 0, and the provenance columns must be filled.** A limit is a bound, not a measured value, so a nonzero tolerance has no defined meaning: it is refused, not ignored. `source`, `verified_by` and `date` (ISO `YYYY-MM-DD`) must be filled on every row, so every limit the gate applies says who set it, when and why (`tests/known_answers/README.md`). Rejected: ignoring these columns.
- **D4. Values that contradict each other are refused at load.** The checks live in `RobotLimits.__post_init__`, so every `RobotLimits` is consistent, including one a test builds. They are orderings and signs that the design itself implies; no number is invented:
  - every number is finite (Python's `float()` accepts `nan` and `inf`);
  - per joint, `position_min < position_max`, and the park pose lies within that range;
  - strictly positive: joint speed, acceleration, kp, kd and gravity cap; tool speed, reach, keep-out radius, settle and tracking tolerances, grace window, feedback age and jump threshold;
  - workspace `x_min < x_max`, `y_min < y_max` and `z_min < z_max`;
  - `temperature_resume < temperature_warn < temperature_park_and_cool < temperature_final`;
  - added from the pre-check's note 3, approved by you on 2026-12-16 after the build: `workspace_base_keepout_radius < workspace_reach_max` (else every tool target is refused), `workspace_z_min <= park_z_clear <= workspace_z_max` (else the park route after IK is refused when needed), and `settle_joint_error_max < tracking_joint_error_max` (else the settle check accepts an arm the tracking check calls faulty).

  Why at load: some typos would surface only when the value is used, at the worst moment. A park pose outside its joint range is refused only during a thermal park; kd = 0 makes `DAMP` drop the arm instead of letting it sink slowly; a temperature ladder out of order skips a stage. Rejected: leaving every value check to the gate.

Other decisions:
- **Every problem in one error.** The loader collects every problem in the file, with its CSV line number, and raises one `ValueError` listing them all, so you can fix the file in one pass. Missing rows are listed by key. A changed header raises at once, because nothing else can be read. A missing file raises `FileNotFoundError`, from opening it.
- **Keys match exactly.** `input` and `quantity` are not stripped or lower-cased, so a stray space shows up as an unknown row plus a missing one. A completely empty line is skipped by Python's CSV reader; a line of empty fields is an unknown row.
- **Hash and parse the same bytes.** The file is read once; the SHA-256 is taken from those bytes and the same bytes are parsed, so the recorded hash always describes the values in use. A second read could see a file edited in between.
- **Default path from the repository layout:** `Path(__file__).resolve().parents[3] / "tests" / "known_answers" / "robot_limits.csv"`. This holds for the editable install in `environment.yml` (`-e .`); in any other install the file is missing and loading raises. Rejected: shipping a copy as package data (a second copy that can drift from the file you edit), and an environment variable (hidden configuration).
- **Read-only arrays,** copied in, as in `JointState`, so no caller can change a limit after loading. The few lines are written again rather than importing a private helper from `hivelab.arm`.
- **No caching.** Each call reads the file; the session (Inc 8b) loads once and passes the object on. A cache could keep serving old limits after you edit the file.
- **`eq=False`** (arrays, as in `JointState`). **No new exception class:** `ValueError` for content, `FileNotFoundError` for a missing file.

## 4. Steps (10-25 min Each)
1. **Write `limits.py`** (Claude): the row table (key to field and unit); `RobotLimits` with `__post_init__` (read-only arrays, the D4 checks); `load_limits` (header, the per-row checks of D2 and D3, the key set, the values, then construction). NumPy-style docstrings with units.
2. **Align `foundation.md`** (Claude): the Inc 4 card lists the unit, tolerance, provenance and consistency checks (D2-D4) and the one error listing every problem; its Tests line names them.
3. **Tests** (Gemini), in `tests/test_limits.py`. Expected values come only from `tests/known_answers/robot_limits.csv`, read by the test itself. Every broken file is a modified copy in `tmp_path`, never the real file.
   - The real file loads, and every one of its 69 rows equals its field, compared row by row from the CSV: joint k is index k-1, `park_pose,jointN` likewise, and `fault,stop_behaviour` is `StopBehaviour(value)`. So a swapped joint or a kp/kd mix-up fails.
   - `sha256` equals `hashlib.sha256(path.read_bytes()).hexdigest()`; `path` is the loaded path; `LIMITS_PATH` exists.
   - The per-joint fields are (6,) float64 and read-only; fields cannot be reassigned.
   - Each of these raises `ValueError` naming its row or key: a missing row; a duplicate row; an unknown row; a blank `expected`; a non-numeric value; `nan`; `inf`; a wrong unit (`deg` for `joint1,position_max`); a nonzero tolerance; a blank `source`, `verified_by` or `date`; a date that is not ISO; an unknown stop behaviour (`brake`); a changed allowed set on the stop-behaviour row; a ragged row; a changed header.
   - Each D4 check raises `ValueError` naming its fields: `position_min >= position_max` on one joint; a park pose outside its range; a zero `velocity_max`; a zero `mit_kd`; `workspace,x_min >= workspace,x_max`; `temperature_warn` above `temperature_park_and_cool`; `workspace,base_keepout_radius` not below `workspace,reach_max`; `park,z_clear` above `workspace,z_max`; `settle,joint_error_max` not below `tracking,joint_error_max`.
   - A direct `RobotLimits(...)` construction (pre-check note 3) refuses a per-joint field that is not (6,), stores read-only copies (changing the caller's array leaves the limits unchanged), and refuses each D4 contradiction.
   - A file with two problems reports both in one error.
   - A missing path raises `FileNotFoundError`.

**How we prove it works:** `pytest tests/test_limits.py -q` (all pass), then `pytest -q -m "not slow and not hardware"`, `ruff check .`, `ruff format --check .` (it also formats the Python block in this file), and pre-commit on the staged files.

## 5. Science-Critical
Yes. Every safety limit reaches the gate through this loader. A row mapped to the wrong joint or field, a misread unit, or an accepted typo would put a wrong limit on the arm with no error (AGENTS.md: motion limits, speeds, workspace and stop behaviour are sci-). Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-16, `sci-review` sub-plan mode):

Verified all 69 rows of `tests/known_answers/robot_limits.csv` map 1-to-1 to the 29 `RobotLimits` fields (8 per-joint `(6,)` arrays = 48 rows + 21 scalars) with matching SI/°C units and zero invented values.

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 (D3, line 80) | Python 3.11+ `datetime.date.fromisoformat()` accepts compact/week ISO dates such as `"20261214"` or `"2026-W50-1"`, and blank-checking `source`/`verified_by` without `.strip()` would accept whitespace-only cells. | Minor provenance hygiene gap against the stated `YYYY-MM-DD` and non-empty provenance rules. | Pair `date.fromisoformat(s)` with an exact `YYYY-MM-DD` check (e.g. `re.fullmatch(r"\d{4}-\d{2}-\d{2}", s)`) and require `.strip() != ""` on `source` and `verified_by`. |
| MINOR | §3 (D2, line 79; lines 91–92) | `csv.DictReader` silently puts extra columns under key `None` (e.g. an unquoted comma in `source`) and fills missing columns with `None`; similarly, `set(unit.split("\|"))` alone would accept duplicate tokens like `hold\|hold\|damp\|torque_off`. | An unquoted comma in a future edit to `source` shifts `verified_by`/`date` silently unless row width is checked explicitly before reading fields. | Parse with `csv.reader` (or check `len(row) != len(HEADER)`) to fail closed on any ragged row, and check `len(parts) == len(StopBehaviour)` alongside set equality on `fault,stop_behaviour`. |
| MINOR | §3 (D4, lines 81–86) & §4 (line 107) | Three frame-independent consistency inequalities are not checked by D4 (`workspace_base_keepout_radius_m < workspace_reach_max_m`, `workspace_z_min_m <= park_z_clear_m <= workspace_z_max_m`, `settle_joint_error_max_rad < tracking_joint_error_max_rad`), and §4 tests only show file-based D4 checks rather than direct `RobotLimits(...)` construction. | Inc 5 still fails closed if those are inverted, so this is non-blocking, but catching them at load prevents empty workspaces or guaranteed-failing thermal parks from slipping through a typo. | Optional to add to D4 (if human agrees); in §4 tests, also verify direct `RobotLimits(...)` construction enforces `__post_init__` checks (shape `(6,)`, read-only copy, D4 invariants). |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 3 MINOR — ready for human approval.)*

## 6. Risks
- **A wrong mapping** (joint 1 into index 1, kp into kd). Covered by the row-by-row test, which reads the CSV independently of the loader.
- **A plausible typo** (`workspace,x_max` 0.35 instead of 0.53) passes every check: no loader can tell. The values stay yours, and each run's provenance records the SHA-256 of the file it used (Inc 8a).
- **`dataclasses.replace` keeps the old hash.** A copy with changed values would still carry the file's SHA-256. Tests may use it to build edge cases; runtime code must not.
- **D4 fixes orderings.** If you ever want, say, `temperature_resume` above `temperature_warn`, the loader refuses until the check changes; that is the intent.
- **Stop conditions:** you reject one of D1-D4; or the CSV gains or loses a row before the build (for example question 10's). In that case this sub-plan is updated first, and the row table follows your file.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
