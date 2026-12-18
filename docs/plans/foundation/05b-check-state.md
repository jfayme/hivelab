# Step 5b: Safety gate, feedback checks (`check_state`)

- **Master plan:** `../foundation.md` (Inc 5b; split into 5b and 5c on 2026-12-17, your decision, so that Inc 8a need not wait for question 10)
- **Progress and approval:** `./progress.md`
- **Estimated session:** build about 60 min (Claude) plus your CSV edit about 10 min; tests about 50 min (Gemini), a separate session

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **CSV rows and commit:** you (D10) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file; `./progress.md`; `../foundation.md` section 6 (plausibility, temperatures, fault response) and the Inc 5b, 5c, 8a and 8b cards; `src/hivelab/safety/gate.py` (`SafetyViolation`); `src/hivelab/safety/limits.py`; `src/hivelab/arm/backend.py` (`JointState`, `ArmBackend.read_state`); `src/hivelab/arm/sim.py` (the fault injectors).
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/05b-check-state.md with sci-review (sub-plan mode).`
  2. To Gemini (Hydrogen at High): `Build the review page for docs/plans/foundation/05b-check-state.md following plan-roadmap Mode 1 (page) and its section 8 (Review brief).`
  3. To Claude, after your approval: `Build docs/plans/foundation/05b-check-state.md following plan-roadmap Mode 4. Stop before committing (step 4).`

     3a. Round 2, added 2026-12-17 at your request, best before your step 4 commit (choosing D7a (b) would change `feedback.py`). To Gemini (Hydrogen at High): `Build the round 2 review page for docs/plans/foundation/05b-check-state.md following plan-roadmap Mode 1 (page) and its section 8 (Review brief, round 2). use lavish to Explain to me in clear, simple language (but no simplistic explanation) what will be done in this package and what was the decision. Also, let's discuss the point Gemini raised. Make all of this use language that is beginner-friendly.`
  4. You: the two CSV rows and the commit (step 4).
  5. To Gemini (Hydrogen at High): `Test docs/plans/foundation/05b-check-state.md following plan-roadmap Mode 4 (tests).`
  6. To Gemini (Neon at High): `Run sci-review on step 05b of docs/plans/foundation.md (the step's commits in progress.md).`
  7. Added 2026-12-17 after both sci-reviews. To Gemini (Hydrogen at High): `Test the review follow-up (step 6) of docs/plans/foundation/05b-check-state.md following plan-roadmap Mode 4 (tests).`

  If you choose D10's alternative (the two counts as private constants), there is no CSV edit: prompt 3 drops "Stop before committing" and step 4 is skipped.

## 1. Goal
Judge every reading of the arm before anything uses it: stale, corrupt or implausible feedback stops motion, a single bad reading is counted and skipped, and the temperature ladder and motor fault flags are acted on. Also build the first trusted reading, by the startup consensus. Inc 8a (`move_joints`) and Inc 8b (the session) call these on every cycle. The measured-speed watch, which needs the `feedback,speed_max` value, follows in Inc 5c.

## 2. Known Answers Needed
- **Builds on:** `SafetyViolation` (`gate.py`, `6ff57a5`, `b53ba8b`); `JointState`, `FaultClass`, `checked_joint_array` (`backend.py`); the `RobotLimits` fields `feedback_age_max_s` (0.1 s), `feedback_jump_max_rad` (0.025 rad), `motor_temperature_warn_c`, `motor_temperature_park_and_cool_c` and `motor_temperature_final_c` (75, 90, 125 °C; names from `9e8a736`); `N_JOINTS`, `JOINT_NAMES` (`constants.py`); `SimArm`, `ManualClock` and the injectors (`sim.py`, `0245494`).
- **Values:** all from `load_limits()`; no test writes a limit as a literal. The incident case is the 2026-12-11 J5 reading, a jump of 0.0425 rad (the `feedback,jump_max` row's source).
- **New rows (D10), written by you with their source:**
  - `feedback,bad_in_a_row_max` = 1, unit `count`: "two bad readings in a row stop motion" (`foundation.md` section 6, approved at Gate 1 on 2026-12-15).
  - `feedback,startup_readings_min` = 3, unit `count`: "three readings with distinct sequence numbers before `enable()`" (Gate 1 H2, 2026-12-15).
- **Not needed:** `feedback,speed_max` (Inc 5c).

## 3. Design Decisions and Scope

**Files.**
- New `src/hivelab/safety/feedback.py`: `FeedbackHistory`, `start_feedback`, `check_state`. About 230 lines; the logic is about 110, the rest docstrings and one message per check, as in 5a.
- `src/hivelab/safety/limits.py`: the two count rows (D10), about 25 lines.
- `tests/test_limits.py`: the CSV row count, 69 → 71. One line, changed by Claude with your approval of D10 so that the commit is green (as in `bc70f78`).
- `docs/plans/foundation.md`: the Inc 5b card aligned with the approved decisions. `gate.py`: its module docstring points to `feedback.py`.

**Signatures.**

```python
@dataclass(frozen=True, eq=False)
class FeedbackHistory:
    """What check_state remembers per motor between readings; arrays (6,), read-only."""

    last_good_q_rad: np.ndarray  # float, finite: angle of the last good frame
    last_good_frame_time_s: np.ndarray  # float, finite: its frame time (Inc 5c)
    last_seq: np.ndarray  # int >= 0: sequence number of the last frame judged
    bad_in_a_row: np.ndarray  # int >= 0: bad frames since the last good one
    bad_total: np.ndarray  # int >= 0: bad frames since the history started


def start_feedback(
    readings: Sequence[JointState], limits: RobotLimits
) -> tuple[FeedbackHistory, tuple[str, ...]]: ...


def check_state(
    state: JointState,
    history: FeedbackHistory,
    limits: RobotLimits,
    *,
    parking: bool = False,
) -> tuple[FeedbackHistory, tuple[str, ...]]: ...
```

Both functions return the new history and the warnings, one line each. Both raise one `SafetyViolation` listing every reason (D7). A malformed call raises `TypeError` or `ValueError`, as in 5a D5. A frame time is `read_time_s - age_s`.

**Decisions (for your approval).**
- **D1. The split (your decision, 2026-12-17).** 5b is everything on the Inc 5b card except the measured-speed watch, plus the startup consensus (D9). 5c adds the `feedback,speed_max` row, its loader field, the speed watch over the true time between good frames, and a check that each new frame is later than the last good one. You build 5c when you give the value, and before Gate 2 and any powered motion. Until then nothing watches measured speed: 8a's tracking check catches a fall away from the commanded path, and nothing runs on hardware.
- **D2. A new module, `hivelab/safety/feedback.py`.** `gate.py` checks what we are about to command, in 317 lines; `feedback.py` judges what the motors report. Both sit in one package, so the one-gate rule (`AGENTS.md`) holds, and `SafetyViolation` is imported from `gate.py`. Rejected: appending to `gate.py`, which would mix two jobs in about 550 lines.
- **D3. A pure function, and an immutable history the caller passes back in.** `check_state` returns a new `FeedbackHistory` and the caller (8a, 8b) keeps it. Per motor it holds the last good angle, that frame's time, the last sequence number judged, the bad frames in a row and the bad frames in total (the count 8a's run record reports). The frame time goes unused until 5c, but storing it now means the history and its tests don't change then. Rejected: the card's `check_state(state, last_good_state)` with a `JointState`, which can hold neither the counts nor per-motor last good values taken from different reads. Also rejected: a stateful monitor object, whose hidden state is harder to test and unlike the rest of the gate.
- **D4. Each frame is judged once, and as a whole.** Per motor, compare the sequence number with `last_seq`:
  - below: the sequence went backwards, a fault;
  - equal: no new frame, so nothing is judged or counted again (the age check, D5, decides when it is stale);
  - above: a new frame. It is bad if its angle, torque or temperature is NaN or infinite, or if its angle is more than `feedback_jump_max_rad` from the last good angle. A change of exactly `jump_max` passes (inclusive, as in 5a D3). Skipped frames do not widen the threshold (section 6).

  A bad frame is counted, and none of its values are used, including its temperature and fault flags, because they all arrive in the same CAN frame as the angle. The next frame is compared with the last good angle. A single bad frame is a warning. Once `bad_in_a_row` exceeds `feedback_bad_in_a_row_max`, the motor has a fault: with the value 1, that happens at its second bad frame in a row. The count is per motor: one bad frame on joint 2 followed by one on joint 5 is not two in a row.
- **D5. Feedback age, checked on every call.** An age with 0 < `age_s` ≤ `feedback_age_max_s` passes. Above that is stale, including inf, a motor that has never reported. NaN, zero or a negative age is corrupt, since the contract never reports an age of 0. Both are faults.
- **D6. Temperature levels and fault flags are judged on each motor's latest good frame.** That is either a new good frame, or the unchanged frame if it was good. A level counts as reached at or above its value: 75 °C gives a warning, 90 °C `SAFE_PARK`, 125 °C `BACKSTOP`. This reads "at 90 °C" (section 6, H1) as ≥ 90.0; reading it as ">" would move each level up by one 0.1 °C step. Any nonzero `fault_flags` is a fault. One good frame is enough to act. Rejected: confirming a level over two frames. It would stop one false high reading from cutting torque (joints 2-3 drop when unfolded), at a cost of 20 ms, but nothing suggests such readings happen: CAN frames carry a checksum, and the one bad value seen so far (2026-12-11) read near 0, not high. Revisit if the logs from Gate 3 or Inc 13 show one.
- **D7. One error per call, listing every reason, with the most severe class.** The order is `BACKSTOP` (125 °C), then `STOP_AND_ALERT` (a stale or corrupt age, a sequence going backwards, too many bad frames in a row, fault flags), then `SAFE_PARK` (90 °C, which section 6 allows only with fresh feedback and no motor fault). Warnings (75 °C, a single bad frame) are returned, never raised. When the function raises, it returns no new history, so the caller keeps the one it had. A persisting fault therefore raises again on the next call, and a 125 °C reading still reaches `BACKSTOP`.
- **D8. `parking=True` is for the safe-park move only.** The M1 park (section 6) is a move made while a motor is at 90 °C or more, so with the default the park would stop at its first cycle. With `parking=True`, the 90 °C level becomes a warning, while 125 °C and every feedback fault still raise. The default is False, so a caller that forgets the keyword fails closed. Adding it now means 8a and 8b call the same function the sci-review checked. Rejected: catching `SAFE_PARK` inside the park loop, which would lose the updated history (D7).
- **D9. The startup consensus, `start_feedback(readings, limits)`, is the only way to start a history.** `readings` are successive `read_state()` results, in order. For each motor, it needs at least `feedback_startup_readings_min` frames with distinct sequence numbers; repeats of one frame count once. Every frame must pass D4-D6, and no bad frame is allowed at all. Their angles must span at most `jump_max` (max − min, inclusive). The history starts from the latest frame. A failure raises `STOP_AND_ALERT`, or `BACKSTOP` or `SAFE_PARK` for temperature as in D7. With torque off, 8b decides what each class means; it never enables. The caller collects the readings: 8b, with its own timeout. Rejected: building the consensus in 8b, already the largest increment. Also rejected: starting a history from one reading, which section 6 rules out ("a single bad reading cannot become the first target").
- **D10. The two counts are your values, so they go in the CSV (your choice).** "Two bad readings in a row" (section 6) and "three readings" (Gate 1 H2) decide when the arm stops or may start, as `tracking,grace_s` does. The three-bucket rule (`AGENTS.md`) therefore puts them in `robot_limits.csv`:
  - `feedback,bad_in_a_row_max` = 1, unit `count`: the most bad frames in a row a motor may send; one more stops motion. Field `feedback_bad_in_a_row_max`.
  - `feedback,startup_readings_min` = 3, unit `count`. Field `feedback_startup_readings_min`.

  The loader requires whole numbers, stores them as `int`, and refuses `bad_in_a_row_max` < 0 and `startup_readings_min` < 2. Your CSV edit and the code land in one commit, as in Inc 7′, because the loader refuses a file with a missing row. Alternative: private named constants in `feedback.py` that cite section 6 and H2. That needs no CSV edit, but bucket 3 of the rule is for mathematical identities and numerical guards, and these counts are neither.

**Added 2026-12-17, after the build, for your decision in round 2 (section 8).** D7a is a consequence of D7 found while building. D11 and D12 are built in Inc 8a and 8b; nothing in 5b changes unless you choose D7a (b).
- **D7a. The warnings of a call that raises.** A raising call returns no history (D7), so its warnings are not returned and its bad frames are not counted. Example: in one call, joint 5 sends a bad frame (a warning) and joint 3 reads 90 °C. The call raises `SAFE_PARK` with the 90 °C reason only; joint 5's bad frame is neither reported nor added to `bad_total`. At 50 Hz the next call usually sees a newer frame, so that bad frame is usually never counted. Safety is not affected: the fault is raised, and nothing uses the bad frame's values.
  - (a) Keep D7 as built; the run log (D11) records the reading, and its replay recovers the dropped warning and count. Claude's recommendation: no change to 5b, and the log is needed anyway.
  - (b) Also attach the call's warnings to the error: `SafetyViolation` gains a `warnings` tuple (empty by default), filled by `check_state` and `start_feedback`, so the session logs them at once. About 10 lines in `gate.py` and `feedback.py`, plus tests. The counts stay as in (a).
- **D11. The run log: record what goes in, and replay what was decided.** `check_state` and `start_feedback` are pure: the same readings, history and limits always give the same warnings, faults and counts, and they read no clock. So a run records its inputs, not its decisions: every `read_state()` result (the startup readings included) and every command sent, with the git commit, the limits file's SHA-256 and its full text. A replay (`hivelab replay <run>`, Inc 8b; moved from Inc 8a by sub-plan 08a D7, R4) runs `start_feedback` and `check_state` again over the recorded readings and rebuilds every decision, including what a raising call drops (D7a). Its test: the replay reproduces the run's event log exactly.
  - **Three parts per run, in `data/runs/<run_id>/`:** (1) telemetry, every cycle: one row per reading and one per command; (2) events, only on change: a warning when it starts and when it clears, with how many cycles it lasted; each fault with its class and every reason; each session state change; each move's start and end. A motor at 76 °C for an hour gives 2 event rows, not 180,000. (3) The run record: provenance and the final counts (Inc 8a card).
  - **Writes stay out of the 50 Hz loop.** The loop only puts rows on an in-memory queue; a writer thread stores them. Measured on this laptop (Windows, 2026-12-17; one simulated hour, `notebooks/runlog-format-2026-12-17/`): Option A's writer, saving one second of rows in one transaction, took 0.4 ms (median), 13-15 ms (99th percentile) and 20-35 ms at worst, longer than one 20 ms cycle; Option B's writer, saving one minute file, took 14-16 ms (median) and up to 41 ms. To measure again on the Ubuntu control host in Inc 8a.
  - **Prior art** (scoping review, 2026-12-17): libfranka keeps the last 50 state/command records in a ring buffer and attaches them to the exception when control fails; ROS 2 records every topic continuously into MCAP files; LeRobot stores datasets as Parquet and keeps the last N seconds of a rollout in memory; wrc writes one JSON line per skill call and keeps its 50 Hz harness violations in memory only; RobInHood writes one text log per session; the "ethical black box" (Winfield and Jirotka, TAROS 2017; draft open standard, arXiv 2205.06564) records sensor, actuator and control-decision data continuously; PUDA (preprint, arXiv 2607.26464) stores commands and responses in SQLite. None writes a text line per control cycle.
  - **Option A, SQLite (Claude's recommendation).** One file per run, `run.sqlite`, with four tables:
    - `run`, one row: `run_id`, `started_utc`, `ended_utc`, `end_reason`, `git_commit`, `git_dirty`, `limits_sha256`, `limits_csv` (the file's text), `geometry_sha256`, `urdf_sha256`, `backend` (`sim` or `motorbridge`), `versions` (JSON text).
    - `readings`, one row per `read_state()`: `cycle`, `read_time_s`, then `q_rad_1` to `q_rad_6`, and likewise `torque_nm_*`, `temp_c_*`, `age_s_*`, `seq_*` and `fault_flags_*` (38 columns).
    - `commands`, one row per call to the arm: `cycle`, `send_time_s`, `kind` (`enable`, `command`, `stop_hold`, `stop_damp`, `stop_torque_off`), `q_rad_*`, `dq_rad_s_*`, `tau_ff_nm_*` (21 columns; the arrays are empty for the stops).
    - `events`, one row per event: `cycle`, `read_time_s`, `wall_time_utc`, `kind` (`warning_start`, `warning_end`, `fault`, `state`, `move_start`, `move_end`), `joint`, `fault_class`, `message`, `cycles` (how long a warning lasted).

    The writer commits once per second in WAL mode, so a crash or a power cut leaves a consistent file missing at most the last second. Measured size: 85 MB per hour whatever the data, since SQLite stores every float in 8 bytes; 0.85 GB per 10 h. Compressed once with zstd after the run, as an archive, the file takes 19-63 MB per hour, but must be decompressed before it can be read. Read with Python's built-in `sqlite3`, `pandas.read_sql`, or a desktop viewer such as DB Browser for SQLite. No new dependency (SQLite 3.55 ships with the environment's Python).
  - **Option B, Parquet.** One folder per run: `run.json` (the same provenance fields); `readings/part-000001.parquet`, `part-000002.parquet`, ... and the same for `commands/`, with the same columns as Option A, one file per minute (3,000 rows); and `events.jsonl`, one JSON line per event, appended and flushed at once (a finished Parquet file cannot take one more row, and events are rare). The writer keeps one minute in memory, writes it under a temporary name and then renames it, so only whole files exist: a crash loses the minute in progress. Shorter files lose less but multiply: 10 s files make 3,600 per 10 h. Parquet stores each column compressed (zstd), with byte-stream-split encoding on the float columns (it puts the first bytes of every value together, then the second bytes, and so on, which zstd compresses better; it needs dictionary encoding switched off on those columns). Measured size: 18 MB per hour on smooth simulated data, 28 MB with assumed sensor noise passed through the motors' 16-bit encoding, 63 MB on random values (the worst case); so 0.2-0.6 GB per 10 h. The real size depends on the real sensor noise and is to be measured on Gate 3 data. Read with `pandas.read_parquet("readings/")`, which joins the minute files into one table, or with DuckDB in SQL; reading one column over 10 h reads only that column. New dependency: `pyarrow`, which LeRobot (WP2) needs anyway.
  - **Measured side by side** (2026-12-17, this laptop, one simulated hour per dataset; method, results and limits in `notebooks/runlog-format-2026-12-17/README.md`). The sensor noise is assumed, so the sizes bracket the real one; Gate 3 data gives it.
    - Size per hour: A 85 MB (19-63 MB if compressed after the run, as an archive); B 18-63 MB (28 MB with the assumed noise).
    - What a crash loses: A at most the last second; B up to the last minute.
    - Writer work: A 0.4 ms each second (worst 35 ms); B 15 ms each minute (worst 41 ms). Both run in the writer thread, outside the 50 Hz loop.
    - Reading 1 h back: one column, A 0.25 s and B 0.035 s; the whole `readings` table, A 2.0 s and B 0.06 s. A 10 h run takes about ten times as long (estimated, not measured).
  - **Why Claude recommends A.** What matters most in an incident log is the last seconds before a crash: A loses at most 1 s, B up to a minute. A keeps telemetry, events and provenance in one consistent file, with no new dependency, and 0.85 GB per 10 h is no problem for the control host's disk. B's strengths (files 1.3 to 5 times smaller, 3 times with the assumed noise; reads 7 to 35 times faster; LeRobot's format) remain available by exporting a finished run from A to Parquet. The measurements do not change the recommendation: with A, reading back a 10 h run still takes seconds (about 2.5 s for one column, 20 s for the whole `readings` table, estimated).
  - Both options share the three parts, the columns, the writer thread and the replay; only the storage differs.
- **D12. If the recorder fails** (a change of stop behaviour, so a sci- decision). Before the first `enable()`, the session checks the free disk space against the planned duration (85 MB per hour plus a margin). If a write fails during the run (disk full, an I/O error, or the writer thread dead or further behind than a set limit), the session holds and raises `STOP_AND_ALERT`: the arm never moves unrecorded. Alternative: keep running and warn on the console; not recommended, because a run without its log can be neither investigated nor replayed. You give the margin and the lag limit in the Inc 8a sub-plan.

**Out of scope:** the measured-speed watch (5c); what the session does with each class (8b); the tracking-error check (8a); building the run log (D11, D12: Inc 8a and 8b).

**Edge cases and fail-closed rules.**
- A motor that has never reported (age inf, sequence −1, NaN values) is both stale and "sequence went backwards"; both reasons are listed.
- Inputs are never changed; the returned history holds read-only copies.
- `TypeError` if `state` is not a `JointState`, `history` not a `FeedbackHistory`, `limits` not a `RobotLimits`, `parking` not a `bool`, or `readings` not a sequence of `JointState`. `ValueError` for an empty `readings`.
- A directly constructed `FeedbackHistory` checks shapes, finite floats and non-negative integers (`checked_joint_array`), like `JointState`.

## 4. Steps (10-25 min Each)
1. **Count rows in the loader** (Claude, D10, about 15 min): in `limits.py`, the two rows with unit `count`, a whole-number check, `int` fields and the two lower bounds; in `tests/test_limits.py`, the row count 69 → 71.
2. **History and `check_state`** (Claude, D3-D8, about 30 min): `feedback.py` with `FeedbackHistory` and `check_state`. Reasons name the joint, the field and both values, in the style of `gate.py` (`repr` numbers, ASCII units).
3. **Startup consensus** (Claude, D9, about 15 min): `start_feedback`; align the Inc 5b card of `foundation.md` and the `gate.py` docstring. Builder sanity run (not a test): stream a planned 1 rad move on `SimArm`, reading every 20 ms with the clock half a frame period off the grid; it never raises. Then check that each injector gives the result D4-D7 predict. Stop before committing.
4. **CSV rows and commit** (you, about 10 min): add the two rows to `robot_limits.csv`, each with `source`, `verified_by` and `date`; run `pytest -q -m "not slow and not hardware"`; commit everything with `$env:ALLOW_KNOWN_ANSWERS = "1"`, then `Remove-Item Env:ALLOW_KNOWN_ANSWERS`.
5. **Tests** (Gemini, about 50 min): `tests/test_feedback.py`, plus additions to `tests/test_limits.py`. Every limit comes from `load_limits()`, moved with `dataclasses.replace` where a case needs it.
   - **Jump:** a change of exactly `jump_max` passes and one `nextafter` above is bad; the 0.0425 rad J5 incident is bad, in both directions.
   - **One bad frame:** a warning; `bad_total` 1; the last good angle unchanged; none of its values used (a 125 °C temperature or nonzero flags in that frame raise nothing). The next good frame resets `bad_in_a_row`. Two bad frames in a row on one motor raise `STOP_AND_ALERT`; one each on two motors does not.
   - **Sequence:** a repeated number is not judged or counted again; a lower number raises.
   - **Age:** exactly `age_max` passes; one `nextafter` above and inf are stale; NaN, 0 and a negative age are corrupt.
   - **Temperature:** each of 75, 90 and 125 °C triggers exactly at the level and not 0.1 °C below it. With `parking=True`, 90 °C is a warning and 125 °C still `BACKSTOP`. `fault_flags` 1 raises `STOP_AND_ALERT`.
   - **Precedence:** 125 °C with a stale motor raises `BACKSTOP` with both reasons; 90 °C with a stale motor raises `STOP_AND_ALERT`; every reason is listed.
   - **`start_feedback`:** three agreeing frames pass and the history starts from the latest. Two distinct frames, one of them read twice, raise. A span exactly at `jump_max` passes and one `nextafter` above raises. One bad frame raises, and so does a motor that never reported.
   - **Types and immutability:** the `TypeError` and `ValueError` cases above; inputs unchanged; returned arrays read-only; the checks of a direct `FeedbackHistory` construction.
   - **With `SimArm`:** a streamed planned move never raises and `bad_total` stays 0. Each injector gives its result: `inject_implausible` with count 1 gives one warning and with count 2 `STOP_AND_ALERT`; `set_feedback_paused` goes stale once the age passes `age_max`; `set_temperature_c` at 90 °C gives `SAFE_PARK`; `set_fault_flags` gives `STOP_AND_ALERT`. The drill clock starts half a frame period off the grid (step 07 re-review, MINOR 3).
   - **`test_limits.py`:** the two rows load as `int`; a non-whole value, a wrong unit, `bad_in_a_row_max` = −1 and `startup_readings_min` = 1 are each refused.
6. **Review follow-up** (added 2026-12-17 from both sci-reviews; findings and the follow-up commit in `./progress.md`). Claude's code part is done: in `start_feedback` a negative sequence number is no frame (a `STOP_AND_ALERT` reason, not counted), and the jump is computed in Python floats. Tests (Gemini), in `tests/test_feedback.py`, every limit from `load_limits()`:
   - **Negative sequence numbers in `start_feedback`** (Gemini MINOR 1): joint 6 at −3, −2, −1 with fresh ages and finite values raises `SafetyViolation` with `STOP_AND_ALERT` (not `ValueError`), with `is negative` for each reading and `sent 0 distinct frame(s)`; −1, 0, 1 (the first reading from a motor that has not reported: age inf, NaN values) lists reading 1 as negative and `sent 2 distinct frame(s)`. The existing never-reported test now gets `sent 0 distinct frame(s)`.
   - **Repeats are judged in `start_feedback`** (Gemini MINOR 2): a frame read twice whose second copy holds a NaN torque raises `STOP_AND_ALERT`; one whose second copy holds `motor_temperature_final_c` raises `BACKSTOP`.
   - **Empty `str` and `bytes`** (Gemini MINOR 2): `start_feedback("", limits)` and `start_feedback(b"", limits)` raise `TypeError`, not `ValueError`.
   - **Span, not steps** (Claude MINOR 3): startup angles 0, 0.6 and 1.2 × `jump_max` on one joint (each step within `jump_max`, the span above it) raise, naming `feedback_jump_max_rad`.
   - **Startup warnings come from the latest reading** (Claude MINOR 3): `motor_temperature_warn_c` on reading 1 of 3 only gives no warning; on reading 3 only, one.
   - **A repeated frame is not judged again** (Claude MINOR 4): in `test_repeated_seq_is_not_judged_or_counted_again`, give the repeated frame an angle beyond `jump_max` from the last good one; no warning, and `last_seq`, `bad_in_a_row` and `bad_total` unchanged.
   - **No NumPy warning on an extreme angle** (Gemini MINOR 3): last good −1e308 rad, new frame 1e308 rad, under `warnings.simplefilter("error")`: one bad-frame warning returned, no Python warning.

**How we prove it works:** `pytest tests/test_feedback.py tests/test_limits.py -q` passes; `pytest -q -m "not slow and not hardware"` passes with the previous 677 tests plus the new ones (2 skipped as before); `ruff check .` and `ruff format --check .` are clean; pre-commit passes on the staged files.

## 5. Science-Critical
Yes. This code decides when the arm stops on bad feedback, and when torque is cut at 125 °C. A wrong comparison or class would either stop correct moves or let a stale or overheating arm keep moving. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-17, `sci-review` sub-plan mode):

Verified every cited limit against `tests/known_answers/robot_limits.csv` (`feedback,age_max` = 0.1 s, `feedback,jump_max` = 0.025 rad with 0.0425 rad J5 incident, `motor,temperature_warn/park_and_cool/final` = 75/90/125 °C) and verified both proposed D10 rows (`feedback,bad_in_a_row_max` = 1, `feedback,startup_readings_min` = 3, unit `count`) trace directly to human Gate 1 decisions (`foundation.md` §6 and H2, 2026-12-15) with zero invented values. Confirmed SI units on all signatures and fields, fail-closed behaviour (whole-frame discard on bad readings, `parking=False` default, `BACKSTOP > STOP_AND_ALERT > SAFE_PARK` precedence, no history returned on raise), separation of builder (Claude) and tester (Gemini), and clean single-session scope.

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 (Files) & §4.1 (lines 37, 100) | Step 1 says `tests/test_limits.py` needs only one line changed (`69 → 71`), but `test_real_limits_file_loads_and_matches_every_csv_row` (`tests/test_limits.py:96`) also looks up every scalar row in `_SCALAR_KEY_TO_FIELD`. Also, `RobotLimits.__post_init__` currently casts every scalar in `_SCALAR_FIELDS` to `float`, and D10 does not state whether CSV `"1.0"` is rejected for unit `count`. | Without adding the two keys to `_SCALAR_KEY_TO_FIELD`, `pytest` fails with `KeyError` at the human's Step 4 commit; without a separate `numbers.Integral` check and strict integer parsing, `1.0` or `bool` could slip through or builder and tester could disagree on `"1.0"`. | Update `_SCALAR_KEY_TO_FIELD` (+2 lines) alongside `69 → 71` in `tests/test_limits.py` (3 lines total); validate the two `int` fields in `limits.py` via a separate `_INT_SCALAR_FIELDS` `numbers.Integral` check (rejecting `bool` and `float` with `TypeError`) and strict integer text parsing (`re.fullmatch(r"[+-]?[0-9]+", text)` so `"1.0"` and `"1.5"` both fail). |
| MINOR | §3 (D4, D6, lines 76, 81) | D6 states that on an unchanged frame (`seq == last_seq`) temperatures and fault flags are judged "if it was good", without naming `bad_in_a_row[i] == 0` as the discriminator or checking finiteness of `temp_c` on that unchanged frame. | Re-reading the same bad frame twice within one 20 ms period must never leak its discarded 125 °C or fault flags into D6; conversely, if a synthetic `JointState` repeats `seq == last_seq` with `temp_c = NaN`, `NaN >= 75.0` evaluates `False` and would pass silently. | Use `bad_in_a_row[i] == 0` to gate D6 on unchanged frames, check `math.isfinite(state.temp_c[i])` before temperature comparisons (raising `STOP_AND_ALERT` if non-finite), and add a Step 5 test re-reading a bad frame containing 125 °C. |
| MINOR | §3 (D9 & Edge cases, lines 84, 96) | Three edge details of `start_feedback(readings, limits)` are implicit: (a) whether a backwards `seq` inside `readings` raises `STOP_AND_ALERT` rather than merely counting as a "distinct" sequence; (b) `str`/`bytes` are Python `Sequence`s; (c) whether 75 °C warnings across 3 startup readings are emitted once per motor (from the latest frame) or once per reading. | Prevents a naive `set(seq)` implementation from missing backwards sequence numbers at startup, prevents `"abc"` passing `isinstance(readings, Sequence)`, and keeps builder/tester agreement on warning counts. | Enforce non-decreasing per-motor `seq` across `readings` (raising `STOP_AND_ALERT` if lower), reject `str | bytes` with `TypeError` (as in `SafetyViolation`), and emit startup temperature warnings once per motor from the latest frame (or state per-reading explicitly). |
| MINOR | §3 (Signatures & Edge cases, lines 43–51, 97) | Directly constructed `FeedbackHistory` checks finite floats and non-negative integers, but does not mention the invariant `bad_in_a_row <= bad_total`; and Step 5 tests do not mention `feedback_bad_in_a_row_max == 0` (permitted by D10's `>= 0` bound). | Checking `bad_in_a_row <= bad_total` prevents impossible directly constructed histories in tests (consistent with `RobotLimits._contradictions`), and testing `bad_in_a_row_max == 0` proves the strict-zero setting faults on the very first bad frame. | Enforce `bad_in_a_row <= bad_total` (else `ValueError`) in `FeedbackHistory.__post_init__`, and add a `bad_in_a_row_max = 0` test case in Step 5. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 4 MINOR — scientifically sound, fail-closed, zero invented limits; ready for human decision on D6, D8, D10, and Question 11, then approval.)*

## 6. Risks
- **Silent wrong answers:** a bound off by one comparison (> against ≥), or a bad frame whose values are used anyway. The boundary tests pin each comparison, and the bad-frame test puts 125 °C into a bad frame.
- **No speed watch until 5c:** a fall that moves less than `jump_max` per frame (1.25 rad/s at 50 Hz) passes `check_state`, and only 8a's tracking check catches it. 5c must be `DONE` before Gate 2.
- **A motor whose every frame is bad goes without a temperature watch** (D4). Two bad frames in a row already stop motion and alert you, and you are present for every M1 session.
- **One false high temperature on an otherwise good frame** acts at once (D6); at 125 °C it cuts torque.
- **A raise returns no history** (D7). Callers must keep the history they had; 8a's and 8b's tests check that they do. The raising call's warnings and bad-frame counts are dropped too (D7a); the run log's replay (D11) recovers them.
- **For Inc 10** (found while planning, in motorbridge `7aabc98`): before its first frame, motorbridge reports a motor with sequence 0 and age 0 (`motor_abi/src/state_ffi.rs`), not the contract's −1 and inf; the RobStride fault code holds only the six fault bits, with the mode in a separate status code; the sequence number is a u64 that saturates and never wraps. Inc 10 must map these.
- **Stop conditions:** a test needs a value that is not in the CSV; a `SimArm` injector does not produce the reading D4-D6 assume.

## 7. Questions for Claude

## 8. Review brief

### Round 1 (2026-12-17, answered in R1-R5)
Gemini: build one Lavish page from this whole sub-plan so that you, the human, can understand and judge it, not only the questions below. Cover:
1. the goal and why it matters;
2. how it works, with a diagram of the parts and the flow: one reading going through D4-D7 to a new history, a warning or a raise, and where 8a and 8b call it;
3. each step: what changes, who builds it, how we prove it works;
4. the design choices and the alternatives rejected (D1-D10);
5. the risks, especially what could silently give a wrong answer;
6. the reference values you must supply: the two count rows of D10;
7. Claude's open questions, as one section among the others:
   - D6: is "at 90 °C" read as ≥ 90.0, and is one good frame enough to act on a temperature level?
   - D8: the `parking` keyword for the safe-park move.
   - D10: do the two counts go in the CSV or stay as private constants, and are the row names right?
   - Question 11 of `../foundation.md` section 1, the settle timeout for Inc 8a, which you asked to decide on this page. Show its context (the simulator result, the hardware estimate and its limits, the cost of a value that is too short or too long) and its options.

Plain language, with technical terms kept and explained. Write your decisions into "Review notes" at the end of this file, numbered R1, R2, ..., each with its round and date.

### Round 2 (added 2026-12-17, at your request)
Gemini: build a new Lavish page (keep the round 1 page) for you, the human, who is new to robotics software. Your prompt (Handoff, 3a) asks for clear, simple language that is never simplistic, and beginner-friendly throughout: keep each technical term and explain it the first time, with a concrete example. Cover:
1. **What step 5b does, and what was decided.** The problem (why every reading of the arm is judged before anything uses it); the parts (`FeedbackHistory`, `check_state`, `start_feedback`, the two count rows) and how one reading flows through them, with a diagram; the decisions D1-D10 with your round 1 answers (R1-R5); what was built (`./progress.md`, the Inc 5b build record).
2. **The point to discuss.** In your prompt, "the point Gemini raised" means D7a, the lost warnings of a call that raises (your choice on 2026-12-17; Claude found it while building). Show the example of D7a as a timeline of a few 20 ms cycles, why it happens, why safety is not affected, and options (a) and (b).
3. **The run log (D11), the main subject of this round:**
   - why it records inputs and replays decisions: what a pure function is, with an everyday analogy;
   - the three parts and what is written when (every cycle, only on change, once per run), with the 76 °C example (2 rows instead of 180,000);
   - why writes leave the 50 Hz loop (the measured worst cases, 35 ms for A and 41 ms for B, against a 20 ms cycle);
   - Option A and Option B side by side: what the SQLite file looks like (its four tables, their columns, three example rows of `readings` and of `events`); what the Parquet folder looks like (its file tree after 3 minutes, with the same example rows); how each is written; what a crash loses; the size per hour; how you read a run back (a short Python example for each); the new dependency;
   - a comparison table from D11's "Measured side by side", saying which numbers rest on assumed sensor noise (the sizes) and why Gate 3 gives the real ones; Claude's recommendation and the case for the other option;
   - what similar projects do (D11, prior art).
4. **The recorder-failure policy (D12).**
5. **A decision form, with nothing pre-selected:** D7a (a) or (b); D11 Option A or B; D12 as proposed or the alternative; free comments.

Write your answers into "Review notes" as R6, R7, ..., each marked round 2 with its date.

## Review notes

- **R1 (Round 1, 2026-12-17 — D6):** Approved as written: trigger at ≥ 75 / 90 / 125 °C on 1 good frame; revisit if Gate 3 or Inc 13 logs show spurious hot readings. *Applied: built as written (`_judge_levels` in `feedback.py`).*
- **R2 (Round 1, 2026-12-17 — D8):** Approved as written: `parking=False` default (fail-closed); `parking=True` downgrades 90 °C to a warning during safe-park while 125 °C and all feedback faults still raise. *Applied: built as written.*
- **R3 (Round 1, 2026-12-17 — D10):** Approved CSV rows with the proposed names: `feedback,bad_in_a_row_max = 1` and `feedback,startup_readings_min = 3` (unit `count`) added by you to `tests/known_answers/robot_limits.csv` in the atomic Step 4 commit. *Applied: the loader reads both rows (build, step 1); the two CSV rows are your Step 4.*
- **R4 (Round 1, 2026-12-17 — Question 11, settle timeout for Inc 8a):** Option (a) chosen — add new provisional CSV row `settle,timeout_s` (raises `STOP_AND_ALERT` if not settled; re-checked in Inc 13). Numeric value in seconds was left blank on the form (not invented here; human to confirm the value, e.g. Claude's recommended ~2.0 s, before Inc 8a). *Applied: recorded under "Open before Inc 8a" in `./progress.md` (`c12d063`); the row is added with Inc 8a.*
- **R5 (Round 1, 2026-12-17 — Approval):** Approved D1–D10 and all four `sci-review` pre-check minor notes (`b74634c`); ready for Claude to build Step 5b and stop before committing (Step 4). *Applied: approval recorded in `./progress.md` (`c12d063`); built with the four notes, not committed (build record in `./progress.md`).*
- **R6 (Round 2, 2026-12-17 — D7a):** Option (a) chosen — keep D7 as built; recover any dropped warnings and bad-frame counts via run-log replay (`hivelab replay <run>`). No code change needed in Step 5b before the human's Step 4 commit. *Applied: no change to 5b; the replay that recovers the dropped warnings is part of D11, built in Inc 8a.*
- **R7 (Round 2, 2026-12-17 — D11):** Option A chosen — SQLite (`data/runs/<run_id>/run.sqlite`, single file, 4 tables: `run`, `readings`, `commands`, `events`, WAL mode committing 1×/s, ≤ 1 s crash loss, 85 MB/h, zero new dependencies; built in Inc 8a and 8b). *Applied: recorded under "Open before Inc 8a" in `./progress.md` (`76c0b64`); built in Inc 8a and 8b.*
- **R8 (Round 2, 2026-12-17 — D12):** Approved as proposed (fail closed, never move unrecorded): pre-check free disk space before the first `enable()`, and hold + raise `STOP_AND_ALERT` if any write fails or the writer thread dies or lags past its limit. Human addition for Inc 8a: also enforce a minimum floor of **at least 5 GB free on disk** before `enable()`, and fail loudly. (Exact margin above planned duration and writer lag threshold to be confirmed in the Inc 8a sub-plan.) *Applied: recorded under "Open before Inc 8a" in `./progress.md` (`76c0b64`), with the 5 GB floor; built in Inc 8b.*
