# Step 8a: `move_joints` command and the run log

- **Master plan:** `../foundation.md` (Inc 8a; the run log is decision D11 of `./05b-check-state.md`, approved in round 2 as R7, and the recorder failure is D12, approved as R8)
- **Progress and approval:** `./progress.md`
- **Estimated sessions:** two builds, because the step is about twice the session size. Part A is the run log: build about 60 min (Claude), plus your CSV edit, about 10 min, then tests about 50 min (Gemini). Part B is `move_joints`: build about 60 min (Claude), then tests about 60 min (Gemini). Each runs in its own session, in that order.

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh), Parts A and B · **CSV rows and commit:** you (step A3) · **Tests:** `Gemini` (Hydrogen at High), Parts A and B
- **Branch:** `sci-foundation` (the plan's only branch)
- **Prerequisite:** Inc 5c `DONE`, so the speed watch runs in every streamed cycle and the CSV holds 72 rows before step A3.
- **Read first:** this file; `./progress.md` (the Inc 5b entry, "Notes for the Inc 8a sub-plan"); `./05b-check-state.md` D3, D7, D7a, D11 and D12; `../foundation.md` question 11, section 6 (tracking, settle, fault response) and the Inc 8a and 8b cards; `src/hivelab/safety/feedback.py`, `gate.py` and `limits.py`; `src/hivelab/motion/trajectory.py`; `src/hivelab/arm/backend.py` and `sim.py`; `src/hivelab/robot/model.py` (`gravity_torque_nm`, `URDF_PATH`); `notebooks/runlog-format-2026-12-17/README.md`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/08a-move-joints.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build Part A of docs/plans/foundation/08a-move-joints.md following plan-roadmap Mode 4. Stop before committing (step A3).`
  3. You: the two CSV rows and the commit (step A3).
  4. To Gemini (Hydrogen at High): `Test Part A of docs/plans/foundation/08a-move-joints.md following plan-roadmap Mode 4 (tests).`
  5. To Claude: `Build Part B of docs/plans/foundation/08a-move-joints.md following plan-roadmap Mode 4.`
  6. To Gemini (Hydrogen at High): `Test Part B of docs/plans/foundation/08a-move-joints.md following plan-roadmap Mode 4 (tests).`
  7. To Gemini (Neon at High): `Run sci-review on step 08a of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Move the arm from the target it holds to a goal, safely and on the record. Every waypoint is checked before anything is sent, and every reading is judged as it arrives. The motors hold the last commanded target on any fault. Every reading, command and decision goes into a run log that can be investigated afterwards. This is the first code that commands the arm. Inc 8b (the session) calls it, and Inc 12 runs it on hardware.

## 2. Known Answers Needed
- **Builds on:** `check_state`, `FeedbackHistory` and `start_feedback` (5b and 5c); `check_target`, `check_waypoint` and `SafetyViolation` (5a); `min_jerk_trajectory` (6); `gravity_torque_nm` and `URDF_PATH` (2); `ArmBackend`, `JointState`, `StopBehaviour`, `FaultClass`, `ArmBackendError` and `checked_joint_array` (3, 7); `SimArm` and `ManualClock` (7); `CONTROL_PERIOD_S`, `N_JOINTS` and `JOINT_NAMES` (`constants.py`).
- **Existing rows used:** `tracking,joint_error_max` (0.10 rad), `tracking,grace_s` (0.10 s), `settle,joint_error_max` (0.01 rad), `fault,stop_behaviour` (hold), and every row the gate and the planner read. All values come from `load_limits()`; no test writes a limit as a literal.
- **New rows, written by you (step A3); values still to give:**
  - `settle,timeout_s`, unit `s` (question 11; you chose option (a), a provisional row, on 2026-12-17, R4). The longest time after the last waypoint for every joint to read within `settle,joint_error_max`; after that the move holds and raises `STOP_AND_ALERT`. **Claude recommends 2.0 s**: more than twice the hardware estimate at the tracking limit (0.7-0.9 s on joints 1 and 2, question 11), because a false alarm costs more than a late one. Re-checked against the Inc 13 holds.
  - `runlog,writer_lag_max`, unit `s` (D12, R8: "the lag threshold set in Inc 8a"). The longest a logged row may wait before it is committed to disk; beyond it, the move holds and raises `STOP_AND_ALERT`. **Claude recommends 2.0 s.** A healthy writer commits once per second (`RUNLOG_COMMIT_PERIOD_S`, D2), so its lag stays below 1 s plus one commit. The worst commit measured on this laptop took 35 ms. 2.0 s leaves about 1 s for the operating system to delay the writer thread (on Windows, an antivirus scan of the file, for example) before the arm stops. A crash loses at most this much data. Too short: correct runs stop when the disk is briefly slow. Too long: more of the run is lost in a crash. Provisional, re-measured on the Ubuntu control host.
- **Later, with Inc 8b:** the free-disk floor before `enable()` (D12, R8: at least 5 GB), as its own row; see D8 below.

## 3. Design Decisions and Scope

**Files.**
- Part A, new `src/hivelab/runlog.py`: `RunLog` and `RunLogError`. About 290 lines, of which about 140 are logic.
- Part A, `src/hivelab/constants.py`: `RUNLOG_COMMIT_PERIOD_S = 1.0` (D2). `src/hivelab/safety/limits.py`: the two rows, their fields `settle_timeout_s` and `runlog_writer_lag_max_s`, both strictly positive, and one contradiction (D2). About 12 lines.
- Part A, tests changed by Claude so that your commit is green, with your approval of this sub-plan (as in 5b): `tests/test_limits.py`, row count 72 → 74 and the two keys; `tests/test_constants.py`, the name added to the station-constant list (nine → ten; the test's name changes with it).
- Part B, new `src/hivelab/commands.py`: `move_joints`, `MoveResult` and `MoveFault`. About 270 lines, of which about 130 are logic.
- Part B, documents: the Inc 8a card and question 11 of `../foundation.md` aligned with the decisions; D11's "Inc 8a" for the replay changed to Inc 8b (D7).

**Signatures (Part A).**

```python
class RunLogError(RuntimeError):
    """The run log cannot record: its writer died, failed to write, or fell behind."""


class RunLog:
    """One run's SQLite log, data/runs/<run_id>/run.sqlite (D11)."""

    def __init__(
        self,
        runs_dir: Path,
        *,
        backend: str,  # "sim" or "motorbridge"
        limits: RobotLimits,
        clock: Callable[[], float] = time.monotonic,  # host time, s, for the lag
        commit_period_s: float = RUNLOG_COMMIT_PERIOD_S,
    ) -> None: ...

    def log_reading(self, state: JointState) -> int: ...  # starts a cycle, returns its number
    def log_command(
        self,
        kind: str,  # "enable", "command", "stop_hold", "stop_damp", "stop_torque_off"
        send_time_s: float,
        q_rad: np.ndarray | None = None,
        dq_rad_s: np.ndarray | None = None,
        tau_ff_nm: np.ndarray | None = None,
    ) -> None: ...
    def log_warnings(self, read_time_s: float, warnings: tuple[str, ...]) -> None: ...
    def log_event(
        self,
        kind: str,  # "fault", "state", "move_start", "move_end"
        read_time_s: float,
        message: str,
        *,
        joint: str | None = None,
        fault_class: FaultClass | None = None,
    ) -> None: ...
    def check_healthy(self) -> None: ...  # raises RunLogError
    def close(self, end_reason: str) -> None: ...

    # Also a context manager: on leaving, close("closed") or close("exception: <type>").
```

**Signatures (Part B).**

```python
@dataclass(frozen=True, eq=False)
class MoveResult:
    history: FeedbackHistory  # the latest history: pass it to the next check
    q_held_rad: np.ndarray  # (6,), the target the motors now hold: q_goal
    residual_rad: np.ndarray  # (6,), last good angle minus q_goal, at the end
    settle_time_s: float  # from the last waypoint sent to settled
    cycles: int  # command_position calls sent
    overruns: int  # cycles that started more than one period late


class MoveFault(SafetyViolation):
    """A move stopped. The motors hold q_held_rad; history is the latest good one."""

    history: FeedbackHistory
    q_held_rad: np.ndarray  # (6,)


def move_joints(
    arm: ArmBackend,
    q_goal_rad: np.ndarray,
    *,
    q_held_rad: np.ndarray,
    history: FeedbackHistory,
    limits: RobotLimits,
    run_log: RunLog,
    clock: Callable[[], float],  # host monotonic time, s
    wait_until: Callable[[float], None],  # returns at or after the given clock time
    stop_requested: Callable[[], bool],  # the Ctrl-C flag (8b sets it)
    parking: bool = False,
) -> MoveResult: ...
```

**Decisions (for your approval).**

*Part A, the run log.*
- **D1. The run log as approved (D11 Option A, R7), with what building it needs.** One SQLite file per run, `run.sqlite` in WAL mode, with D11's four tables and columns. The caller gives the directory: `data/runs/` for real runs, a temporary directory in tests. The control loop only converts each row to plain numbers and puts it on an in-memory queue. A writer thread inserts the rows and commits once per `commit_period_s`, so writing never blocks the 50 Hz loop. Details the build needs:
  - **Run id:** the UTC start time, `YYYYMMDDTHHMMSS_ffffffZ`. If the run's directory already exists, `RunLog` raises `RunLogError`; it never overwrites a run.
  - **Provenance, written in the `run` row before `__init__` returns** (the Inc 8a card's provenance file):
    - `git_commit`, and `git_dirty` (any tracked file changed: `git status --porcelain --untracked-files=no` is not empty);
    - `git_status`, the full `git status --porcelain` text, untracked files included;
    - `limits_sha256` and `limits_csv`, the file's text. The file is read again and must hash to `limits.sha256`, otherwise `RunLogError`: the file changed since it was loaded;
    - `geometry_sha256` (`tests/known_answers/robot_geometry.csv`) and `urdf_sha256` (`URDF_PATH`);
    - `backend`, and `platform` (`platform.platform()`);
    - `versions`, a JSON object holding Python, numpy, pinocchio, motorbridge, SQLite and hivelab. A package that is not installed is recorded as `"not installed"`: that is a fact about the run, not a fallback.
    - If git cannot be run, `RunLogError`: no run without its provenance.
  - **Cycle numbers:** `log_reading` starts a new cycle and returns its number. Commands and events take the current cycle, so no caller numbers rows.
  - **NaN:** SQLite stores a NaN float as NULL, and a motor that has never reported reads NaN. Every value column is a reading, so NULL means NaN. Readers convert NULL back to NaN, and a test checks the round trip. Infinity is stored as itself.
  - **Warnings on change** (D11: "a motor at 76 °C for an hour gives 2 event rows"). `log_warnings` is called once per cycle, with an empty tuple when nothing is wrong. Each warning has a key: the joint (the first word of its text) and the last `RobotLimits` field named in it. This gives `motor_temperature_warn_c` for 75 °C, `motor_temperature_park_and_cool_c` for 90 °C while parking, and `feedback_bad_in_a_row_max` for every bad frame, whatever the reason. A key that appears writes `warning_start`, with the full text. A key that disappears writes `warning_end`, with the number of cycles it lasted. `close` ends the warnings still open. Rejected: returning structured warnings from `check_state`. That would change the 5b interface and its 50 tests to save a few lines here. Text without a field name is keyed by its whole text, so a warning is never dropped.
- **D2. When the writer fails, the move stops (D12, R8).** `check_healthy()` raises `RunLogError` in three cases: the writer thread is dead, an insert or a commit has failed, or the oldest row not yet committed was queued more than `runlog_writer_lag_max_s` ago (by `clock`). `move_joints` calls it every cycle and turns the error into `STOP_AND_ALERT` (Part B), so the arm never moves unrecorded. The commit period is a fixed design value, approved in D11 (once per second), so it lives in `constants.py` (`RUNLOG_COMMIT_PERIOD_S = 1.0`). The loader refuses a `runlog,writer_lag_max` that is not above it, since every run would then stop.
- **D3. Logging never raises in the loop.** `log_*` only checks its arguments and queues. A failure inside the writer is stored and reported by the next `check_healthy()`. `close(end_reason)` stops the writer, commits everything, writes `ended_utc` and `end_reason`, and raises `RunLogError` if the writer had failed.

*Part B, `move_joints`.*
- **D4. The order of one move.** Nothing is sent before every check of steps 1-4 has passed.
  1. Read a fresh state, log it, and pass it to `check_state` with the history the caller passed in.
  2. Run `check_target(q_goal)`. A refusal raises `MoveFault(REFUSED)`.
  3. Plan with `min_jerk_trajectory(q_held, q_goal, limits)`. The plan starts from the **held target**, not from the measured pose (5b note). With N = 0 (Δq = 0), log `move_start` and `move_end` and return: nothing is sent.
  4. Run `check_waypoint` on every waypoint, the first from (q_held, 0), each later one from the waypoint before it. The first refusal raises `MoveFault(REFUSED)`, naming the waypoint (`waypoint i of N`). Pass the same `q_held` array to the planner and to the first check (step 6 note).
  5. Stream. The cycles are timed from `t0 = clock()` after planning: cycle i waits until `t0 + i × CONTROL_PERIOD_S`, a product and not a running sum, so the schedule does not drift (step 07, MINOR 2). Each cycle:
     - read the state, log it, run `check_state`, and log its warnings;
     - check tracking (D5), `run_log.check_healthy()` and `stop_requested()`;
     - re-run `check_waypoint` on this cycle's waypoint;
     - if all pass, send `command_position(q_i, dq_i, gravity_torque_nm(q_i))` and log it.

     A cycle that starts more than one period late is counted as an overrun, not a fault: the arm then moves more slowly along the same path.
  6. Settle. Keep sending `(q_goal, 0, gravity_torque_nm(q_goal))` each cycle, with the same checks (the re-check passes trivially). The move is settled when every joint's latest frame was good (`bad_in_a_row` 0) and every `|last good q − q_goal| ≤ settle_joint_error_max_rad`. Then it logs `move_end` and returns. A reading taken at or after `settle_timeout_s` from the last waypoint that is not settled raises `STOP_AND_ALERT`, listing each joint's residual (question 11, R4).
- **D5. Tracking uses the last good angle, over the grace window.** The tracking error is `|history.last_good_q_rad − q_commanded|` per joint. `q_commanded` is the target the motors are following: the waypoint sent in the previous cycle, or `q_held` before the first send. It is never `state.q_rad`, because a bad frame's values must not be used (5b, Claude MINOR 2). An error above `tracking_joint_error_max_rad` starts a timer at that reading's `read_time_s`. A reading at or below the limit resets it. The move raises `STOP_AND_ALERT` at the first reading at which the error has stayed above the limit for at least `tracking_grace_s` (now − start ≥ grace, inclusive, as everywhere in the gate).
- **D6. The fault response (Layer 1) and the classes.** Every failure raises one `MoveFault` listing every reason of that cycle, with the most severe class, in 5b's order (D7: `BACKSTOP`, then `STOP_AND_ALERT`, then `SAFE_PARK`). The build reuses 5b's ordering rather than copying it.
  - `REFUSED`: steps 2 and 4, before anything is sent. Nothing is sent or stopped, and the command log is unchanged.
  - `check_state`'s own class: `SAFE_PARK`, `STOP_AND_ALERT` or `BACKSTOP`.
  - `STOP_AND_ALERT`: tracking (D5), the run log (D2), the stop flag ("stop requested"), the settle timeout (D4.6), and an `ArmBackendError` while reading or sending.
  - **A waypoint that fails the per-cycle re-check raises `STOP_AND_ALERT`, not `REFUSED`** (the card's proposal of 2026-12-16, for you to confirm). It had passed before the move, so something changed. Nothing in 8a can change it, because the limits and the plan are immutable, so this re-check is defence in depth. It costs one `check_waypoint` per cycle, under a millisecond.

  If anything was sent, the move then calls `arm.stop(limits.fault_stop_behaviour)` (hold: the last commanded target and feed-forward, never a target built from feedback) and logs it. If nothing was sent, it calls nothing, because the motors still hold what the session gave them. The fault is logged as one `fault` event, with its class and every reason.

  `MoveFault` carries the latest history and the held target, so the session (8b) can keep holding and judging the next frames. With the history it had before the move, the next frames could be bad, since the arm has moved since. If the hold itself raises `ArmBackendError`, that error propagates, chained to the fault. That case is the E-stop's (section 6, backstop). Argument errors (`TypeError`, `ValueError`) are raised before anything is read. Any other exception propagates unchanged.
- **D7. The replay moves to Inc 8b** (D11 placed it in Inc 8a). A replay starts from `start_feedback` over the recorded startup readings, and only the session (8b) collects those. A replay of one move would also need the history it started from. The 8a tests check instead that everything a replay needs is recorded: every reading, every command and the limits text.
- **D8. The free-disk check is a floor, without a margin for duration** (for you to decide). D12 asked for "the planned duration (85 MB per hour) plus a margin". But a session has no planned duration, and the 5 GB floor (R8) holds about 59 hours of log. Claude proposes the floor alone: a new row `runlog,disk_free_min` = 5 GB, checked by 8b before `enable()`. A disk that fills during a run is caught by the writer's error (D2). Alternative: the session asks for a planned duration and checks `5 GB + 85 MB × hours`.

**Out of scope:** the session states, the signal handler, enable and torque off, the free-disk check and the replay (8b); real-time timing on hardware, with a `wait_until` built on `time.monotonic` (Inc 12); exporting a run to Parquet (later).

**Edge cases and fail-closed rules.**
- `q_goal_rad` and `q_held_rad` go through `checked_joint_array` and must be finite (`ValueError`). `arm` must be an `ArmBackend`, `history` a `FeedbackHistory`, `limits` a `RobotLimits`, `run_log` a `RunLog` and `parking` a `bool` (`TypeError`). All of this is checked before the first read.
- Inputs are never changed. `MoveResult` and `MoveFault` hold read-only copies.
- `parking` is passed to `check_state` unchanged (5b D8).
- Drill clocks start half a frame period off the grid (step 07 re-review, MINOR 3).

## 4. Steps (10-25 min Each)

**Part A, the run log (Claude, then you, then Gemini).**
1. **Rows and constant** (Claude, D2, about 10 min): `RUNLOG_COMMIT_PERIOD_S` in `constants.py`; the two rows in `limits.py` (`_SCALAR_ROWS`, `_POSITIVE_FIELDS`, the contradiction); `tests/test_limits.py` (72 → 74, two keys) and `tests/test_constants.py` (the list).
2. **`RunLog`** (Claude, D1-D3, about 45 min): schema, provenance, queue, writer thread, warnings on change, health, close.
   - Builder sanity run (not a test), with a scratch CSV holding the two rows: log one simulated minute (3,000 readings and commands, a 76 °C warning for 200 cycles, a fault event), then close. Read the file back with `sqlite3` in a separate process and check every row, the two warning events, NaN read back from NULL, and the provenance hashes against `hashlib`.
   - Stop before committing.
3. **The CSV rows and the commit** (you, about 10 min): add the two rows with your values, each with `source`, `verified_by` and `date`. Then run `pytest -q -m "not slow and not hardware"` and commit Claude's files and the rows together with `$env:ALLOW_KNOWN_ANSWERS = "1"`, then `Remove-Item Env:ALLOW_KNOWN_ANSWERS`.
4. **Tests of Part A** (Gemini, about 50 min), new `tests/test_runlog.py`, all in temporary directories:
   - **Round trip:** each reading and command reads back equal (float64 exactly, integers as written); NaN comes back from NULL; infinity is stored as itself; cycles count up from 1; commands carry the current cycle.
   - **Provenance:** the `run` row's three SHA-256 values equal `hashlib.sha256` of the files; `limits_csv` equals the file's text; `git_commit` equals `git rev-parse HEAD`; `versions` is valid JSON with the six names.
   - **Refusals:** an existing run directory raises `RunLogError`, and so does a limits file changed after `load_limits()` (copy the CSV to `tmp_path`, load it, then append a space).
   - **Warnings on change:** a warning returned for 200 cycles gives exactly one `warning_start` and one `warning_end` with `cycles` 200. Two joints' warnings are kept apart. A bad-frame warning lasting one cycle gives one start and one end. `close` ends the open warnings.
   - **Health:**
     - a writer whose insert raises (monkeypatch the module function the writer calls) makes the next `check_healthy()` and `close()` raise `RunLogError`;
     - with a fake clock and a `commit_period_s` longer than the lag limit, a row older than `runlog_writer_lag_max_s` makes `check_healthy()` raise, and one exactly at the limit does not;
     - a stopped writer thread is reported.
   - **Durability:** while the log is open, after one commit period of the fake clock and a short wait, a second `sqlite3` connection reads the committed rows (WAL).
   - **`test_limits.py`:** both rows load as floats. These are refused: 0, a negative value, a wrong unit, and a `runlog,writer_lag_max` equal to `RUNLOG_COMMIT_PERIOD_S`.

**Part B, `move_joints` (Claude, then Gemini).**
5. **`move_joints`** (Claude, D4-D6, about 50 min): `commands.py`; the documents (Inc 8a card, question 11, D11's replay line).
   - Builder sanity run (not a test): 20 seeded moves on `SimArm` from park, with the drill clock half a frame period off the grid. Every move returns, and the command log equals the planned waypoints, each with the gravity feed-forward at its own q, followed by q_goal. Then each fault of step 6 gives the class D6 predicts.
6. **Tests of Part B** (Gemini, about 60 min), new `tests/test_commands.py`, with `SimArm`, `ManualClock` and a `RunLog` in `tmp_path`. `wait_until` advances the clock to the requested time:
   - **Success:** the commands equal the planned (q, dq) and `gravity_torque_nm(q)`, then q_goal with dq 0. Every residual is within `settle_joint_error_max_rad`. `MoveResult.q_held_rad` equals q_goal. The run log holds one reading per cycle and one command per send.
   - **Start from the held target:** with q_held 0.005 rad from the measured pose, the first waypoint is planned from q_held.
   - **`REFUSED`:** an out-of-limit goal, and a goal whose straight path leaves the task-space box, each raise `MoveFault(REFUSED)` with the command log empty and no `stop` call.
   - **Δq = 0:** nothing is sent; `cycles` is 0.
   - **Stale feedback mid-move** (`set_feedback_paused`): `STOP_AND_ALERT`; the last log entry is `stop(HOLD)`; nothing is sent after it.
   - **One implausible frame mid-move** (`inject_implausible`, offset 0.5 rad, count 1): one warning, the move completes, and the tracking error never sees the offset (5b note).
   - **Tracking:** a `SimArm` with a slow lag (a large `time_constant_s`, chosen so the error stays above the limit for at least grace plus two cycles) raises `STOP_AND_ALERT`. One where the error is above the limit for fewer readings than grace does not. Optionally, an exact boundary: a `wait_until` that steps 1/64 s and `tracking_grace_s` replaced by 4/64 s.
   - **Settle timeout:** `set_jammed` on one joint while it is between `settle_joint_error_max_rad` and `tracking_joint_error_max_rad` from q_goal, so that tracking never fires and the joint never settles. This raises `STOP_AND_ALERT` naming `settle_timeout_s`, at the first reading at or after the timeout.
   - **Stop flag:** `stop_requested` true from cycle k raises `STOP_AND_ALERT` "stop requested" at cycle k, then holds.
   - **Run log failure:** a writer that fails mid-move raises `STOP_AND_ALERT` and holds.
   - **Re-check:** `check_waypoint` monkeypatched in `hivelab.commands` to refuse the k-th call after the N pre-move calls raises `STOP_AND_ALERT`, not `REFUSED`, after k − 1 waypoints were sent.
   - **Temperature mid-move:** 90 °C raises `SAFE_PARK`; with `parking=True` the move completes with a warning; 125 °C raises `BACKSTOP`. When the same cycle also has a stop request, the class is the most severe.
   - **Lost bus** (`lose_bus` mid-move): the hold also fails, so `ArmBackendError` propagates.
   - **After a fault:** `MoveFault.history` lets the next `check_state` calls on the held arm pass with no bad frame; the history from before the move gives bad frames there.
   - **Types:** each wrong type and shape of the edge cases above raises before `read_state` is called.

**How we prove it works:** `pytest tests/test_runlog.py tests/test_commands.py tests/test_limits.py tests/test_constants.py -q` passes; `pytest -q -m "not slow and not hardware"` passes with the previous tests plus the new ones (2 skipped as before); `ruff check .` and `ruff format --check .` are clean; pre-commit passes on the staged files.

## 5. Science-Critical
Yes. This is the first code that sends motion commands, and it decides when a move stops, what the motors hold, and what is recorded. A wrong order (sending before checking), a wrong target on a fault, or a lost record would either move the arm unsafely or leave a run that cannot be investigated. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-17, `sci-review` sub-plan mode):

Verified all cited existing limits against `tests/known_answers/robot_limits.csv` (`tracking,joint_error_max` = 0.10 rad, `tracking,grace_s` = 0.10 s, `settle,joint_error_max` = 0.01 rad, `fault,stop_behaviour` = `hold`) and verified the two new CSV rows (`settle,timeout_s` from Q11 R4; `runlog,writer_lag_max` from D12 R8) are explicitly held open for human value selection with transparent, justified recommendations (2.0 s each) and zero invented values. Confirmed `RUNLOG_COMMIT_PERIOD_S = 1.0` belongs in `constants.py` (Bucket 2 design constant approved in D11 R7), SI units appear on every signature and field, fail-closed sequencing holds (pre-move target and full waypoint verification before first send; per-cycle `check_state`, tracking, `run_log.check_healthy`, `stop_requested`, and `check_waypoint`; Layer 1 `arm.stop(limits.fault_stop_behaviour)` on any post-send fault; no silent clamping; NaN round-tripped via SQLite NULL), and splitting into Part A (`RunLog`) + Part B (`move_joints`) keeps each build/test session manageable with clean Claude/Gemini separation.

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 D5 (line 154) | Does not state explicitly whether the tracking grace timer (`now - start >= tracking_grace_s`) is maintained **per joint** or as a single shared timer across all six joints. | A shared timer could chain two separate short excursions on different joints into a false fault and loses per-joint duration attribution; a per-joint timer matches `bad_in_a_row` (5b D4). | State explicitly that the tracking timer is per joint (`start_time_s[k]` per joint, reset when joint `k` returns `<= tracking_joint_error_max_rad`) and that the fault reason names each offending joint, its error, and elapsed duration. |
| MINOR | §3 D4.1, D4.3, D4.5–D4.6 (lines 142–153) | Four small boundary/sequencing details are implicit: (a) whether Step 1 (pre-move read) also calls `run_log.log_warnings`, `run_log.check_healthy`, and `stop_requested`; (b) for `N = 0` (`Δq = 0`), what `MoveResult.settle_time_s` (`0.0`) and `residual_rad` (`last_good_q - q_goal`) are and that settle is skipped; (c) in Step 5, whether `i` is 0-based (`t0 + 0` sends waypoint 1 immediately) or 1-based (`t0 + dt`); (d) in Step 6 (settle), whether the settled check runs *before* sending another `(q_goal, 0, g(q_goal))` (so an already-settled move on the first frame after `q_N` sends `N` commands, not `N + 1`). | Prevents builder/tester mismatch on `MoveResult.cycles`, `settle_time_s`, and pre-move warning/health logging. | Pin each of (a)–(d) in one sentence in D4 before building Part B (recommended: log warnings + check health/stop in Step 1; `settle_time_s = 0.0` on `N = 0`; clarify 0-based vs 1-based `i`; check settled before sending another hold command in Step 6). |
| MINOR | §3 D6 (lines 155–163) | Two Layer 1 fault details are implicit: (a) when `check_state` raises `SafetyViolation` in a cycle (returning no updated history), whether D5 tracking still runs on that cycle using the prior `history.last_good_q_rad` or is skipped while `check_healthy`, `stop_requested`, and `check_waypoint` still run; (b) on `BACKSTOP` (125 °C), `move_joints` calls Layer 1 `arm.stop(limits.fault_stop_behaviour)` and never calls `stop(TORQUE_OFF)` itself. | Prevents ambiguity in `MoveFault.reasons` and documents cleanly why torque-off is left to Layer 2 (`ArmController`, Inc 8b) immediately upon catching `MoveFault(BACKSTOP)`. | State both explicitly in D6 (recommended: skip D5 tracking when `check_state` raised so stale/faulted readings never generate spurious tracking reasons, while still running `check_healthy`, `stop_requested`, and `check_waypoint`; note Layer 2 owns `TORQUE_OFF`). |
| MINOR | §3 D1 (lines 127–133, 136) | `RunLog.__init__` runs `git rev-parse` / `git status` and fails if git cannot run, but does not state `cwd` (repository root via `__file__`, as in `LIMITS_PATH`, not `runs_dir` or `Path.cwd()`); and `log_warnings` extracts the first token as `joint` without stating it becomes `None` if that token is not in `JOINT_NAMES`. | Tests run `RunLog` in `tmp_path` (outside git), and free-text warnings without a joint prefix should not put an arbitrary word in `events.joint`. | Run `git` with `cwd` set to the repo root (`Path(__file__).resolve().parents[2]`), and set `events.joint = first_token if first_token in JOINT_NAMES else None`. |
| MINOR | §4.6 (line 205) | The optional tracking-boundary test suggests `dataclasses.replace(load_limits(), tracking_grace_s=4/64)`, while `RunLog.__init__` (D1) hashes `limits.path` on disk — so `run.limits_csv` would record the unmodified CSV while `move_joints` runs with the replaced grace window. | Harmless in a unit test if intentional, but worth noting so tests never confuse a `dataclasses.replace` limit object with a provenance-matched CSV run. | Note in Step 6 that provenance-verified tests load from a matching CSV, while unit drills with `dataclasses.replace` only test `move_joints` control logic. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 5 MINOR — scientifically sound, fail-closed, zero invented limits; ready for human decisions on `settle,timeout_s`, `runlog,writer_lag_max`, D6 per-cycle re-check class, and D8 disk-free floor, then approval.)*

## 6. Risks
- **Silent wrong answers:**
  - tracking measured from `state.q_rad` instead of the last good angle;
  - the plan started from the measured pose instead of the held target;
  - the feed-forward computed at the measured q instead of the commanded q;
  - a timing schedule that drifts;
  - a NaN stored as NULL and read back as 0.

  Each has its own test in steps 4 and 6.
- **The writer thread on Windows** can be delayed by the operating system, for example by an antivirus scan of the file. Then `runlog,writer_lag_max` stops correct runs. The worst commit measured was 35 ms against a 2 s limit. To measure on the Ubuntu control host before Inc 10 (D11 planned this for Inc 8a, but that host is not set up yet).
- **Timing is simulated:** `ManualClock` makes every cycle exactly on time. On hardware (Inc 12), late cycles slow the arm down and are counted. Nothing yet stops on a loop that is late every cycle, beyond the feedback-age check.
- **A held arm is not watched by `move_joints` once it raises:** watching it is the session's job (8b). Until 8b exists, nothing runs on hardware.
- **Stop conditions:** a test needs a value that is not in the CSV; a `SimArm` injector cannot produce a case of D4-D6.

## 7. Questions for Claude

## Review notes

- **R1 (2026-12-17 — `settle,timeout_s`):** Approved **2.0 s** (provisional, unit `s`, re-checked at Inc 13; added in Step A3 CSV edit). *Applied: your row in `9d6085e`; `move_joints` reads it (`5bb19ef`).*
- **R2 (2026-12-17 — `runlog,writer_lag_max`):** Approved **2.0 s** (provisional, unit `s`, strictly above `RUNLOG_COMMIT_PERIOD_S = 1.0 s`, re-measured on Ubuntu; added in Step A3 CSV edit). *Applied: your row in `9d6085e`; `RunLog.check_healthy` reads it.*
- **R3 (2026-12-17 — D6):** Confirmed — a waypoint that fails the mid-move per-cycle `check_waypoint` re-check raises **`STOP_AND_ALERT`** (hold last commanded target and alert), not `REFUSED`. *Applied: built in `5bb19ef`, tested in `82598d1`.*
- **R4 (2026-12-17 — D7):** Approved — move `hivelab replay <run>` from Inc 8a to **Inc 8b** (where startup consensus readings are recorded). *Applied: `05b-check-state.md` D11 updated (`5bb19ef`); the Inc 8b sub-plan, `./08b-arm-controller.md` D11 and D12, records what a replay needs and asks you whether to build the replay there or in its own later step.*
- **R5 (2026-12-17 — D8):** **Alternative chosen (floor + planned duration, for Inc 8b):** the session asks for planned hours and checks `5 GB + 85 MB × hours` free on disk before `enable()` (not the 5 GB floor alone). *Applied: `./08b-arm-controller.md` D11 (checked once, when the session starts, before any enable).*
- **R6 (2026-12-17 — Approval):** Approved D1–D8 (with the chosen CSV values and D8 floor + planned duration) and all five `sci-review` pre-check minor notes (`08377f4`); ready for Claude to build Part A (stopping before Step A3 CSV commit) and then Part B once Step 5c is `DONE`. *Applied: built as Parts A and B (`9d6085e`, `5bb19ef`).*
