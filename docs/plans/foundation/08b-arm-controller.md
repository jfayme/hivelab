# Step 8b: the `ArmController` session

- **Master plan:** `../foundation.md` (Inc 8b; Gate 1 decision H1; section 6, "Fault response, two layers"). The free-disk check is 05b D12 (R8) with 08a D8 (R5). The replay is 05b D11 with 08a D7 (R4).
- **Progress and approval:** `./progress.md`
- **Estimated session:** build about 75 min (Claude), your CSV edit about 10 min, tests about 90 min (Gemini). That is about twice the session size, like each part of 8a. It stays one build because the states cannot be tested without the fault handling. If you keep the replay in this step (D12), it becomes a Part B with its own build and tests.

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **CSV rows and commit:** you (step 4) · **Tests:** `Gemini` (Hydrogen at High) · **sci-review:** `Gemini` (Neon at High)
- **Branch:** `sci-foundation` (the plan's only branch). Not pushed before Inc 9 (your decision, 2026-12-18).
- **Prerequisite:** Inc 8a `DONE`, with its follow-up (`6d24728`, `cbb9d2c`).
- **Read first:**
  - this file and `./progress.md`, in particular the Inc 7 notes for 8b (a `TORQUE_OFF` whose clock fails) and the Inc 8a build record (the GIL note, the five build choices);
  - in `../foundation.md`: section 6 (fault response, park in M1, remaining risk) and the Inc 8b card;
  - `./08a-move-joints.md` D4-D8, and `./05b-check-state.md` D9, D11 and D12;
  - the code: `src/hivelab/commands.py`, `runlog.py`, `safety/feedback.py`, `gate.py` and `limits.py`, `arm/backend.py` and `sim.py`;
  - `docs/adr/0005-safety-architecture.md` and `docs/adr/0006-low-level-control-and-stop-behaviour.md`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/08b-arm-controller.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/08b-arm-controller.md following plan-roadmap Mode 4. Stop before committing (step 4).`
  3. You: the two CSV rows and the commit (step 4).
  4. To Gemini (Hydrogen at High): `Test docs/plans/foundation/08b-arm-controller.md following plan-roadmap Mode 4 (tests).`
  5. To Gemini (Neon at High): `Run sci-review on step 08b of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Build the Layer 2 supervisor of section 6: one session that owns enable and torque off, runs every move, watches every hold, and decides what happens after each fault class. While the torque is on, the arm is never left unwatched by the process. This completes the offline safety path for Gate 2. Inc 12's command line runs it.

## 2. Known Answers Needed
- **Builds on:**
  - `move_joints`, `MoveResult`, `MoveFault` and `_Move` (8a);
  - `RunLog` and `RunLogError` (8a);
  - `check_state`, `start_feedback` and `FeedbackHistory` (5b, 5c);
  - `check_target` and `SafetyViolation` (5a);
  - `gravity_torque_nm` (2);
  - `ArmBackend`, `ArmBackendError`, `StopBehaviour`, `FaultClass` and `checked_joint_array` (3, 7);
  - `SimArm` and `ManualClock` (7);
  - `CONTROL_PERIOD_S`, `N_JOINTS` and `JOINT_NAMES` (`constants.py`).
- **Existing rows used:**
  - `motor,temperature_park_and_cool` (90 °C), `motor,temperature_final` (125 °C) and `motor,temperature_resume` (60 °C);
  - `park_pose,*`, `settle,joint_error_max`, `feedback,startup_readings_min` and `fault,stop_behaviour`;
  - every row the gate, the planner and `move_joints` read.

  All values come from `load_limits()`; no test writes a limit as a literal.
- **New rows, written by you (step 4).** Both values are already yours; only the rows are new.
  - `session,hold_alert`, unit `s`, value 60. Source: section 6, Layer 2, item 1, your Gate 1 decision: "Holding for more than 60 s raises an alert only". Field `session_hold_alert_s`.
  - `runlog,disk_free_min`, unit `GB` (10⁹ bytes), value 5. Source: 05b R8, "at least 5 GB free on disk". Field `runlog_disk_free_min_gb`.
  - In the same edit, add the final newline the file lacks (5b MINOR 5, 5c MINOR 2).
- **New constant (Claude):** `RUNLOG_BYTES_PER_S = 85e6 / 3600` in `constants.py`.
  - The value is 85 MB per hour: the measured size of Option A in `notebooks/runlog-format-2026-12-17/README.md`, and the rate in your R5 formula.
  - It is a fixed property of the run log's format, not a safety limit, so it lives with the code (bucket 2).
  - The build measures it again on the built `RunLog`. If the log grows faster, the build stops and reports.

## 3. Design Decisions and Scope

**Files.**
- New `src/hivelab/supervisor.py`: `SessionState`, the six requests, `Operator`, `SessionError` and `ArmController`. About 500 lines, of which about 250 are logic.
- `src/hivelab/commands.py`: `hold_joints` (D3); the `move_start` event names `parking` (D11). About 50 lines.
- `src/hivelab/runlog.py`: one new event kind, `request` (D10).
- `src/hivelab/constants.py`: `RUNLOG_BYTES_PER_S`.
- `src/hivelab/safety/limits.py`: the two rows and their fields, both strictly positive.
- Tests changed by Claude so that your commit is green (as in 8a step A1):
  - `tests/test_limits.py`: 74 → 76 rows and the two keys;
  - `tests/test_constants.py`: the name added to the list (ten → eleven).
- Documents, updated from your answers:
  - `../foundation.md`: the Inc 8b card as built; section 6 (the park check and item 5, D5); the Gate 2 wording (D5); the counts 74 → 76 in section 6;
  - ADR-0005 (count, 41-point wording) and ADR-0006 (41-point wording, item 5);
  - the comment on `FaultClass.BACKSTOP` in `backend.py`, if you choose D5 (ii)(b).

**Signatures.**

```python
class SessionState(Enum):
    IDLE = "idle"  # torque off; waits for Enable or End
    MOVING = "moving"  # move_joints is running
    HOLDING = "holding"  # enabled; the held target is sent and every reading judged at 50 Hz
    LATCHED = "latched"  # torque off after SAFE_PARK or BACKSTOP; only ClearLatch leaves it


# What you ask for, through the operator. MoveTo keeps a read-only copy of its goal.
@dataclass(frozen=True)
class Enable: ...


@dataclass(frozen=True, eq=False)
class MoveTo:
    q_goal_rad: np.ndarray  # (6,), finite; checked when the request is made


@dataclass(frozen=True)
class TorqueOff: ...


@dataclass(frozen=True)
class Acknowledge: ...  # you have seen the alert (D4)


@dataclass(frozen=True)
class ClearLatch: ...  # your confirmation that the latch may clear (D7)


@dataclass(frozen=True)
class End: ...


Request = Enable | MoveTo | TorqueOff | Acknowledge | ClearLatch | End


class Operator(Protocol):
    """You, through a console (Inc 12) or a test script."""

    def poll(self) -> Request | None: ...  # never blocks; called once per cycle
    def alert(self, message: str) -> None: ...  # never blocks


class SessionError(RuntimeError):
    """The session cannot start: too little free disk, or not on the main thread."""


class ArmController:
    def __init__(
        self,
        arm: ArmBackend,
        *,
        limits: RobotLimits,
        run_log: RunLog,
        clock: Callable[[], float],  # host monotonic time, s
        wait_until: Callable[[float], None],  # returns at or after the given time; sleeps
        operator: Operator,
        planned_duration_s: float,  # how long you plan to run, for the disk check (D11)
    ) -> None: ...

    @property
    def state(self) -> SessionState: ...

    def run(self) -> SessionState: ...  # from IDLE to an accepted End; returns IDLE or LATCHED


# In commands.py (D3).
def hold_joints(
    arm: ArmBackend,
    *,
    q_held_rad: np.ndarray,
    history: FeedbackHistory,
    limits: RobotLimits,
    run_log: RunLog,
    clock: Callable[[], float],
    wait_until: Callable[[float], None],
    stop_requested: Callable[[], bool],
    until: Callable[[], bool],  # called after each cycle's send; True ends the hold
    alerted: bool = False,  # True: only BACKSTOP raises (D3)
) -> FeedbackHistory: ...
```

**Decisions (for your approval; D4, D5, D7 and D12 each ask you to choose).**

- **D1. One loop owns the arm while the torque is on.** `run()` starts in IDLE and returns only when you end the session.
  - It calls the operator's `poll()` once per cycle whenever it can act on a request: in IDLE and LATCHED, and in HOLDING between moves.
  - While HOLDING, every cycle sends the held target and judges a fresh reading (D3), also while it waits for you. So a hold is never unwatched while the process runs (section 6, item 1).
  - Rejected: separate methods (`enable()`, `move_to()`, `close()`) that the caller strings together. The hold would then go unwatched whenever the caller does something else, such as waiting for your typed answer in Inc 12.
- **D2. The states and the requests.** These are the four states of H1. "An alert is pending" (D4) is a flag of HOLDING, not a fifth state.

  | Request | IDLE | HOLDING | HOLDING, alert pending | LATCHED |
  |---|---|---|---|---|
  | `Enable` | enable (D6) → HOLDING | refused | refused | refused: ClearLatch first |
  | `MoveTo` | refused | move → HOLDING; a fault goes to D4 | refused: Acknowledge first | refused |
  | `TorqueOff` | refused | torque off → IDLE | torque off → IDLE | refused |
  | `Acknowledge` | refused | refused | the alert clears | refused |
  | `ClearLatch` | refused | refused | refused | D7 → IDLE |
  | `End` | the session ends | at park: torque off, the session ends; elsewhere refused | as in HOLDING | the session ends |

  - A refused request changes nothing. The session alerts you with the reason and logs it (D10).
  - "At park" means every joint of the held target within `settle_joint_error_max_rad` of `park_pose_rad`. So after an enable at the folded rest pose, End turns the torque off directly.
  - Elsewhere, End is refused with "MoveTo the park pose, or TorqueOff". This is item 8 of section 6.
- **D3. A hold is `hold_joints`, in `commands.py`, built on 8a's `_Move`.** Each cycle runs on a fixed schedule from the hold's start, with overruns counted as in a move:
  - judge the reading as a settle cycle does: `check_state` (with `parking=False`), tracking against the held target (with per-joint grace timers), the run log's health and the stop flag; there is no waypoint to re-check;
  - send `(q_held, 0, gravity_torque_nm(q_held))` and log it;
  - call `until()`.

  A fault gets Layer 1 exactly as in `move_joints`: `stop(HOLD)`, then a `fault` event, then a `MoveFault`.

  With `alerted=True`, a cycle's faults other than `BACKSTOP` are not raised, and the hold keeps sending. You have already been alerted, and the hold keeps watching the temperature. Every reading is still logged.

  Rejected:
  - A second copy of the per-cycle checks in `supervisor.py`: two copies would drift apart.
  - Calling `stop(HOLD)` once and then only reading. On hardware, the feedback would then rest on active report alone, whose period on J2 and J3 is still unknown (section 6, open items). Section 6 item 1 keeps sending.
- **D4. What the session does with each class (Layer 2).**
  - `REFUSED` (a `MoveTo` refused before anything was sent): the session alerts you with every reason and stays HOLDING. The next request is accepted (item 2).
  - `STOP_AND_ALERT`: the move or the hold has already held (Layer 1). The session keeps holding `MoveFault.q_held_rad` with `MoveFault.history`, sets "alert pending" and alerts you with every reason. It never moves by itself (item 4).
  - `SAFE_PARK`: D5.
  - `BACKSTOP`: `stop(TORQUE_OFF)`, then LATCHED, then an alert (item 5).
  - **Acknowledgment (for your decision).**
    - While an alert is pending, the session refuses `MoveTo` and accepts only `Acknowledge`, `TorqueOff` and `End`.
    - Why: "never move automatically" must hold whatever the operator is. A script, such as Inc 13's 10 cycles of park → A → park, would otherwise send its next `MoveTo` straight after a fault. `Acknowledge` is your keypress.
    - If the fault persists, the next normal hold cycle raises it again and alerts you again. So acknowledging never hides a fault.
    - Alternative: no flag, and the operator's docstring says that a script stops at its first alert. Rejected because nothing would enforce it.
- **D5. The safe park (two points for your decision).**
  - **Flow:** the session moves to `park_pose_rad` with `move_joints(..., parking=True)`, from the held target and with the latest history.
    - If the move completes: torque off, LATCHED, and an alert.
    - If the path is refused before anything is sent: the session holds and alerts you, with an alert pending. The alerted hold does not raise `SAFE_PARK` again, so the session does not retry the park every cycle. After your Acknowledge, the next reading at or above 90 °C tries the park once more.
    - If `BACKSTOP` occurs during the park: torque off, LATCHED.
  - **(i) The path check.** Claude recommends replacing section 6's 41-point check with the park move's own check before it sends.
    - `move_joints` already refuses a path, before sending anything, if any of its waypoints fails `check_waypoint`.
    - Those waypoints lie on the same straight joint-space line. They are at most 0.007 rad apart on each joint (0.35 rad/s × 20 ms). 41 points are Δq/40 apart, for example 0.05 rad on a 2 rad path.
    - A separate 41-point check would repeat that check, and it would be coarser on every path longer than 0.28 rad.
    - This changes the wording of section 6, Gate 2 and ADR-0006, not the limits.
  - **(ii) A `STOP_AND_ALERT` during the park** (a stop request, stale feedback, tracking):
    - (a) Section 6 item 5 as written: "a failed safe park" means torque off, then LATCHED.
    - (b) Claude's recommendation: hold and alert, as for any `STOP_AND_ALERT`; only `BACKSTOP` turns the torque off.

    The case for (b):
    - Under (a), a Ctrl-C or one stale reading during the park would drop joints 2-3 from the middle of the path. That drop was accepted for the backstop only.
    - A motor heats from 90 to 125 °C over minutes, not cycles. The alerted hold keeps judging its temperature, so the backstop still cuts the torque at 125 °C.
    - You are present for every M1 session.

    The case for (a):
    - If the park failed because the feedback is stale, no fresh frame shows the temperature. Under (b) a hot motor then holds unwatched until you act, with only the motor's own 145 °C cut-out behind it.

    Under (b), "failed safe park" in item 5 comes to mean a park ended by `BACKSTOP`.
- **D6. Enable** (from IDLE only). Nothing is sent before every check below has passed:
  1. Read `feedback_startup_readings_min` readings, one per control period on the session's schedule, and log each one.
  2. Run `start_feedback` over them. A `SafetyViolation` refuses the enable: the torque stays off, and the fault is logged and alerted with every reason.
  3. Check that every motor's latest temperature is at or below `motor_temperature_resume_c` (D7).
  4. Run `check_target` on the consensus angles, including the gravity feed-forward caps at that pose. A refusal refuses the enable: the Inc 11 card refuses an enable at a measured q outside the limits.
  5. Call `enable(gravity_torque_nm(q))` and log the command. The held target is the consensus angles. An `ArmBackendError` from `enable` refuses the enable and alerts you. The contract leaves no motor enabled then, so the session stays IDLE and goes on.

  Further details:
  - A repeated frame among the startup readings fails the consensus and refuses the enable. This fails closed, and you retry. Rejected: reading until enough distinct frames arrive, which needs its own timeout and repeats `start_feedback`'s counting. Inc 10 and Inc 13 check how often this refuses on hardware.
  - `enable()` holds the backend's latest frame, which may be newer than the last consensus reading. At rest the two differ by sensor noise (one status-frame step is 3.8e-4 rad).
- **D7. The latch (for your decision).** `ClearLatch` (LATCHED only) runs steps 1-3 of D6: a fresh consensus, and every motor at or below 60 °C, inclusive.
  - If both pass, the session goes to IDLE; you then Enable as usual.
  - Otherwise it stays LATCHED and alerts you with every reason.

  The latch lives in the session object, so a new process would start IDLE. Options:
  - (a) **Claude's recommendation:** step 3 runs at every Enable, in every process. A restart then cannot skip the cooling, with no file to keep. Every latch here is thermal: `SAFE_PARK` at 90 °C, `BACKSTOP` at 125 °C, or a failed park at 90 °C or more. The physical E-stop is outside the software. The cost: after ordinary work with a motor at 61-74 °C, the next Enable waits until it cools.
  - (b) The latch only in memory, as written; across restarts, you are the latch.
  - (c) A latch file in the runs directory, removed only by `ClearLatch`.
- **D8. The hold watchdog.** While HOLDING, the session alerts you each time the hold has lasted another `session_hold_alert_s` (60 s, inclusive): "holding for 60.0 s at …; nothing moves". It also logs a `state` event.
  - Nothing moves on a timer (item 1).
  - The alert repeats every 60 s rather than once, so a missed alert comes back.
  - The hold's timer restarts when a move ends or a fault has been handled.
- **D9. Signals.** `run()` installs handlers for SIGINT, SIGTERM, and SIGHUP where it exists (Windows has none). Each handler only sets the session's stop flag; nothing is sent from a handler (item 6).
  - The original handlers are restored in a `finally` block, whether `run()` returns or raises.
  - Python lets only the main thread install handlers, so `run()` refuses on any other thread (`SessionError`) rather than run without its Ctrl-C path.
  - Checked on this laptop: `signal.raise_signal(SIGINT)` runs a Python handler on Windows, so tests can raise it.

  What the flag does, by state:
  - MOVING or HOLDING: `STOP_AND_ALERT` "stop requested". The arm holds and an alert is pending, and you choose: TorqueOff, or Acknowledge then `MoveTo` park, then End.
  - HOLDING with an alert pending: an alert again.
  - IDLE or LATCHED: the same as End.

  The flag is cleared once the session has acted on it. `KeyboardInterrupt` is never raised inside `run()`.
- **D10. Ending a session, and requests in the log.**
  - End behaves as in D2. A session that ends while LATCHED leaves the motors off; D7 covers the next start.
  - Every request the session receives is logged under a new event kind, `request`, as accepted or refused with the reason. The run log then shows what you asked for and when.
  - Every state change is a `state` event, such as "HOLDING -> MOVING".
- **D11. Free disk, and what the log records for a replay.**
  - Before anything else, `run()` checks the free space on the run log's disk. It needs `runlog_disk_free_min_gb` × 10⁹ + `RUNLOG_BYTES_PER_S` × `planned_duration_s` bytes, inclusive (your R5 formula). Otherwise it raises `SessionError` naming both numbers, before any reading.
  - The check is made once, at the start, because one session may enable several times. A disk that fills later is caught by the writer (08a D2).
  - For a replay (D12), the log records three more things: the `state` event of each enable names the cycles of its startup readings; `move_start` names `parking`; an alerted hold is logged as such. Together with 8a's readings, commands and limits text, a replay can then rebuild every `check_state` decision of the run.
- **D12. The replay (for your decision).**
  - (a) **Claude's recommendation:** its own sub-plan, after Inc 9 and before the Inc 13 bring-up, when the first powered runs exist to replay.
    - Nothing is lost by waiting: 8a records every reading, command and the limits text, and D11 adds what is needed to split a run into its histories.
    - The replay needs its own design: splitting a run, and recovering the warnings of a raising call (05b D7a).
    - This step is already a full build.
  - (b) Keep it in 8b, as Part B after Part A's tests, as R4 placed it.

**Out of scope:**
- the command line, the console operator and a sleeping `wait_until` (Inc 12);
- the motorbridge backend (Inc 10, 11);
- the post-IK park route;
- watching a hold after the process dies (section 6, remaining risk);
- the replay, unless you choose D12 (b).

**Edge cases and fail-closed rules.**
- `__init__` checks every argument before anything else: types, and `planned_duration_s` finite and positive. `MoveTo` checks its goal when it is made: shape (6,) and finite.
- `run()` refuses on a thread other than the main one, and when called on a session that has already run. Both raise `SessionError` before anything is read or installed.
- An `ArmBackendError` outside `enable`:
  - the session alerts "the session cannot reach the arm: use the E-stop", logs a `fault` event, and re-raises;
  - this includes a hold that `stop(HOLD)` cannot keep (08a D6) and a failed `stop(TORQUE_OFF)`.
- Any other exception propagates unchanged. The `finally` restores the signal handlers and logs the end. It never touches the arm: torque off would drop it, and the motors already hold.
- `poll()` must not block. A blocking poll stalls the hold, and the next reading is then stale (`STOP_AND_ALERT`). In Inc 12, the console reads your input on its own thread and passes requests over a queue. Only the session's thread calls the arm.
- Drill clocks start half a frame period off the grid (step 07 re-review, MINOR 3).
- A `TORQUE_OFF` whose clock fails cuts the torque but raises, and is missing from `SimArm.command_log` (step 07, MINOR 1). A drill of it checks `is_enabled`, not the log.

## 4. Steps (10-25 min Each)
1. **Rows and constant** (Claude, about 10 min).
   - `limits.py`: `("session", "hold_alert"): ("session_hold_alert_s", "s")` and `("runlog", "disk_free_min"): ("runlog_disk_free_min_gb", "GB")`, both in `_POSITIVE_FIELDS`.
   - `constants.py`: `RUNLOG_BYTES_PER_S`, with its source.
   - `tests/test_limits.py` (74 → 76, the two keys) and `tests/test_constants.py` (the list).
2. **`hold_joints` and the log** (Claude, D3, D10, D11, about 15 min).
   - `_Move.alerted`, and `hold_joints`.
   - `move_start` names `parking`.
   - The event kind `request` in `runlog.py`.
3. **`supervisor.py`** (Claude, D1-D11, about 50 min), and the documents from your answers.
   - Builder sanity run (not a test), on `SimArm` with a scripted operator. The drill clock starts half a period off the grid, and `RunLog` uses a clock that never moves:
     - Enable → `MoveTo` A → `MoveTo` park → End returns IDLE. The command log holds `enable`, the two moves, hold commands at each held target, and `stop_torque_off`.
     - Each drill of step 5 gives the state, the commands and the alerts that D2-D9 predict.
     - Ten simulated minutes of holding: the file's growth stays below `RUNLOG_BYTES_PER_S`. If it does not, stop and report.
   - Stop before committing.
4. **The CSV rows and the commit** (you, about 10 min).
   - Add the two rows, each with `source`, `verified_by` and `date`, plus the final newline.
   - Run `pytest -q -m "not slow and not hardware"`.
   - Commit Claude's files and the rows together with `$env:ALLOW_KNOWN_ANSWERS = "1"`, then `Remove-Item Env:ALLOW_KNOWN_ANSWERS`.
5. **Tests** (Gemini, about 90 min). Write the new `tests/test_supervisor.py` with:
   - `SimArm`, and a `ManualClock` half a period off the grid;
   - `RunLog(..., clock=lambda: 0.0)` in `tmp_path` (the 8a GIL note), and limits from `load_limits()`;
   - a scripted operator, written in the test file, that returns its requests in order, each once a condition holds (a clock time, a state), and records every alert;
   - a `wait_until` that advances the clock and can run a hook at a given wait (to inject a fault or raise SIGINT).

   The tests:
   - **Session from start to end:** Enable → `MoveTo` A → `MoveTo` park → End returns IDLE. The states follow the D2 table, every hold command equals the held target with gravity at it, the run log holds the `state` and `request` events, and the original signal handlers are back.
   - **`REFUSED`:** an out-of-limit `MoveTo` alerts with its reasons. The state stays HOLDING, no command changes the target, and the next `MoveTo` is accepted.
   - **`STOP_AND_ALERT` never moves:** stale feedback mid-move (`set_feedback_paused`). Every later command equals `MoveFault.q_held_rad`. A scripted `MoveTo` before `Acknowledge` is refused. After the feedback returns and you Acknowledge, it is accepted (if you choose D4 as proposed).
   - **`SAFE_PARK`, clear path:** 90 °C mid-move gives a park move (`move_start` names `parking True`), then `stop_torque_off`, then LATCHED.
   - **`SAFE_PARK`, blocked path:**
     - Find with a seeded search a pose C, reached from park through a pose B, whose straight path back to park fails `check_waypoint`.
     - At 90 °C: an alert and a hold, with no torque off and no second park attempt before `Acknowledge`.
     - Then 125 °C: torque off, then LATCHED.
   - **A fault during the park:** as you choose in D5 (ii).
   - **`BACKSTOP`:** 125 °C mid-move, and again mid-hold, gives torque off, then LATCHED.
   - **Ctrl-C** (`signal.raise_signal(signal.SIGINT)` from the `wait_until` hook):
     - mid-move, the arm holds the last commanded target, with an alert and no `KeyboardInterrupt`;
     - in IDLE, it ends `run()`;
     - the handlers are restored after `run()` returns and after it raises (`signal.getsignal`).
   - **Latch:**
     - `ClearLatch` with a motor at 60.1 °C is refused, and at exactly 60.0 °C accepted;
     - `Enable` in LATCHED is refused; End returns LATCHED;
     - under D7 (a), a new `ArmController` on the same arm with a motor at 61 °C refuses `Enable`.
   - **Watchdog:** an alert at exactly `session_hold_alert_s` and another at twice that; every command in between equals the held target.
   - **Enable refused:**
     - an implausible startup reading, a motor at 61 °C, a start pose outside a joint range (`SimArm(q_rad=…)`), and `refuse_next_enable`;
     - each leaves the state IDLE with an alert;
     - only `refuse_next_enable` reaches the backend: the other three log no `enable` command (step 07 note).
   - **Disk:** replace `shutil.disk_usage` in `hivelab.supervisor`. Exactly the requirement passes; one byte less raises `SessionError` before `read_state` is called.
   - **End and TorqueOff:** End at park turns the torque off. End elsewhere is refused, and the hold goes on. `TorqueOff` gives IDLE, from a plain hold and from an alerted hold.
   - **Every refused cell of the D2 table** (parametrized) changes nothing and alerts.
   - **Lost bus mid-hold:** `ArmBackendError` propagates, an alert names the E-stop, and the handlers are restored.
   - **Wrong thread and wrong arguments:**
     - `run()` on a `threading.Thread` raises `SessionError`;
     - a second `run()` raises;
     - malformed arguments and `MoveTo` goals raise.

   Additions to the other test files:
   - **`tests/test_commands.py`, `hold_joints`:**
     - every cycle sends `(q_held, 0, gravity_torque_nm(q_held))`, and `until` ends the hold;
     - stale feedback raises `STOP_AND_ALERT` after `stop(HOLD)`;
     - with `alerted=True`, stale feedback raises nothing, the sends continue, and 125 °C raises `BACKSTOP`;
     - `move_start` names `parking`.
   - **`tests/test_runlog.py`:**
     - the `request` kind;
     - the size: logging 6,000 cycles adds at most 60 s × `RUNLOG_BYTES_PER_S` more than logging 3,000 (the difference removes the fixed part).
   - **`tests/test_limits.py`:** both rows load as floats; 0, a negative value and a wrong unit are refused.

**How we prove it works:**
- `pytest tests/test_supervisor.py tests/test_commands.py tests/test_runlog.py tests/test_limits.py tests/test_constants.py -q` passes;
- `pytest -q -m "not slow and not hardware"` passes, with the previous tests plus the new ones (2 skipped, as before);
- `ruff check .` and `ruff format --check .` are clean;
- pre-commit passes on the staged files.

## 5. Science-Critical
Yes. This code decides what the arm does after every fault: whether it holds, parks or loses torque. It also decides when the torque comes on, and whether a hot motor may run again. A wrong decision either moves the arm when it should not, or drops it.

Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-18, `sci-review` sub-plan mode):

Verified all cited existing limits against `tests/known_answers/robot_limits.csv` (`motor,temperature_park_and_cool` = 90 °C, `motor,temperature_final` = 125 °C, `motor,temperature_resume` = 60 °C, `park_pose,*` = 0 rad, `settle,joint_error_max` = 0.01 rad, `feedback,startup_readings_min` = 3 count, `fault,stop_behaviour` = `hold`), verified both new CSV rows carry already-approved human values (`session,hold_alert` = 60 s from `foundation.md` §6 Layer 2 item 1; `runlog,disk_free_min` = 5 GB from 05b R8 / 08a R5) with zero invented values, and verified `RUNLOG_BYTES_PER_S = 85e6 / 3600` (Bucket 2 format constant) against `notebooks/runlog-format-2026-12-17/bench_sqlite_vs_parquet.py` (`84.5 MB/h` measured in decimal `size / 1e6`, re-verified during build and tests). Confirmed SI units on every signature and field, fail-closed single-loop ownership (`ArmController.run()`), signal-flag-only handling, and full Gemini test coverage planned in step 5. Scope (~500 lines `supervisor.py` + ~50 lines `commands.py`) is larger than one standard session, transparently justified by state/fault coupling (and recommending D12(a) to keep replay separate). Five minor build notes to apply during implementation:

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 D3, D9 & Edge cases (lines 180, 247, 276) | D3 says `hold_joints(..., alerted=True)` does not raise faults other than `BACKSTOP`, but in `commands.py` `ArmBackendError` from `read_state` is wrapped as `STOP_AND_ALERT`, and D9 requires Ctrl-C during an alerted hold to re-alert and clear the stop flag. | Taken literally, `alerted=True` could swallow a lost CAN bus during an alerted hold (breaking Edge cases) or leave the stop flag stuck `True` until `Acknowledge` (causing a false fault later). | State in D3 that `alerted=True` never suppresses `ArmBackendError` (from `read_state` or `command_position`), and that `until()` also exits (or notifies `ArmController`) when the stop flag is set so D9 re-alerts and clears the flag. Also add a test for `lose_bus()` and Ctrl-C during an alerted hold. |
| MINOR | §3 D3 & D8 (lines 148, 173–176, 236–239) | If `ArmController` exits and re-enters `hold_joints` on each 60 s watchdog tick or each refused request during `HOLDING`, a new `_Move` instance resets `tracking_since_s` and `t0_s`. | A repeated refused request (e.g., from a buggy script) could keep resetting the per-joint tracking grace timers so a tracking fault never fires; and it is unstated whether the 60 s watchdog repeats during an alerted hold. | Handle watchdog ticks and refused requests inside the hold's per-cycle callback without exiting `hold_joints` (or preserve `tracking_since_s` and schedule across hold turns), and state explicitly that the 60 s watchdog continues during an alerted hold. |
| MINOR | §3 D2 "At park" (lines 168, 171) | "At park" checks only that `q_held_rad` is within `settle_joint_error_max_rad` of `park_pose_rad`, and `End` in `HOLDING, alert pending` follows the same rule. | If a move *to* park fails with `settle_timeout_s` (e.g., a joint jammed 0.08 rad from park after the last waypoint was sent), `q_held_rad == park_pose_rad` while the arm is not actually folded on its stops; `End` would then cut torque unexpectedly. | Require both `|q_held_rad - park_pose_rad| <= settle_joint_error_max_rad` and `|history.last_good_q_rad - park_pose_rad| <= settle_joint_error_max_rad` with `bad_in_a_row == 0` (still allows direct `End` right after enabling at rest, and forces explicit `TorqueOff` if unsettled). |
| MINOR | §3 D6 Enable (lines 218–227) | D6 does not mention calling `run_log.check_healthy()` before `enable()`, nor calling `run_log.log_warnings(...)` on any warnings `start_feedback` returns (relevant if the human chooses D7(b) or D7(c) and enables at 75–89 °C). | Enabling when the run log writer is already dead or lagged would power the arm unrecorded; skipping `log_warnings` would drop startup thermal warnings from the event log. | Call `run_log.check_healthy()` before `enable()` (refusing enable with an alert on `RunLogError`, staying IDLE) and pass `start_feedback`'s warnings to `run_log.log_warnings`. |
| MINOR | §3 D11 & §4 step 5 (lines 128, 256, 274, 333) | `RUNLOG_BYTES_PER_S = 85e6 / 3600` is a repeating float, so `runlog_disk_free_min_gb * 1e9 + RUNLOG_BYTES_PER_S * planned_duration_s` can be fractional while `shutil.disk_usage(...).free` is an integer byte count; also `planned_duration_s` should explicitly reject `bool`, and the path passed to `shutil.disk_usage` is not named. | Prevents off-by-one ambiguity in the "exact requirement vs one byte less" test and matches project `_checked_time` type checks. | Check `shutil.disk_usage(run_log.path.parent).free >= math.ceil(limits.runlog_disk_free_min_gb * 1e9 + RUNLOG_BYTES_PER_S * planned_duration_s)` and validate `planned_duration_s` rejecting `bool` (`TypeError`) and non-finite / non-positive values (`ValueError`). |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 5 MINOR — scientifically sound, zero invented limits, fail-closed session architecture; ready for human decisions on D4, D5(i), D5(ii), D7, and D12, then approval.)*

## 6. Risks
- **Silent wrong answers:**
  - a move after `STOP_AND_ALERT` without your Acknowledge;
  - a hold that sends a target other than the held one;
  - torque off on a fault other than `BACKSTOP`, so an arm drop you did not ask for;
  - a latch forgotten by a restart (D7);
  - a hold left unwatched while the session waits for you (D1).

  Each has a test in step 5.
- **Startup on hardware:** with reads 20 ms apart and frames 20 ms apart, a read can see the previous frame again, and the enable is then refused (D6). This fails closed. Inc 10 and Inc 13 measure how often it happens.
- **A bug in the operator, or any unexpected exception, ends `run()` with the arm holding and no process watching it.** This is section 6's remaining risk (process death). In M1, you and the E-stop cover it.
- **An alerted hold with stale feedback** sees no fresh temperature (D5 (ii)). Behind it are only you and the motor's 145 °C cut-out.
- **Repeated alerts:** in an alerted hold where every send fails while `stop(HOLD)` still works, the session alerts you every cycle. Only a replaced backend can produce this; it is not handled.
- **`SimArm` has no gravity,** so a torque-off drop is not simulated. The drills check states, commands and alerts only.
- **Stop conditions:**
  - a test needs a value that is not in the CSV;
  - a drill cannot be produced with `SimArm`'s injectors;
  - the run log grows faster than 85 MB per hour.

## 7. Questions for Claude

## Review notes

- **R1 (2026-12-18 — D4):** Approved — require explicit `Acknowledge` before accepting `MoveTo` after `STOP_AND_ALERT` (supervisor enforces "never move automatically", even with scripts).
- **R2 (2026-12-18 — D5 i):** Approved — replace section 6's 41-point park check with `move_joints`'s own full 50 Hz waypoint check (update §6 / Gate 2 / ADR wording; no limits change).
- **R3 (2026-12-18 — D5 ii):** Approved **Option (b)** — a `STOP_AND_ALERT` during a safe park holds and alerts; only `BACKSTOP` (125 °C) turns torque off (update §6 item 5, ADR-0006, and `FaultClass.BACKSTOP` comment in `backend.py`).
- **R4 (2026-12-18 — D7):** Approved **Option (a)** — every `Enable`, in every process, requires all motors ≤ `motor_temperature_resume_c` (60 °C), so restarts cannot skip cooling.
- **R5 (2026-12-18 — D12):** Approved **Option (a)** — build `hivelab replay <run>` in its own sub-plan after Inc 9 and before Inc 13 (D11 still records all markers replay needs).
- **R6 (2026-12-18 — Inc 13 `stop(DAMP)` note):** Keep 125 °C = `TORQUE_OFF` for Step 8b; recorded on the Inc 13 card in `docs/plans/foundation.md` and in `progress.md` to test `stop(DAMP)` (`kd = 5 N·m·s/rad`) once over a padded clear table in Inc 13, measure real sink speed/time, and consider upgrading `BACKSTOP` to `DAMP → wait → TORQUE_OFF` with a measured CSV row.
- **R7 (2026-12-18 — Approval):** Approved Step 8b (`08b-arm-controller.md`) with R1–R6, the two human CSV rows (`session,hold_alert = 60 s`, `runlog,disk_free_min = 5 GB`, plus trailing newline), and all five `sci-review` pre-check minor notes (`4210fc0`); ready for Claude to build and stop before Step 4 CSV commit.
