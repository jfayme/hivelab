# Step 09b: `hivelab replay`

- **Master plan:** `../foundation.md` (section 6, "Fault response, two layers"; the run log under Inc 8a and 8b; before Inc 13)
- **Origin:** 05b D11 and D7a (R6: "the run log's replay recovers the dropped warnings and counts"), 08a D7 (R4), 08b D11 and D12 (R5: its own sub-plan, after Inc 9, before the Inc 13 bring-up), Inc 9 decision Q3 (2026-12-18).
- **Progress and approval:** `./progress.md`
- **Estimated session:** two parts, like 8a. Part A rebuilds the decisions: build about 75 min (Claude, about 210 lines), tests about 60 min (Gemini). Part B compares them with the log: build about 60 min (Claude, about 140 lines), tests about 60 min (Gemini). If Part A passes about 250 lines, stop before committing and report.

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High) · **Pre-check and sci-review:** `Gemini` (Neon at High), the model that did not build
- **Branch:** `sci-foundation`. Not pushed before your Phase 8 review (your decision, 2026-12-18).
- **Prerequisite:** Inc 9 `DONE` with its polish (`0d81138`).
- **Read first:** this file; `./progress.md`; `./05b-check-state.md` D7, D7a and D11; `./08a-move-joints.md` D7; `./08b-arm-controller.md` D10-D12; `src/hivelab/runlog.py` (module docstring, `log_warnings`, `close`); `src/hivelab/supervisor.py` (`_cycles_text`, `_startup_checks`, `_set_state`, `_hold`, `_handle_fault`, `_safe_park`); `src/hivelab/commands.py` (`_Move.judge`, `_Move.fail`, `move_joints`, `hold_joints`); `src/hivelab/safety/feedback.py` (`check_state`, `start_feedback`, `FeedbackFault`); `tests/test_supervisor.py` (`_ScriptedOperator`).
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/09b-replay.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build Part A of docs/plans/foundation/09b-replay.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test Part A of docs/plans/foundation/09b-replay.md following plan-roadmap Mode 4 (tests).`
  4. To Claude: `Build Part B of docs/plans/foundation/09b-replay.md following plan-roadmap Mode 4.`
  5. To Gemini (Hydrogen at High): `Test Part B of docs/plans/foundation/09b-replay.md following plan-roadmap Mode 4 (tests).`
  6. To Gemini (Neon at High): `Run sci-review on step 09b of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
`hivelab replay <run>` runs the feedback gate (`start_feedback`, `check_state`) again over a run's recorded readings, with the run's own limits. It rebuilds every decision the session made, recovers what a raising call dropped (05b D7a: its warnings and bad-frame counts), and checks the rebuilt decisions against the run's event log, so that every powered run from Inc 13 on can be audited from its inputs.

## 2. Known Answers Needed
- **Builds on:** `RunLog` and its four tables (Inc 8a); the replay markers of 08b D11 (Inc 8b): the startup cycles in each enable's `state` event, `parking` in `move_start`, and "HOLDING (alert pending)" for an alerted hold; `check_state`, `start_feedback` and `FeedbackFault` (Inc 5b, 5c, 8b follow-up); `load_limits` (Inc 4).
- **No new reference values.** The oracle is the session's own event log, written live by a different code path (`supervisor.py`, `commands.py`, `runlog.py`) from the one the replay takes. For D7a, the expected dropped warning comes from judging the same reading with the faulting value removed (Part A tests).
- **A probe before building (step A1):** open a run whose writer stopped without `close()` (a crash: rows committed in the WAL file and not yet copied into the database) with `mode=ro`, and check that the committed rows are read. If they are not, stop and report: a crashed run would be replayed short without notice.

## 3. Design Decisions and Scope

**Files.**
- Part A: `src/hivelab/safety/feedback.py` (`FeedbackFault.warnings`, about 6 lines); `src/hivelab/replay.py` (new, about 180 lines); `src/hivelab/cli.py` (the `replay` subcommand, about 25 lines); a comment, "read by replay.py", at each message format the replay reads in `supervisor.py` and `commands.py`.
- Part B: `src/hivelab/runlog.py` (`WarningEpisodes`, moved out of `RunLog`, about 30 lines changed); `replay.py` (`compare_with_log` and the exit status, about 110 lines); a "replay" line on the Inc 8b card in `../foundation.md`.

**Signatures** (SI units; arrays shape (6,), joints 1-6):

```python
# feedback.py
class FeedbackFault(SafetyViolation):
    warnings: tuple[str, ...]  # new: the warnings the raising reading also had (D3)


# replay.py
@dataclass(frozen=True)
class LoggedEvent:
    cycle: int  # the latest reading's cycle when the event was logged
    kind: str
    joint: str | None
    fault_class: FaultClass | None
    message: str
    cycles: int | None  # how long a warning lasted, on warning_end


@dataclass(frozen=True)
class RecordedRun:
    path: Path
    run: dict[str, object]  # the run row
    readings: tuple[JointState, ...]  # readings[i] is cycle i + 1
    events: tuple[LoggedEvent, ...]  # in the order they were logged


@dataclass(frozen=True)
class Decision:  # one start_feedback or check_state call, as the session made it
    cycle: int  # the reading judged; for a startup, its last reading
    context: str  # "startup", "hold", "alerted hold", "move" or "parking move"
    fault_class: FaultClass | None  # None if the call passed
    reasons: tuple[str, ...]  # the call's faults; () if it passed
    warnings: tuple[str, ...]  # every warning, those a raising call drops included
    bad_frames: np.ndarray  # (6,) int, the bad frames this call counted
    kept: bool  # the session took this call's history (D2, rule 3)


@dataclass(frozen=True)
class ReplayResult:
    decisions: tuple[Decision, ...]
    # As built: distinct frames per joint, by sequence number (progress.md, step 9b).
    bad_frames: np.ndarray  # (6,) int, every bad frame any call judged
    bad_frames_kept: np.ndarray  # (6,) int, those counted by a call the session kept


def read_run(path: Path) -> RecordedRun: ...  # a run folder or its run.sqlite
def run_limits(run: RecordedRun) -> RobotLimits: ...  # D5
def replay_run(run: RecordedRun, limits: RobotLimits) -> ReplayResult: ...  # D2, D3
def compare_with_log(run: RecordedRun, result: ReplayResult) -> tuple[str, ...]: ...  # Part B, D4
def replay_report(
    run: RecordedRun, result: ReplayResult, mismatches: tuple[str, ...] | None
) -> str: ...
```

**Decisions (for your approval; D6 asks you to choose).**
- **D1. What the replay rebuilds: the feedback gate's decisions, and only those.** Every `start_feedback` and `check_state` call of the session, with its faults, warnings and bad frames. The other checks of a cycle (tracking, settle, the waypoint re-check, the run log's health, the stop flag, a refused goal or path) are read from the log and listed, not rebuilt.
  - Why: 05b D11 and D7a promised the feedback gate's decisions. The stop flag and the writer's health are not recorded inputs, so they cannot be rebuilt.
  - Rejected: drive the real `ArmController` with a fake arm that returns the recorded readings and an operator that repeats the logged requests. It would rebuild everything, tracking included, but one extra or missing read would shift every later cycle and derail the whole replay instead of one decision. Tracking and settle can be added later from the `commands` table.
- **D2. Splitting a run into histories, from the 08b D11 markers.** Events are taken in the order they were logged (SQLite `rowid`). An event's `cycle` is the latest reading's when it was logged, so it applies to the readings after that cycle.
  1. **Startups.** Each event naming "startup readings in cycles a-b" (`_cycles_text`) makes readings a to b one startup, judged by `start_feedback`. The startup's history is kept only if its event is a change to HOLDING ("IDLE -> HOLDING: enabled at ..."). A ClearLatch ("LATCHED -> IDLE: latch cleared; ...") or a refusal ("Enable refused (...)") discards it.
  2. **Every other reading** is judged by `check_state` against the current history, with `parking` from the latest `move_start` ("...; parking True" or "False") until the next state change, and as an alerted hold if the latest state change entered "HOLDING (alert pending)".
  3. **The history after a call:** the call's history if it passed. If it raised, the history it was given, except in an alerted hold, which takes the `FeedbackFault`'s history (08b sci-review MAJOR). This is what `_Move.judge` and `_handle_fault` do.
  4. **A change to IDLE or LATCHED ends the history** (the torque is off).
  5. **Anything else stops the replay with exit status 1, naming the cycle:** a reading with no history; a reading in two startups; a startup of a length other than `feedback_startup_readings_min`, unless its refusal is a failed read (then `start_feedback` never ran, and nothing is judged); a `move_start` without its `parking` word; a gap in the cycle numbers.
  - A state change is only a message "OLD -> NEW: ..." whose OLD and NEW are session states. The hold's notices ("HOLDING: holding for 60.0 s ...", "HOLDING (alert pending): a motor is hot ...") are not changes.
- **D3. What a raising call drops (05b D7a): `FeedbackFault` gains `warnings`.** `check_state` already gathers every warning before it raises; it now passes them to the `FeedbackFault`. No decision changes, and every existing test must pass unchanged. A raising call's bad frames are already in `FeedbackFault.history` (its "next history as if the reading had passed").
  - Rejected: (a) judge the reading again with the faulting values removed, which guesses what caused the fault; (b) split `check_state` into a call that never raises, which rewrites a reviewed function for one new caller.
- **D4. The comparison with the log (Part B).** The replay reproduces the run when all of these hold:
  - (a) **Warnings:** the replay's `warning_start` and `warning_end` events, built from the calls that passed with the same episode code as `RunLog`, equal the log's: cycle, kind, joint, text and duration, in order, those `close()` writes included. The episode code moves out of `RunLog` into `WarningEpisodes` in `runlog.py`, so both use one copy.
  - (b) **Feedback faults:** for each call that raised outside an alerted hold, the log has a `fault` event in that cycle whose first lines are the call's reasons, in order (`_Move.judge` lists `check_state`'s faults first), with a class at least as severe. An alerted hold logs a cycle only when it has a `BACKSTOP`, and then with every reason, as above; its other raising calls must have no `fault` event, and the report lists them as "held back in an alerted hold".
  - (c) **Startups:** each startup is accepted or refused as logged. A refusal by the consensus logs exactly the replay's "startup consensus (class): reason" lines.
  - (d) **Every other line** of a `fault` event must be one of the known forms from the other checks (each listed in `replay.py` with the line of code that writes it: tracking, settle, the waypoint re-check, the run log, the stop flag, a failed read, enable or stop, an arm the session cannot reach, a refused goal, path or start pose, the resume temperature). A line of an unknown form is a mismatch.
  - Rejected: check only that the replay's faults appear in the log. A feedback fault in the log that the replay cannot rebuild would then pass unnoticed.
- **D5. The run's own limits.** The `run` row's `limits_csv` text must hash to its `limits_sha256`; otherwise the replay stops with exit status 1, naming both hashes. The text is loaded with `load_limits` from a temporary copy, never from today's `robot_limits.csv`.
  - A replay with other limits (a "what if") is a later option. It must say so on every line, so that it cannot pass for a reproduction.
- **D6. When the code has changed since the run (for your decision).**
  - (a) **Claude's recommendation:** replay with this code, and say so. The report's first lines name the run's commit (and whether its tree had uncommitted changes) and this code's commit. If they differ, or either tree has uncommitted changes, a line says the code differs from the run's. The exit status still follows the comparison. A match then says the new code decides this run as the old one did, a useful check after a gate change. A mismatch may come from the code or the run.
  - (b) Refuse unless both commits are the same and both trees are clean.
  - (c) As (a), but compare only the files the decisions depend on (`safety/feedback.py`, `safety/limits.py`, `safety/gate.py`, `arm/backend.py`, `constants.py`, `runlog.py`) with `git diff --quiet <run commit> HEAD -- <files>`. This is more precise, but it needs the run's commit in this clone.
- **D7. Read-only, the output and the exit statuses.**
  - The run file is opened with `mode=ro`, and never `immutable`, so that the rows committed in the WAL file of a crashed run are read.
  - The replay writes nothing: the run folder is evidence. The report goes to the console, and its first lines carry its own provenance, so a report saved with `>` describes itself.
  - The report holds:
    - the header (D6, plus "the run has no end" for a crashed or running run);
    - the number of decisions in each context;
    - every fault and refusal with its reasons;
    - every warning a raising call dropped;
    - the bad frames per joint, all calls against the kept ones;
    - (Part B) every mismatch, none hidden.
  - Exit statuses: 0 when the run is replayed (Part A) and reproduced (Part B); 1 for a mismatch, or a run that cannot be read or replayed; 2 for a usage error.
- **D8. Which runs.** Runs of an `ArmController` session (Inc 8b on), the only writer of the markers. A run of `move_joints` alone (the 8a tests) is refused by D2 rule 5: its first judged reading has no history.

**Out of scope:** rebuilding tracking and settle (D1); replaying with other limits (D5); exporting a run; the mirror's own verdicts (09 D2, a different policy: the mirror restarts its consensus after every fault, the session does not).

## 4. Steps

### Part A: rebuild the decisions (Claude)
1. **The probe, `read_run` and `run_limits`** (about 20 min). First run the probe of section 2. Then:
   - `read_run`: the run row, the readings as `JointState`s (NULL is NaN), and the events in `rowid` order; the cycles must run 1 to n with no gap.
   - `run_limits`: D5.
2. **`FeedbackFault.warnings`** (about 10 min): D3.
3. **`replay_run`** (about 30 min): D2's rules. A call's bad frames are the `bad_total` of the history after it (the `FeedbackFault`'s, for a call that raised) minus that of the history it was given.
4. **`replay_report` and `hivelab replay <run>`** (about 15 min): D7. In Part A the report ends "not yet compared with the log (Part B)".
   - Builder sanity run (not a test), on `SimArm` with `RunLog` and a scripted operator. The session runs Enable → MoveTo a pose → a reading with joint 3 at 90 °C and a bad frame on joint 5 → safe park → LATCHED → ClearLatch, refused while hot, then accepted once cool → Enable → End.
   - The replay must list the 90 °C `SAFE_PARK` in the right cycle, judge the parking move's 90 °C readings as warnings, and recover joint 5's dropped warning and bad frame. Stop before committing if any of these fail.
5. **Tests** (Gemini, `tests/test_replay.py`). Share the scripted operator of `tests/test_supervisor.py` (for example through `tests/conftest.py`) rather than copy it.
   - **Reading a run:**
     - a `RunLog` written in `tmp_path` reads back identical: NaN, inf, -0.0 and a large sequence number included (`np.array_equal(..., equal_nan=True)`, and the sign of -0.0, or a report that SQLite drops it);
     - a run whose writer stopped without `close()` reads its committed rows;
     - a gap in the cycles is an error;
     - limits text that does not match its hash is refused, naming both hashes.
   - **`FeedbackFault.warnings`:** take one reading with a single bad frame on joint 5 and joint 3 at `motor_temperature_park_and_cool_c`. `check_state` raises `SAFE_PARK`, and its `.warnings` equals the warnings `check_state` returns for the same reading with joint 3 at 30 °C. Every existing test in `tests/test_feedback.py` passes unchanged.
   - **Real sessions** (`ArmController`, `SimArm`, `RunLog`, the scripted operator). In each scenario the replay's faults equal those the session logged, read from the `events` table by the test:
     1. Enable → MoveTo A → MoveTo park → End: every decision passes; the contexts are startup, hold and move.
     2. One glitch (`inject_implausible`), a warning; a 75 °C episode (`set_temperature_c`).
     3. 90 °C: `SAFE_PARK`, then the parking move, where 90 °C is a warning (context "parking move").
     4. A paused motor (`set_feedback_paused`): `STOP_AND_ALERT`, then the alerted hold, whose faults are held back with `kept` True; then 125 °C, `BACKSTOP` and LATCHED.
     5. An Enable refused by the consensus; a ClearLatch refused while hot, then accepted.
     6. D7a: the reading of the `FeedbackFault.warnings` test, during a move. The decision in that cycle lists joint 5's warning, and counted joint 5's bad frame with `kept` False. As built (`progress.md`, step 9b), the run's `bad_frames - bad_frames_kept` is `[0, 0, 0, 0, 1, 0]` only if the next call reads a newer frame; the session's next call usually comes at once and re-reads the same frame, which then counts as kept.
   - **Errors:** a run of `move_joints` alone is refused, naming cycle 1; a `move_start` without `parking` is refused.
   - **Command line:** `hivelab replay <run folder>` exits 0 on a session run, 1 for a missing path, and 2 with no argument.

### Part B: compare with the log (Claude)
1. **`WarningEpisodes`** (about 20 min): move `log_warnings`' start and end logic, and `close()`'s ending of open warnings, into one class in `runlog.py`, used by `RunLog` and the replay. Every test in `tests/test_runlog.py` passes unchanged.
2. **`compare_with_log`** (about 35 min): D4 (a)-(d). The report's last section lists every mismatch, and the exit status is 0 only with none.
3. **Tests** (Gemini):
   - **Reproduced:** in each Part A scenario, `compare_with_log` returns `()` and `hivelab replay` exits 0.
   - **Each mismatch is found**, on a copy of the run file:
     - one reading's temperature raised, so that `check_state` raises where the session passed;
     - a `warning_start` event deleted;
     - a `fault` event's first line edited;
     - a fault line of an unknown form added (reported as unexplained);
     - an accepted Enable whose startup now fails the consensus.
   - **Each other-check form of D4 (d), reached through the real code**, is recognised and not reported as unexplained: a jammed joint (`set_jammed`) for tracking, the settle timeout, a stop request, the waypoint re-check, a failed run log, a refused goal, a refused path, a lost bus, a refused start pose, and the resume temperature.

**How we prove it works:**
- `pytest tests/test_replay.py tests/test_runlog.py tests/test_feedback.py`;
- `pytest -q -m "not slow and not hardware"`;
- `ruff check .` and `ruff format --check .`; the pre-commit hooks;
- `hivelab replay <a session run in data/runs>` prints the report and exits 0.

## 5. Science-Critical
Yes. The replay says whether a run's safety decisions follow from its inputs; a false "reproduced" would hide a corrupt log or a gate that behaves differently from what was recorded. Part A also changes `feedback.py` (additively, D3). Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-18, `sci-review` sub-plan mode):

Verified zero invented reference values (`tests/known_answers/` untouched; replay reuses the run's recorded `limits_csv` verified by `limits_sha256` against the live event log as oracle, plus removing the faulting value for D7a warning verification in Part A tests), verified SI units throughout (`q_rad`, `read_time_s`, `(6,)` arrays matching `JointState` and `FeedbackHistory`), verified fail-closed read-only SQLite access (`mode=ro`, exit 1 on hash mismatch, cycle gap, missing marker, or log mismatch), verified independent tests by Gemini (`tests/test_replay.py`), and verified clean 2-part scope (~210 + ~140 lines with a 250-line split guard). Four minor build notes to apply during implementation:

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 D4(c) vs §3 D2.1 (`supervisor.py:344-372`) | `Enable` and `ClearLatch` log `Enable refused (startup readings in cycles a-b)` / `ClearLatch refused (...)` even when `start_feedback` *passed* (`Decision.fault_class is None`), whenever `temp_c > resume_c` (61 / 60.1 °C), `check_target` fails, `run_log.check_healthy()` fails, `stop_requested`, or `arm.enable()` raises. D4(c) says "each startup is accepted or refused as logged". | Taken literally, D4(c) would report a false mismatch on valid refused Enables/ClearLatches whose startup consensus actually passed. | State in D4(c): if `decision.fault_class is not None`, the log must refuse with the exact `"startup consensus (class): ..."` lines; if `decision.fault_class is None` and the log refuses the Enable/ClearLatch, verify every bullet line matches D4(d)'s non-consensus startup refusal forms (`resume_c`, `start pose`, `run log`, `stop requested`, `enable failed`), and cover this case in Part B tests. |
| MINOR | §3 D4(a) (`runlog.py:610-617`, §3 D7) | D4(a) reproduces `warning_end` events "those `close()` writes included", while D7 explicitly supports crashed/unclosed runs (`ended_utc IS NULL`). | Calling `WarningEpisodes.finish()` on an unclosed/crashed run would invent `warning_end` events that `close()` never wrote, causing a false mismatch. | Run `WarningEpisodes.finish()` in `compare_with_log` only when `run.run["ended_utc"] is not None`, and add a crashed-run test with an open 75 °C warning. |
| MINOR | §3 D7 & §4 step A1 | `mode=ro` with file paths containing spaces/drive letters on Windows needs `Path.resolve().as_uri() + "?mode=ro"` (not raw string interpolation) and clean resource closing. | Raw path strings in SQLite URI mode can fail to open on Windows paths or leave open file handles on test tempdirs. | Use `uri = f"{sqlite_path.resolve().as_uri()}?mode=ro"` with `sqlite3.connect(uri, uri=True)` and `contextlib.closing(...)`, and verify on a crashed WAL run in probe A1. |
| MINOR | §3 D4(b) (`commands.py:216-226`) | When `BACKSTOP` fires alongside another `check_state` fault (e.g. stale joint 1 + hot joint 4), or alongside `RunLogError` / `stop_requested`, `Move._judge` puts `check_state`'s faults first in `FeedbackFault.reasons` order. Also alerted-hold `SAFE_PARK` / `RunLogError` notices are logged as `state` events (`supervisor.py:670, 685`), not `fault` events. | Clarifying this upfront prevents ambiguity between multi-fault ordering and non-fault state notices in alerted holds. | State in D4(b) that `check_state`'s `reasons` prefix matches `FeedbackFault.reasons` in order even when another check (`RunLogError` / `stop_requested`) appends later lines to the same `fault` event, and alerted-hold notices appear only under `state` events. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 4 MINOR — scientifically sound, strict consistency audit, fail-closed limits-hash verification, independent Gemini tests; ready for human decision on D6 and approval.)*

## 6. Risks
- **Agreeing for the wrong reason.** The session and the replay call the same `check_state`, so a bug in it is reproduced, not found. The replay checks that the log follows from its inputs (consistency), not that the gate is right; that stays with `tests/test_feedback.py`'s known answers.
- **The wording of the log is now a contract.** The replay reads the cycles text, the `parking` word, the state changes and the fault message's layout. A reworded message would mis-split a run. The parsing is strict and stops on anything unexpected; the tests drive every format through the real session code; a comment marks each format.
- **Values that do not survive SQLite exactly** (NaN is handled as NULL; -0.0 and subnormal numbers are to check) would change a reason's text. That gives a false mismatch, never a false match. Tested in step A5.
- **Old runs and new limits rows.** The run's limits text is loaded with today's loader. A run recorded before a limits row was added (for example `pose_a`, step 09c) is refused, naming the missing row. Replaying it would need the run's commit checked out. No powered run exists yet, so nothing is lost now.
- **A crashed run read short.** If the probe shows that WAL rows are not read with `mode=ro`, the replay would miss the last committed second without notice. Hence the probe and its test.
- **Stop conditions:** the probe fails; Part A passes about 250 lines; an existing test in `tests/test_feedback.py` or `tests/test_runlog.py` would need a change.

## 7. Questions for Claude
(Left empty; the implementer fills it.)

## Review notes

- **R1 (2026-12-18 — Approval, D1–D8 + D6(a) + Pre-check):** Human approved `09b-replay.md` (`D1–D5`, `D7–D8`), chose **D6 Option (a)** (replay with the current code and print both the run's commit/dirty state and this code's commit/dirty state in the report header, keeping exit status strictly tied to the comparison), and approved all four `sci-review` pre-check minor notes (`1c2613e`).
- **R2 (2026-12-18 — Combined Build Step):** Human instructed building **both Part A and Part B together in one build step even though the combined diff exceeds 300 lines** (superseding the Part A ~250-line split guard), followed by Gemini writing `tests/test_replay.py` across both Part A and Part B. First run probe A1 (`mode=ro` on an unclosed WAL run using `Path.resolve().as_uri() + "?mode=ro"`).
