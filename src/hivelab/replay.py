"""Replay a run: rebuild the feedback gate's decisions from its run log (sub-plan 09b).

``check_state`` and ``start_feedback`` are pure: the same readings, history and limits
always give the same faults, warnings and counts. A run records its inputs (05b D11), so
``hivelab replay <run>`` calls them again over the recorded readings, with the run's own
limits text, and rebuilds every decision of the session:

1. ``read_run`` reads the run file without writing to it (D7).
2. ``run_limits`` loads the run's limits text once its hash matches (D5).
3. ``replay_run`` splits the run into histories with the markers 08b D11 put in the log
   (D2) and judges every reading as the session did. It keeps what a raising call
   drops: its warnings (``FeedbackFault.warnings``, D3) and its bad frames (05b D7a).
4. ``compare_with_log`` checks the rebuilt decisions against the logged events (D4).

Only the feedback gate's decisions are rebuilt (D1). The other checks of a cycle
(tracking, settle, the waypoint re-check, the run log, the stop flag, a refused goal or
path) are recognised in the log by their wording, not rebuilt. The replay checks that
the log follows from its inputs; whether the gate itself is right is for the gate's own
known-answer tests. Units are SI.
"""

import contextlib
import dataclasses
import hashlib
import re
import sqlite3
import tempfile
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from hivelab.arm.backend import FaultClass, JointState
from hivelab.constants import N_JOINTS
from hivelab.runlog import WarningEpisodes, code_version
from hivelab.safety.feedback import (
    SEVERITY_ORDER,
    FeedbackFault,
    FeedbackHistory,
    check_state,
    start_feedback,
)
from hivelab.safety.gate import SafetyViolation
from hivelab.safety.limits import RobotLimits, load_limits

# --- The wording the replay reads (08b D11). Each pattern names the code that writes it,
# where a comment says "read by replay.py"; a reworded message stops the replay or shows
# as a mismatch, never as a silent match (09b section 6).

# The session's states as _state_text writes them (supervisor.py), the longer name first.
_STATES = ("HOLDING (alert pending)", "HOLDING", "IDLE", "MOVING", "LATCHED")
_STATE = "|".join(re.escape(state) for state in _STATES)
# A state change, "OLD -> NEW: why" (supervisor._set_state). A hold's notices, such as
# "HOLDING: holding for 60.0 s ...", are state events but not changes.
_STATE_CHANGE = re.compile(rf"({_STATE}) -> ({_STATE}): (.*)", re.DOTALL)
# The cycles of a startup's readings (supervisor._cycles_text).
_STARTUP_CYCLES = re.compile(r"startup readings in cycles (\d+)-(\d+)")
# A refused Enable or ClearLatch, then one "- reason" line each (supervisor._refuse).
_STARTUP_REFUSAL = re.compile(r"(Enable|ClearLatch) refused \(([^)]*)\):\n(.*)", re.DOTALL)
# The last words of move_start (commands.move_joints).
_PARKING = re.compile(r"; parking (True|False)$")
# A fault event's message (SafetyViolation): "class: N broken check(s)", "- reason" lines.
_FAULT_HEADER = re.compile(r"(\w+): (\d+) broken check\(s\)")

# D4 (d): the lines the other checks of a cycle add to a fault event, after the gate's.
_OTHER_CHECK_LINES = (
    # commands._Move._tracking_faults
    re.compile(r"joint[1-6] tracking error .+ has been above tracking_joint_error_max_rad .+"),
    # commands._Move._settle_check
    re.compile(r"not settled .+ s after the last waypoint, at or above settle_timeout_s .+"),
    # commands._Move.judge: the waypoint re-check, the run log, the stop flag, a failed read
    re.compile(r"(waypoint \d+ of \d+|the hold at q_goal) failed its re-check: .+"),
    re.compile(r"run log: .+"),
    re.compile(r"stop requested"),
    re.compile(r"read_state failed: .+"),
)
# The lines of a refused goal or path, the only lines a REFUSED event other than a startup's
# holds: REFUSED is never logged with another class (09b sci-review MINOR 1).
_REFUSED_LINES = (
    # check_target's reasons, prefixed by commands.move_joints and supervisor._take
    re.compile(r"goal: .+"),
    # check_path's reasons, with its own prefix (gate.check_path)
    re.compile(r"waypoint \d+ of \d+: .+"),
)
# Fault events with no class, each read as a whole.
_UNCLASSED_FAULTS = (
    re.compile(r"stop\(\w+\) failed: .+", re.DOTALL),  # commands._Move.fail
    # supervisor._report_lost_arm
    re.compile(r"the session cannot reach the arm: use the E-stop\. .+", re.DOTALL),
)
# Why an Enable or ClearLatch is refused after its consensus passed (pre-check note 1).
_STARTUP_OTHER_LINES = (
    # supervisor._startup_checks: the resume temperature (08b R4)
    re.compile(r"joint[1-6] temperature .+ degC is above motor_temperature_resume_c .+"),
    # supervisor._enable
    re.compile(r"start pose: .+"),
    re.compile(r"run log: .+"),
    re.compile(r"stop requested"),
    re.compile(r"enable failed: .+"),
)
_READ_FAILED = re.compile(r"read_state failed: .+")

# The JointState arrays, stored as <field>_1 to <field>_6 (runlog.py).
_STATE_ARRAYS = tuple(f.name for f in dataclasses.fields(JointState) if f.name != "read_time_s")


class ReplayError(RuntimeError):
    """The run cannot be replayed: unreadable, its limits text altered, or its log incomplete."""


@dataclass(frozen=True)
class LoggedEvent:
    """One row of the run's ``events`` table, in the order it was logged."""

    cycle: int  # the latest reading's cycle when the event was logged
    kind: str
    joint: str | None
    fault_class: FaultClass | None
    message: str
    cycles: int | None  # how long a warning lasted, on warning_end


@dataclass(frozen=True)
class RecordedRun:
    """A run as its file records it (``read_run``)."""

    path: Path  # the run.sqlite file
    run: dict[str, object]  # the run row
    readings: tuple[JointState, ...]  # readings[i] is cycle i + 1
    events: tuple[LoggedEvent, ...]


@dataclass(frozen=True, eq=False)
class Decision:
    """One ``start_feedback`` or ``check_state`` call, as the session made it."""

    cycle: int  # the reading judged; for a startup, its last reading
    context: str  # "startup", "hold", "alerted hold", "move" or "parking move"
    fault_class: FaultClass | None  # None if the call passed
    reasons: tuple[str, ...]  # the call's faults; () if it passed
    # Every warning, those a raising check_state drops included. A refused startup has
    # none: start_feedback returns no warnings when it refuses.
    warnings: tuple[str, ...]
    bad_frames: np.ndarray  # (6,) int, the bad frames this call counted, read-only
    kept: bool  # the session took this call's history (D2, rule 3)


@dataclass(frozen=True, eq=False)
class ReplayResult:
    """Every decision of a run, and the bad frames they counted (``replay_run``)."""

    decisions: tuple[Decision, ...]
    # Distinct bad frames per joint, by Enable and sequence number, read-only. A frame can
    # be judged twice: after a raise the session keeps its old history, and the next call
    # may read the same frame again (seen in the 09b build drills), so per-call counts are
    # not summed.
    bad_frames: np.ndarray  # (6,) int, every bad frame any call judged
    bad_frames_kept: np.ndarray  # (6,) int, those counted by a call the session kept


@dataclass(frozen=True)
class _Startup:
    """The readings of one Enable or ClearLatch, and the event that names them (D2.1)."""

    first: int
    last: int
    event_index: int  # in RecordedRun.events
    kept: bool  # an accepted Enable keeps the consensus history; the others discard it


def _read_only(array: np.ndarray) -> np.ndarray:
    """Return the array, made read-only."""
    array.flags.writeable = False
    return array


# --- 1. Reading the run, and its limits (D5, D7) -------------------------------------


def read_run(path: Path) -> RecordedRun:
    """Read a run's file without writing to it (D7).

    Parameters
    ----------
    path : Path
        The run's folder, or its ``run.sqlite``.

    Returns
    -------
    RecordedRun
        The run row, the readings in cycle order (NULL read back as NaN) and the events
        in the order they were logged.

    Raises
    ------
    FileNotFoundError
        If there is no run file at ``path``.
    ReplayError
        If the file cannot be read, has no single run row, has a gap in its cycle
        numbers, or holds a reading or event that is not valid.
    """
    path = Path(path)
    db_path = path / "run.sqlite" if path.is_dir() else path
    if not db_path.is_file():
        raise FileNotFoundError(f"no run file at {db_path}")
    # mode=ro reads the rows a crashed run committed to its WAL file; immutable=1 would
    # skip them (probe A1). The URI form handles spaces and drive letters (pre-check note 3).
    uri = f"{db_path.resolve().as_uri()}?mode=ro"
    columns = ["cycle", "read_time_s"]
    columns += [f"{name}_{joint}" for name in _STATE_ARRAYS for joint in range(1, N_JOINTS + 1)]
    try:
        with contextlib.closing(sqlite3.connect(uri, uri=True)) as connection:
            connection.row_factory = sqlite3.Row
            run_rows = connection.execute("SELECT * FROM run").fetchall()
            reading_rows = connection.execute(
                f"SELECT {', '.join(columns)} FROM readings ORDER BY rowid"
            ).fetchall()
            event_rows = connection.execute(
                "SELECT cycle, kind, joint, fault_class, message, cycles FROM events ORDER BY rowid"
            ).fetchall()
    except sqlite3.Error as error:
        raise ReplayError(f"cannot read {db_path}: {error}") from error
    if len(run_rows) != 1:
        raise ReplayError(f"{db_path} has {len(run_rows)} run rows, not one")

    readings = []
    for expected_cycle, row in enumerate(reading_rows, start=1):
        # The cycles run 1 to n: a gap means rows were lost (D2, rule 5).
        if row["cycle"] != expected_cycle:
            raise ReplayError(f"reading cycle {row['cycle']} where {expected_cycle} was expected")
        arrays = {}
        for name in _STATE_ARRAYS:
            # SQLite stores a NaN float as NULL (runlog.py).
            values = [row[f"{name}_{joint}"] for joint in range(1, N_JOINTS + 1)]
            arrays[name] = np.array([np.nan if value is None else value for value in values])
        try:
            readings.append(JointState(**arrays, read_time_s=row["read_time_s"]))
        except (TypeError, ValueError) as error:
            raise ReplayError(f"cycle {expected_cycle}: not a valid reading: {error}") from error

    events = []
    for row in event_rows:
        try:
            fault_class = None if row["fault_class"] is None else FaultClass(row["fault_class"])
        except ValueError as error:
            raise ReplayError(f"cycle {row['cycle']}: unknown fault class: {error}") from error
        events.append(
            LoggedEvent(
                row["cycle"], row["kind"], row["joint"], fault_class, row["message"], row["cycles"]
            )
        )
    return RecordedRun(db_path, dict(run_rows[0]), tuple(readings), tuple(events))


def run_limits(run: RecordedRun) -> RobotLimits:
    """Load the limits the run used, from its own text, never today's file (D5).

    The returned limits' ``path`` names a temporary copy, deleted on return.

    Raises
    ------
    ReplayError
        If the text does not hash to the recorded SHA-256 (the file was altered), or this
        code's loader refuses it (for example a row added since the run).
    """
    text = run.run["limits_csv"]
    recorded_sha256 = run.run["limits_sha256"]
    # RunLog writes both as text; anything else (NULL in a file edited by hand) is an
    # altered file, not a crash of the replay (09b sci-review MINOR 4).
    if not isinstance(text, str) or not isinstance(recorded_sha256, str):
        raise ReplayError(
            "the run's limits text or its sha256 is not text "
            f"({type(text).__name__}, {type(recorded_sha256).__name__}): the run file was altered"
        )
    # runlog.py stored the file's bytes decoded as UTF-8, so they encode back exactly.
    raw = text.encode("utf-8")
    sha256 = hashlib.sha256(raw).hexdigest()
    if sha256 != recorded_sha256:
        raise ReplayError(
            f"the run's limits text hashes to sha256 {sha256}, but the run recorded "
            f"{recorded_sha256}: the run file was altered"
        )
    with tempfile.TemporaryDirectory() as folder:
        copy = Path(folder) / "robot_limits.csv"
        copy.write_bytes(raw)
        try:
            return load_limits(copy)
        except ValueError as error:
            raise ReplayError(f"this code cannot load the run's limits: {error}") from error


# --- 2. Rebuilding the decisions (D2, D3) --------------------------------------------


def _fault_lines(event: LoggedEvent) -> list[str] | None:
    """Return the reason lines of a fault event written by a SafetyViolation, else None."""
    header, *lines = event.message.split("\n")
    match = _FAULT_HEADER.fullmatch(header)
    if match is None or event.fault_class is None or match[1] != event.fault_class.value:
        return None
    if int(match[2]) != len(lines) or not all(line.startswith("- ") for line in lines):
        return None
    return [line[2:] for line in lines]


def _refusal_lines(event: LoggedEvent) -> list[str] | None:
    """Return the reason lines of a refused Enable or ClearLatch, else None."""
    match = _STARTUP_REFUSAL.fullmatch(event.message)
    if event.kind != "fault" or event.fault_class is not FaultClass.REFUSED or match is None:
        return None
    lines = match[3].split("\n")
    if not all(line.startswith("- ") for line in lines):
        return None
    return [line[2:] for line in lines]


def _startups(run: RecordedRun) -> list[_Startup]:
    """Find every startup the log names, and whether its history was kept (D2, rule 1)."""
    startups = []
    for event_index, event in enumerate(run.events):
        cycles = _STARTUP_CYCLES.search(event.message)
        if cycles is None:
            continue
        first, last = int(cycles[1]), int(cycles[2])
        change = _STATE_CHANGE.fullmatch(event.message) if event.kind == "state" else None
        if change is not None and change[1] == "IDLE" and change[2] == "HOLDING":
            kept = True  # "enabled at q_rad ...; startup readings in cycles a-b"
        elif change is not None and change[2] == "IDLE" and change[3].startswith("latch cleared"):
            kept = False
        elif _refusal_lines(event) is not None:
            kept = False
        else:
            raise ReplayError(
                f"cycle {event.cycle}: an event names startup readings but is neither an "
                f"Enable nor a ClearLatch: {event.message!r}"
            )
        # The event follows its last reading at once, and names readings the file holds.
        if not 1 <= first <= last == event.cycle <= len(run.readings):
            raise ReplayError(
                f"cycle {event.cycle}: startup readings in cycles {first}-{last} do not end "
                f"at the event's cycle within the {len(run.readings)} readings"
            )
        startups.append(_Startup(first, last, event_index, kept))
    return startups


def _judge_startup(
    run: RecordedRun, startup: _Startup, limits: RobotLimits
) -> tuple[Decision, FeedbackHistory | None]:
    """Run the startup consensus again; return its decision and history (None if refused)."""
    readings = run.readings[startup.first - 1 : startup.last]
    # A startup counts no bad frames: any bad frame refuses it.
    no_frames = _read_only(np.zeros(N_JOINTS, dtype=np.int64))
    try:
        history, warnings = start_feedback(readings, limits)
    except SafetyViolation as refusal:
        decision = Decision(
            startup.last, "startup", refusal.fault_class, refusal.reasons, (), no_frames, False
        )
        return decision, None
    decision = Decision(startup.last, "startup", None, (), warnings, no_frames, startup.kept)
    return decision, history


def _judge_reading(
    cycle: int, state: JointState, history: FeedbackHistory, context: str, limits: RobotLimits
) -> tuple[Decision, FeedbackHistory]:
    """Judge one reading as the session did; return the decision and the next history."""
    try:
        next_history, warnings = check_state(
            state, history, limits, parking=context == "parking move"
        )
    except FeedbackFault as fault:
        # The session keeps the history it had, except in an alerted hold, which follows
        # the frames through the faults it holds back (08b sci-review MAJOR).
        kept = context == "alerted hold"
        counted = _read_only(fault.history.bad_total - history.bad_total)
        decision = Decision(
            cycle, context, fault.fault_class, fault.reasons, fault.warnings, counted, kept
        )
        return decision, fault.history if kept else history
    counted = _read_only(next_history.bad_total - history.bad_total)
    return Decision(cycle, context, None, (), warnings, counted, True), next_history


def _after_event(
    event: LoggedEvent,
    history: FeedbackHistory | None,
    context: str | None,
    startup_histories: dict[int, FeedbackHistory],
) -> tuple[FeedbackHistory | None, str | None]:
    """Return the history and the context the readings after ``event`` are judged in (D2).

    The context is None while the torque is off, and "awaiting move" between a change
    to MOVING and its ``move_start``.
    """
    if event.kind == "move_start":
        parking = _PARKING.search(event.message)
        if parking is None or context != "awaiting move":
            raise ReplayError(
                f"cycle {event.cycle}: a move_start without its parking word, or not after "
                f"a change to MOVING: {event.message!r}"
            )
        return history, "parking move" if parking[1] == "True" else "move"
    if event.kind != "state":
        return history, context
    change = _STATE_CHANGE.fullmatch(event.message)
    if change is None:
        return history, context  # a hold's notice, not a change
    new_state = change[2]
    # Rule 4: the torque is off.
    if new_state in ("IDLE", "LATCHED"):
        return None, None
    # An accepted Enable starts the history its startup consensus built (rule 1).
    if change[1] == "IDLE":
        cycles = _STARTUP_CYCLES.search(change[3])
        if cycles is None:
            raise ReplayError(f"cycle {event.cycle}: an Enable that names no startup readings")
        last = int(cycles[2])
        if last not in startup_histories:
            raise ReplayError(
                f"cycle {event.cycle}: the log enabled the arm, but the replay's startup "
                f"consensus of the readings up to cycle {last} refused it"
            )
        return startup_histories[last], "hold"
    if history is None:
        raise ReplayError(f"cycle {event.cycle}: a change to {new_state} with the torque off")
    if new_state == "MOVING":
        return history, "awaiting move"
    return history, "alerted hold" if new_state == "HOLDING (alert pending)" else "hold"


def replay_run(run: RecordedRun, limits: RobotLimits) -> ReplayResult:
    """Rebuild every decision of the feedback gate in a run, as the session made it (D2).

    Parameters
    ----------
    run : RecordedRun
        From ``read_run``.
    limits : RobotLimits
        The run's own limits, from ``run_limits``.

    Returns
    -------
    ReplayResult
        Every decision in cycle order, and the bad frames per joint they counted.

    Raises
    ------
    ReplayError
        If the log does not say how a reading was judged (D2, rule 5): a reading with no
        history, a reading in two startups, a startup of the wrong length that is not a
        failed read, a ``move_start`` without its parking word, or an Enable the replay's
        consensus refuses; events logged after the last reading included.
    """
    startups = _startups(run)
    startup_at: dict[int, _Startup] = {}
    for startup in startups:
        n_readings = startup.last - startup.first + 1
        # A read that failed before the startup was full leaves fewer readings, and
        # start_feedback never ran on them (rule 5).
        if n_readings != limits.feedback_startup_readings_min:
            event = run.events[startup.event_index]
            lines = _refusal_lines(event)
            if lines is None or len(lines) != 1 or not _READ_FAILED.fullmatch(lines[0]):
                raise ReplayError(
                    f"cycle {event.cycle}: a startup of {n_readings} readings, not "
                    f"feedback_startup_readings_min {limits.feedback_startup_readings_min}, "
                    "that is not refused for a failed read"
                )
        for cycle in range(startup.first, startup.last + 1):
            if cycle in startup_at:
                raise ReplayError(f"cycle {cycle} is in two startups")
            startup_at[cycle] = startup

    decisions: list[Decision] = []
    enables: list[int] = []  # per decision, how many Enables the log accepted before it
    n_enables = 0
    startup_histories: dict[int, FeedbackHistory] = {}  # by the startup's last cycle
    history: FeedbackHistory | None = None
    context: str | None = None
    next_event = 0
    for cycle, state in enumerate(run.readings, start=1):
        # The events logged before this reading say how it is judged.
        while next_event < len(run.events) and run.events[next_event].cycle < cycle:
            torque_was_off = context is None
            history, context = _after_event(
                run.events[next_event], history, context, startup_histories
            )
            if torque_was_off and context is not None:
                n_enables += 1  # an accepted Enable
            next_event += 1

        startup = startup_at.get(cycle)
        if startup is not None:
            if context is not None:
                raise ReplayError(f"cycle {cycle}: a startup reading while the torque is on")
            full = startup.last - startup.first + 1 == limits.feedback_startup_readings_min
            if cycle == startup.last and full:
                decision, startup_history = _judge_startup(run, startup, limits)
                decisions.append(decision)
                enables.append(n_enables)
                if startup_history is not None:
                    startup_histories[cycle] = startup_history
            continue
        if context is None or context == "awaiting move":
            raise ReplayError(
                f"cycle {cycle}: the log does not say how this reading was judged "
                "(no history: torque off, before an Enable, or before a move_start)"
            )
        decision, history = _judge_reading(cycle, state, history, context, limits)
        decisions.append(decision)
        enables.append(n_enables)

    # The events after the last reading judge no reading, but must still say how a
    # reading would have been judged (rule 5): a move_start without its parking word, for
    # example, stops the replay there too (09b sci-review MINOR 3).
    for event in run.events[next_event:]:
        history, context = _after_event(event, history, context, startup_histories)

    # A call judges at most one new frame per motor, the reading's: identify each bad
    # frame by its joint and sequence number, so a frame judged twice counts once. Nothing
    # promises that sequence numbers do not restart between two Enables (a reopened
    # backend, for example), so the Enable a frame follows is part of its name too
    # (09b sci-review MINOR 2).
    bad_seen: list[set[tuple[int, int]]] = [set() for _ in range(N_JOINTS)]
    bad_kept: list[set[tuple[int, int]]] = [set() for _ in range(N_JOINTS)]
    for decision, n_enabled in zip(decisions, enables, strict=True):
        for k in np.flatnonzero(decision.bad_frames):
            frame = (n_enabled, int(run.readings[decision.cycle - 1].seq[k]))
            bad_seen[k].add(frame)
            if decision.kept:
                bad_kept[k].add(frame)
    bad_frames = np.array([len(seqs) for seqs in bad_seen], dtype=np.int64)
    bad_frames_kept = np.array([len(seqs) for seqs in bad_kept], dtype=np.int64)
    return ReplayResult(tuple(decisions), _read_only(bad_frames), _read_only(bad_frames_kept))


# --- 3. Comparing with the log (D4) ---------------------------------------------------


def _held_back(decision: Decision) -> bool:
    """Return whether an alerted hold held this raising call back (only BACKSTOP raises)."""
    return decision.context == "alerted hold" and decision.fault_class is not FaultClass.BACKSTOP


def _compare_warnings(run: RecordedRun, result: ReplayResult) -> list[str]:
    """D4 (a): the warning events the replay rebuilds against those logged."""
    # The session logs the warnings of every call that passed, with RunLog's own code.
    episodes = WarningEpisodes()
    replayed: dict[int, list[tuple]] = defaultdict(list)
    for decision in result.decisions:
        if decision.fault_class is None:
            for change in episodes.update(decision.warnings):
                replayed[decision.cycle].append(
                    (change.kind, change.joint, change.text, change.cycles)
                )
    # close() ends the open warnings; a crashed run never called it (pre-check note 2).
    if run.run["ended_utc"] is not None:
        for change in episodes.finish():
            replayed[len(run.readings)].append(
                (change.kind, change.joint, change.text, change.cycles)
            )
    logged: dict[int, list[tuple]] = defaultdict(list)
    for event in run.events:
        if event.kind in ("warning_start", "warning_end"):
            logged[event.cycle].append((event.kind, event.joint, event.message, event.cycles))

    mismatches = []
    for cycle in sorted(set(replayed) | set(logged)):
        if replayed[cycle] != logged[cycle]:
            mismatches.append(
                f"cycle {cycle}: warning events differ: the replay's {replayed[cycle]}, "
                f"the log's {logged[cycle]}"
            )
    return mismatches


def _compare_gate_faults(
    run: RecordedRun, result: ReplayResult, explained: dict[int, int]
) -> list[str]:
    """D4 (b): each raising check_state call is the start of a fault event in its cycle.

    ``explained`` receives, per event index, how many leading lines the replay rebuilt.
    """
    fault_events: dict[int, list[int]] = defaultdict(list)
    for index, event in enumerate(run.events):
        if event.kind == "fault":
            fault_events[event.cycle].append(index)

    mismatches = []
    for decision in result.decisions:
        if decision.context == "startup" or decision.fault_class is None:
            continue
        # _Move.judge lists check_state's faults first, before any other check's lines
        # in the same event (pre-check note 4).
        reasons = list(decision.reasons)
        matching = []
        for index in fault_events[decision.cycle]:
            lines = _fault_lines(run.events[index])
            if lines is not None and lines[: len(reasons)] == reasons:
                matching.append(index)
        label = (
            f"cycle {decision.cycle} ({decision.context}): "
            f"the replay's {decision.fault_class.value}"
        )
        if _held_back(decision):
            # Only a state notice may follow it in the log, never a fault event.
            if matching:
                mismatches.append(f"{label} is held back in an alerted hold, but was logged")
            continue
        if not matching:
            mismatches.append(f"{label} ({'; '.join(reasons)}) starts no fault event of that cycle")
            continue
        index = matching[0]
        logged_class = run.events[index].fault_class
        # The logged class is the most severe of the whole cycle, so at least as severe.
        if logged_class not in SEVERITY_ORDER or SEVERITY_ORDER.index(
            logged_class
        ) > SEVERITY_ORDER.index(decision.fault_class):
            mismatches.append(f"{label} was logged as the less severe {logged_class.value}")
        explained[index] = len(reasons)
    return mismatches


def _compare_startups(run: RecordedRun, result: ReplayResult, read_whole: set[int]) -> list[str]:
    """D4 (c): each startup accepted or refused as logged, for the same reasons.

    ``read_whole`` receives the index of each startup's event, compared here as a whole.
    """
    startup_decisions = {d.cycle: d for d in result.decisions if d.context == "startup"}
    mismatches = []
    for startup in _startups(run):
        decision = startup_decisions.get(startup.last)
        lines = _refusal_lines(run.events[startup.event_index])
        read_whole.add(startup.event_index)
        where = f"cycle {startup.last}: the startup of cycles {startup.first}-{startup.last}"
        if decision is None:
            continue  # refused for a failed read; replay_run checked its one line
        if lines is None:
            # Accepted (Enable or ClearLatch): the replay's consensus must pass too.
            if decision.fault_class is not None:
                mismatches.append(
                    f"{where} was accepted, but the replay's consensus refused it: "
                    f"{'; '.join(decision.reasons)}"
                )
        elif decision.fault_class is not None:
            expected = [
                f"startup consensus ({decision.fault_class.value}): {reason}"
                for reason in decision.reasons
            ]
            if lines != expected:
                mismatches.append(
                    f"{where} was refused for {lines}, the replay refuses it for {expected}"
                )
        else:
            # The consensus passed: the refusal came from another check (pre-check note 1).
            for line in lines:
                if not any(form.fullmatch(line) for form in _STARTUP_OTHER_LINES):
                    mismatches.append(
                        f"{where} passed the replay's consensus, but was refused for: {line!r}"
                    )
    return mismatches


def _unexplained_lines(
    run: RecordedRun, explained: dict[int, int], read_whole: set[int]
) -> list[str]:
    """D4 (d): every fault line the replay did not rebuild must come from another check."""
    mismatches = []
    for index, event in enumerate(run.events):
        if event.kind != "fault" or index in read_whole:
            continue
        where = f"cycle {event.cycle}"
        if event.fault_class is None:
            if not any(form.fullmatch(event.message) for form in _UNCLASSED_FAULTS):
                mismatches.append(
                    f"{where}: a fault event the replay cannot explain: {event.message!r}"
                )
            continue
        refusal = _refusal_lines(event)
        if refusal is not None:
            # A refused Enable with no startup reading logged: its first read failed.
            if not all(_READ_FAILED.fullmatch(line) for line in refusal):
                mismatches.append(f"{where}: a refusal the replay cannot explain: {refusal}")
            continue
        lines = _fault_lines(event)
        if lines is None:
            mismatches.append(f"{where}: a fault event of unknown layout: {event.message!r}")
            continue
        # A refused goal or path comes before anything is sent and holds only the gate's
        # refusal lines (commands.move_joints, supervisor._take); the other classes hold
        # the other checks' lines after those the replay rebuilt.
        if event.fault_class is FaultClass.REFUSED:
            forms = _REFUSED_LINES
        else:
            forms = _OTHER_CHECK_LINES
        for line in lines[explained.get(index, 0) :]:
            if not any(form.fullmatch(line) for form in forms):
                mismatches.append(f"{where}: a fault line the replay cannot explain: {line!r}")
    return mismatches


def compare_with_log(run: RecordedRun, result: ReplayResult) -> tuple[str, ...]:
    """Check the rebuilt decisions against the run's events (D4).

    Returns
    -------
    tuple of str
        One line per mismatch, in the order (a) warnings, (b) the gate's faults, (c)
        startups, (d) unexplained fault lines; empty if the replay reproduces the run.
    """
    explained: dict[int, int] = {}  # event index -> leading lines the replay rebuilt
    read_whole: set[int] = set()  # event indices compared as a whole (startups)
    mismatches = _compare_warnings(run, result)
    mismatches += _compare_gate_faults(run, result, explained)
    mismatches += _compare_startups(run, result, read_whole)
    mismatches += _unexplained_lines(run, explained, read_whole)
    return tuple(mismatches)


# --- 4. The report (D6, D7) -----------------------------------------------------------


def replay_report(
    run: RecordedRun, result: ReplayResult, mismatches: tuple[str, ...] | None
) -> str:
    """Write the replay's report, its provenance first (D6 option a, D7).

    ``mismatches`` is None if the comparison was not run. Raises RunLogError if git
    cannot name this code's commit.
    """
    row = run.run
    commit, dirty = code_version()
    lines = [f"hivelab replay of {run.path}"]
    if row["ended_utc"] is None:
        lines.append(
            f"run {row['run_id']}, started {row['started_utc']}: the run has no end "
            "(it crashed, or is still being written)"
        )
    else:
        lines.append(
            f"run {row['run_id']}, started {row['started_utc']}, ended "
            f"{row['ended_utc']} ({row['end_reason']}); backend {row['backend']}"
        )
    run_dirty = bool(row["git_dirty"])
    lines.append(
        f"the run's code: {row['git_commit']} (uncommitted changes: {'yes' if run_dirty else 'no'})"
    )
    lines.append(f"this code:      {commit} (uncommitted changes: {'yes' if dirty else 'no'})")
    if commit != row["git_commit"] or dirty or run_dirty:
        lines.append(
            "the code differs from the run's: a mismatch may come from the code or the run"
        )
    lines.append(f"limits: the run's own text, sha256 {row['limits_sha256']} (checked)")

    counts: dict[str, int] = defaultdict(int)
    for decision in result.decisions:
        counts[decision.context] += 1
    per_context = ", ".join(f"{context} {n}" for context, n in counts.items())
    lines.append(f"{len(run.readings)} readings, {len(result.decisions)} decisions ({per_context})")

    faults = [d for d in result.decisions if d.fault_class is not None]
    lines.append(f"the feedback gate's faults and refusals: {len(faults)}")
    for decision in faults:
        note = " (held back in an alerted hold)" if _held_back(decision) else ""
        lines.append(
            f"  cycle {decision.cycle}, {decision.context}: {decision.fault_class.value}{note}"
        )
        lines += [f"    - {reason}" for reason in decision.reasons]

    # A later call may report the same frame again, so these are not all lost.
    dropped = [d for d in faults if d.warnings]
    lines.append(
        f"warnings a raising call did not return (05b D7a): {sum(len(d.warnings) for d in dropped)}"
    )
    for decision in dropped:
        lines += [f"  cycle {decision.cycle}: {warning}" for warning in decision.warnings]
    lines.append(
        f"distinct bad frames per joint: {result.bad_frames.tolist()}; counted in the "
        f"session's histories: {result.bad_frames_kept.tolist()}"
    )

    if mismatches is None:
        lines.append("not compared with the log")
    elif mismatches:
        lines.append(f"the replay does NOT reproduce the run: {len(mismatches)} mismatch(es)")
        lines += [f"  - {mismatch}" for mismatch in mismatches]
    else:
        lines.append("the replay reproduces the run: every decision matches the log")
    return "\n".join(lines)
