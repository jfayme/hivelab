"""The run log: every reading, command and decision of one run, in one SQLite file.

Sub-plan 08a, D1-D3, building decisions D11 (Option A) and D12 of sub-plan 05b. A run
records its inputs, not its decisions: ``check_state`` is pure, so the recorded readings
and limits rebuild every decision (``hivelab replay``, ``replay.py``, sub-plan 09b). The file
``<runs_dir>/<run_id>/run.sqlite`` holds four tables:

- ``run``, one row: the provenance, written before ``RunLog()`` returns (git commit and
  status, the limits file's hash and text, the hashes of the geometry file and the URDF,
  the backend, the platform, the software versions), then the end time and reason.
- ``readings``, one row per ``log_reading``: ``cycle``, ``read_time_s``, then the six
  values of each ``JointState`` array, ``q_rad_1`` to ``fault_flags_6`` (38 columns).
- ``commands``, one row per call to the arm: ``cycle``, ``send_time_s``, ``kind``, then
  the six values of ``q_rad``, ``dq_rad_s`` and ``tau_ff_nm`` (21 columns).
- ``events``: a warning when it starts and when it ends (with how many cycles it lasted),
  each fault, state change, move start and end, and each request to the session.

SQLite stores a NaN float as NULL. In ``readings``, NULL therefore means NaN (a motor
that has never reported reads NaN): read it back as NaN. Infinity is stored as itself.
Command arrays are always finite, so in ``commands`` NULL means the array is not part of
that call (all three for a stop, the angles and speeds for ``enable``).

The control loop never waits for the disk (D1, D3): each ``log_*`` call checks its
arguments, turns the row into plain numbers and puts it on a queue. A writer thread
inserts the rows and commits once per ``commit_period_s``. WAL mode with
``synchronous=FULL`` makes each commit durable, so a crash or a power cut leaves a
consistent file that lacks at most the rows since the last commit. A writer failure is
never raised inside the loop: ``check_healthy`` reports it (D2), and ``move_joints`` turns
it into ``STOP_AND_ALERT``, so the arm never moves unrecorded.
"""

import collections
import contextlib
import dataclasses
import datetime
import hashlib
import importlib.metadata
import json
import math
import platform
import queue
import re
import sqlite3
import subprocess
import threading
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np

from hivelab.arm.backend import FaultClass, JointState, checked_joint_array, checked_real
from hivelab.constants import JOINT_NAMES, N_JOINTS, RUNLOG_COMMIT_PERIOD_S
from hivelab.robot.model import URDF_PATH
from hivelab.safety.limits import RobotLimits

# git runs in the repository, three folders above this file (src/hivelab/runlog.py), not
# in the run's directory, which tests place outside the repository.
_REPO_ROOT = Path(__file__).resolve().parents[2]
_GEOMETRY_PATH = _REPO_ROOT / "tests" / "known_answers" / "robot_geometry.csv"

_BACKENDS = ("sim", "motorbridge")
# warning_* come from log_warnings; request is what the operator asked the session (08b D10).
_EVENT_KINDS = ("fault", "state", "move_start", "move_end", "request")

# The arrays each call to the arm carries (ArmBackend): enable sends only the feed-forward
# torque, a stop sends none.
_COMMAND_ARRAYS = {
    "enable": ("tau_ff_nm",),
    "command": ("q_rad", "dq_rad_s", "tau_ff_nm"),
    "stop_hold": (),
    "stop_damp": (),
    "stop_torque_off": (),
}
_COMMAND_ARRAY_ORDER = ("q_rad", "dq_rad_s", "tau_ff_nm")
_READING_FLOATS = ("q_rad", "torque_nm", "temp_c", "age_s")
_READING_INTS = ("seq", "fault_flags")

# Every RobotLimits field a warning can name, to key warnings that stay on (D1).
_LIMIT_FIELDS = frozenset(field.name for field in dataclasses.fields(RobotLimits)) - {
    "sha256",
    "path",
}

# How long the writer waits for a row before it looks at the clock again, in real
# seconds; also how late a commit can be (algorithm-local, not a limit).
_WRITER_POLL_S = 0.01
# How long close() waits for the writer to commit the last rows and stop, in s.
_CLOSE_TIMEOUT_S = 10.0


class RunLogError(RuntimeError):
    """The run log cannot record: its writer died, failed to write, or fell behind."""


def _per_joint(prefix: str) -> list[str]:
    """Name one column per joint, ``q_rad_1`` to ``q_rad_6``."""
    return [f"{prefix}_{joint}" for joint in range(1, N_JOINTS + 1)]


def _table_columns() -> dict[str, list[str]]:
    """Return each table's columns, with their SQLite types, in order (D11)."""
    readings = ["cycle INTEGER NOT NULL", "read_time_s REAL NOT NULL"]
    for name in _READING_FLOATS:
        readings += [f"{column} REAL" for column in _per_joint(name)]  # NULL is NaN
    for name in _READING_INTS:
        readings += [f"{column} INTEGER NOT NULL" for column in _per_joint(name)]
    commands = ["cycle INTEGER NOT NULL", "send_time_s REAL NOT NULL", "kind TEXT NOT NULL"]
    for name in _COMMAND_ARRAY_ORDER:
        commands += [f"{column} REAL" for column in _per_joint(name)]  # NULL: not sent
    events = [
        "cycle INTEGER NOT NULL",
        "read_time_s REAL NOT NULL",
        "wall_time_utc TEXT NOT NULL",
        "kind TEXT NOT NULL",
        "joint TEXT",
        "fault_class TEXT",
        "message TEXT NOT NULL",
        "cycles INTEGER",
    ]
    run = [
        "run_id TEXT NOT NULL",
        "started_utc TEXT NOT NULL",
        "ended_utc TEXT",  # NULL until close(): a run that crashed has no end
        "end_reason TEXT",
        "git_commit TEXT NOT NULL",
        "git_dirty INTEGER NOT NULL",  # 1 if a tracked file differs from the commit
        "git_status TEXT NOT NULL",
        "limits_sha256 TEXT NOT NULL",
        "limits_csv TEXT NOT NULL",
        "geometry_sha256 TEXT NOT NULL",
        "urdf_sha256 TEXT NOT NULL",
        "backend TEXT NOT NULL",
        "platform TEXT NOT NULL",
        "versions TEXT NOT NULL",  # JSON
    ]
    return {"run": run, "readings": readings, "commands": commands, "events": events}


def _insert_sql(table: str, columns: list[str]) -> str:
    """Return the INSERT statement for every column of a table."""
    names = [column.split()[0] for column in columns]
    return f"INSERT INTO {table} ({', '.join(names)}) VALUES ({', '.join('?' * len(names))})"


_COLUMNS = _table_columns()
_INSERT_READING = _insert_sql("readings", _COLUMNS["readings"])
_INSERT_COMMAND = _insert_sql("commands", _COLUMNS["commands"])
_INSERT_EVENT = _insert_sql("events", _COLUMNS["events"])


def _utc_now() -> datetime.datetime:
    """Return the current UTC time (one function, so a test can fix it)."""
    return datetime.datetime.now(datetime.UTC)


def _insert_row(connection: sqlite3.Connection, sql: str, values: tuple) -> None:
    """Insert one queued row: the writer's only insert, so a test can make it fail."""
    connection.execute(sql, values)


def _git(*args: str) -> str:
    """Return the output of one git command in the repository; RunLogError if it fails."""
    try:
        completed = subprocess.run(
            ["git", *args], cwd=_REPO_ROOT, capture_output=True, encoding="utf-8", check=True
        )
    except (OSError, subprocess.CalledProcessError) as error:
        raise RunLogError(f"cannot record git {' '.join(args)}: {error}") from error
    return completed.stdout


def _file_bytes(path: Path) -> bytes:
    """Read a provenance file; RunLogError if it cannot be read."""
    try:
        return Path(path).read_bytes()
    except OSError as error:
        raise RunLogError(f"cannot read {path} for the run's provenance: {error}") from error


def _versions() -> str:
    """Return the versions of the run's software as JSON text."""
    # Each package is looked up by its installed distribution name. Pinocchio's is "pin"
    # (checked in the hivelab environment, conda-forge): looking up "pinocchio" finds none.
    distributions = {
        "numpy": "numpy",
        "pinocchio": "pin",
        "motorbridge": "motorbridge",
        "hivelab": "hivelab",
    }
    versions = {"python": platform.python_version(), "sqlite": sqlite3.sqlite_version}
    for name, distribution in distributions.items():
        try:
            versions[name] = importlib.metadata.version(distribution)
        except importlib.metadata.PackageNotFoundError:
            # A fact about this run, not a fallback: the package is absent here.
            versions[name] = "not installed"
    return json.dumps(versions, sort_keys=True)


def code_version() -> tuple[str, bool]:
    """Return this code's git commit, and whether a tracked file differs from it.

    The run row records it, and the replay compares it with the run's (sub-plan 09b,
    D6). Raises RunLogError if git cannot be run.
    """
    commit = _git("rev-parse", "HEAD").strip()
    dirty = _git("status", "--porcelain", "--untracked-files=no").strip() != ""
    return commit, dirty


def _provenance(limits: RobotLimits, backend: str) -> dict[str, object]:
    """Gather the run row's provenance columns (D1); RunLogError if any is missing."""
    limits_bytes = _file_bytes(limits.path)
    limits_sha256 = hashlib.sha256(limits_bytes).hexdigest()
    # The limits in use must be the file's: a file edited since load_limits() would record
    # values the run did not use.
    if limits_sha256 != limits.sha256:
        raise RunLogError(
            f"{limits.path} changed since it was loaded: sha256 {limits_sha256}, "
            f"loaded {limits.sha256}"
        )
    git_commit, git_dirty = code_version()
    return {
        "git_commit": git_commit,
        "git_dirty": int(git_dirty),
        "git_status": _git("status", "--porcelain"),
        "limits_sha256": limits_sha256,
        # The raw text, so it encodes back to exactly the bytes that were hashed.
        "limits_csv": limits_bytes.decode("utf-8"),
        "geometry_sha256": hashlib.sha256(_file_bytes(_GEOMETRY_PATH)).hexdigest(),
        "urdf_sha256": hashlib.sha256(_file_bytes(URDF_PATH)).hexdigest(),
        "backend": backend,
        "platform": platform.platform(),
        "versions": _versions(),
    }


def _warning_key(text: str) -> tuple[str | None, str]:
    """Key a warning by its joint and the last limit field it names, else its text (D1)."""
    words = re.findall(r"[A-Za-z0-9_]+", text)
    joint = words[0] if words and words[0] in JOINT_NAMES else None
    field = text  # a warning that names no field is keyed by its whole text
    for word in words:
        if word in _LIMIT_FIELDS:
            field = word
    return joint, field


@dataclasses.dataclass
class _OpenWarning:
    """A warning that is on: its joint, its latest text, and the cycles it has lasted."""

    joint: str | None
    text: str
    cycles: int


@dataclasses.dataclass(frozen=True)
class WarningChange:
    """A warning that started or ended: one ``warning_start`` or ``warning_end`` event."""

    kind: str  # "warning_start" or "warning_end"
    joint: str | None
    text: str  # the first text when it starts, the latest when it ends
    cycles: int | None  # the cycles it lasted, on warning_end only


class WarningEpisodes:
    """Turn each cycle's warnings into episodes that start and end (D1).

    A warning is keyed by its joint (its first word) and the last limit field its text
    names, so a motor at 76 °C for an hour is one episode, however its text changes.
    ``RunLog`` logs the changes; the replay (sub-plan 09b, D4) rebuilds them with this
    same code, so the two cannot group warnings differently.
    """

    def __init__(self) -> None:
        self._open: dict[tuple[str | None, str], _OpenWarning] = {}

    def update(self, warnings: tuple[str, ...]) -> list[WarningChange]:
        """Take one cycle's warnings; return the episodes that ended, then those that started."""
        now_on = {_warning_key(text): text for text in warnings}
        changes = []
        # A warning that is no longer returned ends, with the cycles it lasted.
        for key in list(self._open):
            if key not in now_on:
                ended = self._open.pop(key)
                changes.append(WarningChange("warning_end", ended.joint, ended.text, ended.cycles))
        # One returned again lasts one more cycle; a new one starts.
        for key, text in now_on.items():
            if key in self._open:
                self._open[key].text = text
                self._open[key].cycles += 1
            else:
                self._open[key] = _OpenWarning(joint=key[0], text=text, cycles=1)
                changes.append(WarningChange("warning_start", key[0], text, None))
        return changes

    def finish(self) -> list[WarningChange]:
        """End every open episode, at the end of a run; return the ends."""
        changes = [
            WarningChange("warning_end", ended.joint, ended.text, ended.cycles)
            for ended in self._open.values()
        ]
        self._open.clear()
        return changes


@dataclasses.dataclass(frozen=True)
class _Close:
    """The writer's last item: write the end of the run, commit and stop."""

    ended_utc: str
    end_reason: str


class RunLog:
    """One run's SQLite log, ``<runs_dir>/<run_id>/run.sqlite`` (D11).

    The run's provenance is written before the constructor returns. Then call
    ``log_reading`` once per cycle (it starts the cycle), ``log_warnings`` once per
    cycle, ``log_command`` for every call to the arm and ``log_event`` for faults, state
    changes and moves; ``check_healthy`` every cycle; ``close`` at the end. Also a
    context manager: on leaving, ``close("closed")``, or ``close("exception: <type>")``
    if an exception is leaving.

    The provenance describes the limits file: a ``RobotLimits`` changed with
    ``dataclasses.replace`` (in tests) keeps the file's hash, not its own values.

    Parameters
    ----------
    runs_dir : Path
        Folder that holds the runs: ``data/runs/`` for real runs, a temporary folder in
        tests. Created if missing.
    backend : {"sim", "motorbridge"}
        The arm backend of the run.
    limits : RobotLimits
        The limits in use, from ``load_limits``; its file must be unchanged since.
    clock : callable, default time.monotonic
        Host time in s, for the commit period and the writer lag.
    commit_period_s : float, default RUNLOG_COMMIT_PERIOD_S
        Time between commits, in s, by ``clock``.

    Attributes
    ----------
    run_id : str
        The UTC start time, ``YYYYMMDDTHHMMSS_ffffffZ``.
    path : Path
        The SQLite file.

    Raises
    ------
    RunLogError
        If the run's folder already exists (a run is never overwritten), git cannot be
        run, a provenance file cannot be read, the limits file changed since it was
        loaded, or the file cannot be created.
    TypeError, ValueError
        If an argument has the wrong type or value.
    """

    def __init__(
        self,
        runs_dir: Path,
        *,
        backend: str,
        limits: RobotLimits,
        clock: Callable[[], float] = time.monotonic,
        commit_period_s: float = RUNLOG_COMMIT_PERIOD_S,
    ) -> None:
        if not isinstance(runs_dir, Path):
            raise TypeError(f"runs_dir must be a Path, got {type(runs_dir).__name__}")
        if backend not in _BACKENDS:
            raise ValueError(f"backend must be one of {_BACKENDS}, got {backend!r}")
        if not isinstance(limits, RobotLimits):
            raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
        if not callable(clock):
            raise TypeError(f"clock must be callable, got {clock!r}")
        commit_period_s = checked_real("commit_period_s", commit_period_s)
        if commit_period_s <= 0:
            raise ValueError(f"commit_period_s must be positive, got {commit_period_s!r}")

        # Provenance first: a run that cannot say what produced it leaves nothing behind.
        started = _utc_now()
        provenance = _provenance(limits, backend)
        self.run_id = started.strftime("%Y%m%dT%H%M%S_%fZ")
        run_dir = runs_dir / self.run_id
        try:
            run_dir.mkdir(parents=True, exist_ok=False)
        except FileExistsError as error:
            raise RunLogError(f"{run_dir} already exists: a run is never overwritten") from error
        self.path = run_dir / "run.sqlite"
        self._create_file({"run_id": self.run_id, "started_utc": started.isoformat(), **provenance})

        self._limits = limits
        self._clock = clock
        self._commit_period_s = commit_period_s
        self._cycle = 0  # 0 until the first reading
        self._warning_episodes = WarningEpisodes()
        self._last_warnings_time_s = math.nan
        self._closed = False
        # Rows wait on the queue; the clock time each was queued at waits in the same
        # order in _queued_times until its row is committed, for the lag (D2).
        self._queue: queue.SimpleQueue = queue.SimpleQueue()
        self._queued_times: collections.deque[float] = collections.deque()
        self._lock = threading.Lock()
        self._writer_error: Exception | None = None
        self._writer = threading.Thread(
            target=self._write_loop, name="hivelab-runlog-writer", daemon=True
        )
        self._writer.start()

    def _create_file(self, run_row: dict[str, object]) -> None:
        """Create the file in WAL mode with the four tables, and write the run row."""
        try:
            with contextlib.closing(sqlite3.connect(self.path)) as connection:
                mode = connection.execute("PRAGMA journal_mode=WAL").fetchone()[0]
                if mode != "wal":
                    raise RunLogError(f"{self.path}: SQLite refused WAL mode (got {mode!r})")
                connection.execute("PRAGMA synchronous=FULL")
                for table, columns in _COLUMNS.items():
                    connection.execute(f"CREATE TABLE {table} ({', '.join(columns)})")
                names = ", ".join(run_row)
                placeholders = ", ".join("?" * len(run_row))
                connection.execute(
                    f"INSERT INTO run ({names}) VALUES ({placeholders})", tuple(run_row.values())
                )
                connection.commit()
        except sqlite3.Error as error:
            raise RunLogError(f"cannot create {self.path}: {error}") from error

    # --- Logging, called from the control loop: check, convert, queue (D3) ----------

    def log_reading(self, state: JointState) -> int:
        """Log one reading and start a new cycle; return its number (the first is 1).

        Raises
        ------
        TypeError
            If ``state`` is not a ``JointState``.
        RunLogError
            If the log is closed.
        """
        if not isinstance(state, JointState):
            raise TypeError(f"state must be a JointState, got {type(state).__name__}")
        self._check_open()
        self._cycle += 1
        # tolist() gives Python floats and ints; a NaN float is stored as NULL.
        values = [self._cycle, state.read_time_s]
        for name in (*_READING_FLOATS, *_READING_INTS):
            values += getattr(state, name).tolist()
        self._put(_INSERT_READING, values)
        return self._cycle

    def log_command(
        self,
        kind: str,
        send_time_s: float,
        q_rad: np.ndarray | None = None,
        dq_rad_s: np.ndarray | None = None,
        tau_ff_nm: np.ndarray | None = None,
    ) -> None:
        """Log one call to the arm, in the current cycle.

        Parameters
        ----------
        kind : {"enable", "command", "stop_hold", "stop_damp", "stop_torque_off"}
            The call. ``enable`` carries ``tau_ff_nm`` only, ``command`` all three
            arrays, a stop none.
        send_time_s : float
            Host time of the call, in s.
        q_rad, dq_rad_s, tau_ff_nm : array_like of shape (6,), optional
            What was sent: finite, in rad, rad/s and N·m.

        Raises
        ------
        TypeError, ValueError
            If an argument is malformed, an array the call carries is missing or not
            finite, or an array it does not carry is given.
        RunLogError
            If the log is closed.
        """
        if kind not in _COMMAND_ARRAYS:
            raise ValueError(f"kind must be one of {tuple(_COMMAND_ARRAYS)}, got {kind!r}")
        send_time_s = checked_real("send_time_s", send_time_s)
        given = {"q_rad": q_rad, "dq_rad_s": dq_rad_s, "tau_ff_nm": tau_ff_nm}
        values = [self._cycle, send_time_s, kind]
        for name in _COMMAND_ARRAY_ORDER:
            if name not in _COMMAND_ARRAYS[kind]:
                if given[name] is not None:
                    raise ValueError(f"kind {kind!r} carries no {name}")
                values += [None] * N_JOINTS
                continue
            if given[name] is None:
                raise ValueError(f"kind {kind!r} needs {name}")
            array = checked_joint_array(name, given[name], finite=True)
            values += array.tolist()
        self._check_open()
        self._put(_INSERT_COMMAND, values)

    def log_warnings(self, read_time_s: float, warnings: tuple[str, ...]) -> None:
        """Log this cycle's warnings, as events only when one starts or ends (D1).

        Call it once per cycle, with an empty tuple when nothing is wrong. A warning is
        keyed by its joint (its first word) and the last limit field its text names, so
        a motor at 76 °C for an hour gives one ``warning_start`` and one ``warning_end``,
        the end with the number of cycles the warning lasted.

        Parameters
        ----------
        read_time_s : float
            Host time of the reading the warnings come from, in s.
        warnings : tuple of str
            The warnings of ``check_state`` or ``start_feedback``.

        Raises
        ------
        TypeError, ValueError
            If an argument is malformed.
        RunLogError
            If the log is closed.
        """
        read_time_s = checked_real("read_time_s", read_time_s)
        if not isinstance(warnings, tuple):
            raise TypeError(f"warnings must be a tuple of str, got {type(warnings).__name__}")
        for text in warnings:
            if not isinstance(text, str):
                raise TypeError(f"each warning must be a str, got {text!r}")
        self._check_open()

        for change in self._warning_episodes.update(warnings):
            self._put_event(
                read_time_s, change.kind, change.text, joint=change.joint, cycles=change.cycles
            )
        self._last_warnings_time_s = read_time_s

    def log_event(
        self,
        kind: str,
        read_time_s: float,
        message: str,
        *,
        joint: str | None = None,
        fault_class: FaultClass | None = None,
    ) -> None:
        """Log one event in the current cycle: a fault, a state, a move, or a request.

        Parameters
        ----------
        kind : {"fault", "state", "move_start", "move_end", "request"}
            The event.
        read_time_s : float
            Host time of the reading the event belongs to, in s.
        message : str
            What happened; for a fault, every reason.
        joint : str, optional
            One of ``JOINT_NAMES``, if the event concerns one joint.
        fault_class : FaultClass, optional
            The class of a fault.

        Raises
        ------
        TypeError, ValueError
            If an argument is malformed.
        RunLogError
            If the log is closed.
        """
        if kind not in _EVENT_KINDS:
            raise ValueError(f"kind must be one of {_EVENT_KINDS}, got {kind!r}")
        read_time_s = checked_real("read_time_s", read_time_s)
        if not isinstance(message, str):
            raise TypeError(f"message must be a str, got {type(message).__name__}")
        if joint is not None and joint not in JOINT_NAMES:
            raise ValueError(f"joint must be one of {JOINT_NAMES} or None, got {joint!r}")
        if fault_class is not None and not isinstance(fault_class, FaultClass):
            raise TypeError(f"fault_class must be a FaultClass or None, got {fault_class!r}")
        self._check_open()
        self._put_event(read_time_s, kind, message, joint=joint, fault_class=fault_class)

    def _put_event(
        self,
        read_time_s: float,
        kind: str,
        message: str,
        *,
        joint: str | None = None,
        fault_class: FaultClass | None = None,
        cycles: int | None = None,
    ) -> None:
        """Queue one events row in the current cycle."""
        class_value = None if fault_class is None else fault_class.value
        values = [self._cycle, read_time_s, _utc_now().isoformat(), kind, joint, class_value]
        self._put(_INSERT_EVENT, [*values, message, cycles])

    def _put(self, sql: str, values: list) -> None:
        """Queue one row with the clock time it was queued at, in the same order (D2)."""
        with self._lock:
            self._queued_times.append(self._clock())
            self._queue.put((sql, tuple(values)))

    def _check_open(self) -> None:
        """Raise RunLogError if the log is closed: a row logged then would be lost."""
        if self._closed:
            raise RunLogError(f"the run log {self.path} is closed")

    # --- Health and end of the run (D2, D3) ------------------------------------------

    def check_healthy(self) -> None:
        """Raise RunLogError unless the writer is running, has not failed, and keeps up.

        Keeping up: the oldest row not yet committed was queued at most
        ``runlog_writer_lag_max_s`` ago, by ``clock`` (inclusive).

        Raises
        ------
        RunLogError
            If the log is closed, the writer failed or stopped, or it is too far behind.
        """
        self._check_open()
        if self._writer_error is not None:
            raise RunLogError(
                f"the run log writer failed: {self._writer_error!r}"
            ) from self._writer_error
        if not self._writer.is_alive():
            raise RunLogError("the run log writer thread is not running")
        with self._lock:
            oldest_s = self._queued_times[0] if self._queued_times else None
        if oldest_s is not None:
            lag_s = self._clock() - oldest_s
            lag_max_s = self._limits.runlog_writer_lag_max_s
            # Written so that a NaN lag (a NaN clock) fails closed too (08a MINOR 2).
            if not lag_s <= lag_max_s:
                raise RunLogError(
                    f"the oldest uncommitted row was queued {lag_s!r} s ago, not within "
                    f"runlog_writer_lag_max_s {lag_max_s!r}"
                )

    def close(self, end_reason: str) -> None:
        """End the open warnings, write the end of the run, commit everything and stop.

        Parameters
        ----------
        end_reason : str
            Why the run ended, recorded in the run row.

        Raises
        ------
        RunLogError
            If the log was already closed, the writer had failed (then the end of the
            run is not recorded), or the writer did not finish in time.
        TypeError, ValueError
            If ``end_reason`` is not a non-blank str.
        """
        if not isinstance(end_reason, str):
            raise TypeError(f"end_reason must be a str, got {type(end_reason).__name__}")
        if end_reason.strip() == "":
            raise ValueError("end_reason must not be blank")
        self._check_open()

        # The warnings still on end with the run, after the cycles they lasted.
        for change in self._warning_episodes.finish():
            self._put_event(
                self._last_warnings_time_s,
                change.kind,
                change.text,
                joint=change.joint,
                cycles=change.cycles,
            )
        self._closed = True
        self._queue.put(_Close(ended_utc=_utc_now().isoformat(), end_reason=end_reason))
        self._writer.join(timeout=_CLOSE_TIMEOUT_S)

        if self._writer_error is not None:
            raise RunLogError(
                f"the run log writer failed: {self._writer_error!r}"
            ) from self._writer_error
        if self._writer.is_alive():
            raise RunLogError(f"the run log writer did not finish within {_CLOSE_TIMEOUT_S} s")

    def __enter__(self) -> "RunLog":
        """Return the log itself."""
        return self

    def __exit__(self, exc_type: type | None, exc: BaseException | None, tb: object) -> None:
        """Close the log unless already closed, naming the exception that is leaving."""
        if self._closed:
            return
        self.close("closed" if exc_type is None else f"exception: {exc_type.__name__}")

    # --- The writer thread (D1, D3) ---------------------------------------------------

    def _write_loop(self) -> None:
        """Run the writer; keep its error for check_healthy and close (D3)."""
        # An exception in a thread would only be printed. Kept here, it makes the next
        # check_healthy() raise, so the move stops instead of running unrecorded.
        try:
            self._write_until_closed()
        except Exception as error:
            self._writer_error = error

    def _write_until_closed(self) -> None:
        """Insert queued rows as they come; commit once per commit period and at the end."""
        with contextlib.closing(sqlite3.connect(self.path)) as connection:
            # synchronous is set per connection: FULL makes each commit survive a power cut.
            connection.execute("PRAGMA synchronous=FULL")
            last_commit_s = self._clock()
            uncommitted = 0
            while True:
                try:
                    item = self._queue.get(timeout=_WRITER_POLL_S)
                except queue.Empty:
                    item = None

                if isinstance(item, _Close):
                    connection.execute(
                        "UPDATE run SET ended_utc = ?, end_reason = ?",
                        (item.ended_utc, item.end_reason),
                    )
                    connection.commit()
                    self._mark_committed(uncommitted)
                    return
                if item is not None:
                    sql, values = item
                    _insert_row(connection, sql, values)
                    uncommitted += 1

                if uncommitted > 0 and self._clock() - last_commit_s >= self._commit_period_s:
                    connection.commit()
                    self._mark_committed(uncommitted)
                    uncommitted = 0
                    last_commit_s = self._clock()

    def _mark_committed(self, count: int) -> None:
        """Forget the queue times of the ``count`` oldest rows, now committed."""
        with self._lock:
            for _ in range(count):
                self._queued_times.popleft()
