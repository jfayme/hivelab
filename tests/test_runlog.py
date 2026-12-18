"""Unit, durability, provenance, and health tests for ``hivelab.runlog``."""

import contextlib
import datetime
import hashlib
import importlib.metadata
import json
import math
import shutil
import sqlite3
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest

import hivelab.runlog as runlog_module
from hivelab.arm.backend import FaultClass, JointState
from hivelab.constants import N_JOINTS, RUNLOG_BYTES_PER_S
from hivelab.robot.model import URDF_PATH
from hivelab.runlog import RunLog, RunLogError
from hivelab.safety.limits import LIMITS_PATH, load_limits


class _FakeClock:
    """Deterministic mutable clock advanced explicitly by tests."""

    def __init__(self, now_s: float = 0.0) -> None:
        self.now_s = now_s

    def __call__(self) -> float:
        return self.now_s


def _make_state(
    *,
    q_rad: np.ndarray | list[float] | None = None,
    torque_nm: np.ndarray | list[float] | None = None,
    temp_c: np.ndarray | list[float] | None = None,
    age_s: np.ndarray | list[float] | None = None,
    seq: np.ndarray | list[int] | None = None,
    fault_flags: np.ndarray | list[int] | None = None,
    read_time_s: float = 1.0,
) -> JointState:
    """Build a JointState with finite defaults and optional NaN/inf overrides."""
    return JointState(
        q_rad=np.zeros(N_JOINTS, dtype=float) if q_rad is None else np.asarray(q_rad, dtype=float),
        torque_nm=(
            np.zeros(N_JOINTS, dtype=float)
            if torque_nm is None
            else np.asarray(torque_nm, dtype=float)
        ),
        temp_c=(
            np.full(N_JOINTS, 30.0, dtype=float)
            if temp_c is None
            else np.asarray(temp_c, dtype=float)
        ),
        age_s=(
            np.full(N_JOINTS, 0.01, dtype=float)
            if age_s is None
            else np.asarray(age_s, dtype=float)
        ),
        seq=np.full(N_JOINTS, 1, dtype=np.int64) if seq is None else np.asarray(seq, dtype=int),
        fault_flags=(
            np.zeros(N_JOINTS, dtype=np.int64)
            if fault_flags is None
            else np.asarray(fault_flags, dtype=int)
        ),
        read_time_s=read_time_s,
    )


def _sqlite_nan_to_float(value: object) -> float:
    """Convert SQLite NULL back to NaN, leaving float/inf values exact."""
    return math.nan if value is None else float(value)


def _query_all(db_path: Path, sql: str) -> list[tuple]:
    """Run a read-only query on a separate SQLite connection."""
    with contextlib.closing(sqlite3.connect(db_path)) as con:
        return con.execute(sql).fetchall()


# --- 1. Round trip, schema, NaN/inf, and cycle numbering (D1, D11) ------------


def test_round_trip_readings_commands_nan_and_inf(tmp_path: Path) -> None:
    """Readings and commands round-trip bit-exactly; NULL maps to NaN and inf stays inf."""
    limits = load_limits()
    log = RunLog(tmp_path, backend="sim", limits=limits)

    # Reading 1: unreported motor 6 (NaN floats, +inf age, seq=-1) + -inf temp test on motor 1.
    q1 = np.array([0.1234567890123456, -0.5, 1.25, -0.25, 0.0, math.nan])
    tq1 = np.array([1.25, -2.5, 3.125, -0.125, 0.0, math.nan])
    tc1 = np.array([-math.inf, 35.5, 76.25, 40.0, 25.0, math.nan])
    age1 = np.array([0.008125, 0.01, 0.012, 0.009, 0.011, math.inf])
    seq1 = np.array([10, 11, 12, 13, 14, -1], dtype=np.int64)
    flags1 = np.array([0, 2, 0, 1, 0, 0], dtype=np.int64)
    st1 = _make_state(
        q_rad=q1,
        torque_nm=tq1,
        temp_c=tc1,
        age_s=age1,
        seq=seq1,
        fault_flags=flags1,
        read_time_s=2.5,
    )

    # Reading 2: all finite clean values.
    q2 = np.array([0.2, -0.4, 1.1, -0.2, 0.3, -0.1])
    tq2 = np.array([0.5, 1.5, 2.5, -0.5, 0.1, -0.2])
    tc2 = np.full(N_JOINTS, 31.25)
    age2 = np.full(N_JOINTS, 0.006)
    seq2 = np.array([11, 12, 13, 14, 15, 1], dtype=np.int64)
    flags2 = np.zeros(N_JOINTS, dtype=np.int64)
    st2 = _make_state(
        q_rad=q2,
        torque_nm=tq2,
        temp_c=tc2,
        age_s=age2,
        seq=seq2,
        fault_flags=flags2,
        read_time_s=2.52,
    )

    tau_enable = np.array([0.0, 5.5, -3.25, 0.1, 0.0, 0.0])
    q_cmd = np.array([0.21, -0.41, 1.11, -0.21, 0.31, -0.11])
    dq_cmd = np.array([0.1, -0.2, 0.3, -0.05, 0.02, -0.01])
    tau_cmd = np.array([0.1, 6.2, -3.1, 0.2, -0.1, 0.05])

    assert log.log_reading(st1) == 1
    log.log_command("enable", 2.505, tau_ff_nm=tau_enable)
    assert log.log_reading(st2) == 2
    log.log_command("command", 2.525, q_rad=q_cmd, dq_rad_s=dq_cmd, tau_ff_nm=tau_cmd)
    log.log_command("stop_hold", 2.530)
    log.log_command("stop_damp", 2.531)
    log.log_command("stop_torque_off", 2.532)
    log.close("done")

    # Verify table column counts match D11 (readings 38, commands 21, events 8, run 14).
    assert len(_query_all(log.path, "PRAGMA table_info(readings)")) == 38
    assert len(_query_all(log.path, "PRAGMA table_info(commands)")) == 21
    assert len(_query_all(log.path, "PRAGMA table_info(events)")) == 8
    assert len(_query_all(log.path, "PRAGMA table_info(run)")) == 14

    readings = _query_all(log.path, "SELECT * FROM readings ORDER BY cycle")
    assert len(readings) == 2
    assert readings[0][0] == 1 and readings[0][1] == 2.5
    assert readings[1][0] == 2 and readings[1][1] == 2.52

    # Unpack row 1 and verify NaN <-> NULL, +/-inf, and exact float64/int values.
    r1_floats = np.array([_sqlite_nan_to_float(v) for v in readings[0][2:26]])
    expected_r1_floats = np.concatenate([q1, tq1, tc1, age1])
    np.testing.assert_array_equal(np.isnan(r1_floats), np.isnan(expected_r1_floats))
    finite_or_inf = ~np.isnan(expected_r1_floats)
    np.testing.assert_array_equal(r1_floats[finite_or_inf], expected_r1_floats[finite_or_inf])
    assert list(readings[0][26:32]) == seq1.tolist()
    assert list(readings[0][32:38]) == flags1.tolist()

    # Unpack row 2 completely.
    r2_floats = np.array([float(v) for v in readings[1][2:26]])
    np.testing.assert_array_equal(r2_floats, np.concatenate([q2, tq2, tc2, age2]))
    assert list(readings[1][26:32]) == seq2.tolist()
    assert list(readings[1][32:38]) == flags2.tolist()

    # Verify commands table: cycle numbers, send_time_s, kind, arrays, and NULLs for stops/enable.
    commands = _query_all(log.path, "SELECT * FROM commands ORDER BY rowid")
    assert len(commands) == 5
    assert commands[0][:3] == (1, 2.505, "enable")
    assert commands[0][3:15] == (None,) * 12
    np.testing.assert_array_equal(np.array(commands[0][15:21], dtype=float), tau_enable)

    assert commands[1][:3] == (2, 2.525, "command")
    np.testing.assert_array_equal(np.array(commands[1][3:9], dtype=float), q_cmd)
    np.testing.assert_array_equal(np.array(commands[1][9:15], dtype=float), dq_cmd)
    np.testing.assert_array_equal(np.array(commands[1][15:21], dtype=float), tau_cmd)

    for idx, kind, send_t in [
        (2, "stop_hold", 2.530),
        (3, "stop_damp", 2.531),
        (4, "stop_torque_off", 2.532),
    ]:
        assert commands[idx][:3] == (2, send_t, kind)
        assert commands[idx][3:] == (None,) * 18


# --- 2. Provenance and context manager (D1) -----------------------------------


def test_provenance_written_on_init_and_updated_on_close(tmp_path: Path) -> None:
    """run row holds SHA-256 hashes, limits_csv, git metadata, and 6 versions on init."""
    limits = load_limits()
    log = RunLog(tmp_path, backend="sim", limits=limits)

    # Read from a separate connection BEFORE close(): provenance must already be committed.
    open_rows = _query_all(
        log.path,
        "SELECT run_id, started_utc, ended_utc, end_reason, git_commit, limits_sha256, "
        "limits_csv, geometry_sha256, urdf_sha256, backend, versions FROM run",
    )
    assert len(open_rows) == 1
    row = open_rows[0]
    assert row[0] == log.run_id
    assert row[2] is None and row[3] is None

    repo_root = Path(__file__).resolve().parents[1]
    expected_commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=repo_root, text=True
    ).strip()
    assert row[4] == expected_commit
    assert row[5] == hashlib.sha256(LIMITS_PATH.read_bytes()).hexdigest()
    assert row[6].encode("utf-8") == LIMITS_PATH.read_bytes()
    geometry_path = repo_root / "tests" / "known_answers" / "robot_geometry.csv"
    assert row[7] == hashlib.sha256(geometry_path.read_bytes()).hexdigest()
    assert row[8] == hashlib.sha256(URDF_PATH.read_bytes()).hexdigest()
    assert row[9] == "sim"

    versions = json.loads(row[10])
    assert set(versions) == {"python", "numpy", "pinocchio", "motorbridge", "sqlite", "hivelab"}
    assert all(isinstance(v, str) and v != "" for v in versions.values())

    log.close("finished_cleanly")
    closed_rows = _query_all(log.path, "SELECT ended_utc, end_reason FROM run")
    assert closed_rows[0][0] is not None
    assert closed_rows[0][1] == "finished_cleanly"


def test_versions_reports_not_installed_when_distribution_missing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Missing optional packages record 'not installed' in provenance JSON."""
    real_version = importlib.metadata.version

    def fake_version(dist: str) -> str:
        if dist == "motorbridge":
            raise importlib.metadata.PackageNotFoundError(dist)
        return real_version(dist)

    monkeypatch.setattr(importlib.metadata, "version", fake_version)
    versions = json.loads(runlog_module._versions())
    assert versions["motorbridge"] == "not installed"


def test_context_manager_records_normal_and_exception_exit_and_ends_warnings(
    tmp_path: Path,
) -> None:
    """Exiting a with block closes open warnings and records exit or exception type."""
    limits = load_limits()

    with RunLog(tmp_path, backend="sim", limits=limits) as log_ok:
        log_ok.log_reading(_make_state(read_time_s=1.0))
        log_ok.log_warnings(1.0, ("joint3 temperature 76.0 degC >= motor_temperature_warn_c 75.0",))
    ok_path = log_ok.path
    assert _query_all(ok_path, "SELECT end_reason FROM run") == [("closed",)]
    ev_ok = _query_all(ok_path, "SELECT kind, joint, cycles FROM events ORDER BY rowid")
    assert ev_ok == [("warning_start", "joint3", None), ("warning_end", "joint3", 1)]

    # Distinct timestamp so a second run directory does not collide in the same microsecond.
    with pytest.raises(RuntimeError, match="boom"):
        with RunLog(tmp_path, backend="sim", limits=limits) as log_err:
            log_err.log_reading(_make_state(read_time_s=1.0))
            raise RuntimeError("boom")
    assert _query_all(log_err.path, "SELECT end_reason FROM run") == [("exception: RuntimeError",)]


# --- 3. Refusals (existing dir, modified limits, git error) -------------------


def test_refuses_existing_run_directory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Two runs with the same run_id refuse to overwrite and raise RunLogError."""
    limits = load_limits()
    fixed_time = datetime.datetime(2026, 12, 17, 12, 0, 0, 123456, tzinfo=datetime.UTC)
    monkeypatch.setattr(runlog_module, "_utc_now", lambda: fixed_time)

    first = RunLog(tmp_path, backend="sim", limits=limits)
    assert first.run_id == "20261217T120000_123456Z"
    try:
        with pytest.raises(RunLogError, match="never overwritten"):
            RunLog(tmp_path, backend="sim", limits=limits)
    finally:
        first.close("cleanup")


def test_refuses_limits_modified_after_load_with_no_folder_left_behind(tmp_path: Path) -> None:
    """Modifying the CSV file after load_limits() raises RunLogError without creating a folder."""
    csv_copy = tmp_path / "robot_limits.csv"
    shutil.copyfile(LIMITS_PATH, csv_copy)
    limits = load_limits(csv_copy)
    csv_copy.write_bytes(csv_copy.read_bytes() + b" ")

    runs_dir = tmp_path / "runs"
    with pytest.raises(RunLogError, match="changed since it was loaded"):
        RunLog(runs_dir, backend="sim", limits=limits)
    assert not runs_dir.exists()


def test_refuses_when_git_fails_with_no_folder_left_behind(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """If git cannot run from _REPO_ROOT, RunLog raises RunLogError without leaving a folder."""
    limits = load_limits()
    non_git = tmp_path / "not_a_repo"
    non_git.mkdir()
    monkeypatch.setattr(runlog_module, "_REPO_ROOT", non_git)

    runs_dir = tmp_path / "runs"
    with pytest.raises(RunLogError, match="git"):
        RunLog(runs_dir, backend="sim", limits=limits)
    assert not runs_dir.exists()


# --- 4. Warnings on change and event logging (D1, D11) ------------------------


def test_warnings_on_change_200_cycles_two_joints_bad_frame_and_close(tmp_path: Path) -> None:
    """Sustained 200-cycle warning gives 2 rows; 1-cycle bad frame gives 2; close ends open."""
    limits = load_limits()
    log = RunLog(tmp_path, backend="sim", limits=limits)

    w_j3 = "joint3 temperature 76.0 degC is at or above motor_temperature_warn_c 75.0"
    w_j5 = (
        "joint5 frame 11 is bad and not used (q_rad 0.0425 rad): 1 in a row, "
        "feedback_bad_in_a_row_max 1"
    )
    w_j2 = "joint2 temperature 78.0 degC is at or above motor_temperature_warn_c 75.0"
    w_generic = "custom diagnostic with no joint prefix"

    for idx in range(1, 201):
        t_s = 1.0 + idx * 0.02
        log.log_reading(_make_state(read_time_s=t_s))
        if idx == 1:
            # Start both j3 (76 C) and j5 (1-cycle bad frame).
            log.log_warnings(t_s, (w_j3, w_j5))
        elif idx == 50:
            # Keep j3 on, also turn on j2 and a non-joint generic warning.
            log.log_warnings(t_s, (w_j3, w_j2, w_generic))
        elif idx == 51:
            # Keep j3 and j2 on; generic warning ends here after 1 cycle.
            log.log_warnings(t_s, (w_j3, w_j2))
        else:
            log.log_warnings(t_s, (w_j3, w_j2) if idx > 50 else (w_j3,))

    # Cycle 201: j3 clears after 200 cycles; j2 stays on and must be ended by close().
    log.log_reading(_make_state(read_time_s=1.0 + 201 * 0.02))
    log.log_warnings(1.0 + 201 * 0.02, (w_j2,))
    log.log_event(
        "fault",
        1.0 + 201 * 0.02,
        "joint2 tracking error",
        joint="joint2",
        fault_class=FaultClass.STOP_AND_ALERT,
    )
    log.close("complete")

    events = _query_all(
        log.path,
        "SELECT cycle, kind, joint, fault_class, message, cycles FROM events ORDER BY rowid",
    )
    assert events == [
        (1, "warning_start", "joint3", None, w_j3, None),
        (1, "warning_start", "joint5", None, w_j5, None),
        (2, "warning_end", "joint5", None, w_j5, 1),
        (50, "warning_start", "joint2", None, w_j2, None),
        (50, "warning_start", None, None, w_generic, None),
        (51, "warning_end", None, None, w_generic, 1),
        (201, "warning_end", "joint3", None, w_j3, 200),
        (201, "fault", "joint2", "stop_and_alert", "joint2 tracking error", None),
        (201, "warning_end", "joint2", None, w_j2, 152),
    ]


# --- 5. Writer health, lag threshold, and WAL durability (D2, D3) -------------


def test_writer_insert_failure_raises_in_check_healthy_and_close(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """When _insert_row fails inside the writer, check_healthy() and close() raise RunLogError."""
    limits = load_limits()

    def failing_insert(connection: sqlite3.Connection, sql: str, values: tuple) -> None:
        raise sqlite3.OperationalError("simulated disk full")

    monkeypatch.setattr(runlog_module, "_insert_row", failing_insert)
    log = RunLog(tmp_path, backend="sim", limits=limits)
    log.log_reading(_make_state(read_time_s=1.0))

    # Wait briefly for the background writer thread to pick up the item and fail.
    deadline = time.monotonic() + 2.0
    caught_health = False
    while time.monotonic() < deadline:
        try:
            log.check_healthy()
        except RunLogError as exc:
            assert "failed" in str(exc)
            caught_health = True
            break
        time.sleep(0.02)
    assert caught_health is True

    with pytest.raises(RunLogError, match="failed"):
        log.close("after_failure")


def test_writer_lag_exact_limit_passes_and_above_raises_then_clears_on_commit(
    tmp_path: Path,
) -> None:
    """Oldest uncommitted row age <= writer_lag_max passes; above raises until committed."""
    limits = load_limits()
    fake_clock = _FakeClock(0.0)
    commit_period_s = 10.0 * limits.runlog_writer_lag_max_s
    log = RunLog(
        tmp_path, backend="sim", limits=limits, clock=fake_clock, commit_period_s=commit_period_s
    )

    try:
        log.log_reading(_make_state(read_time_s=1.0))
        # Give the writer a brief moment to consume the row into its uncommitted transaction.
        time.sleep(0.05)

        # Exactly at runlog_writer_lag_max_s -> healthy (inclusive).
        fake_clock.now_s = limits.runlog_writer_lag_max_s
        log.check_healthy()

        # One ULP above -> raises RunLogError naming runlog_writer_lag_max_s.
        fake_clock.now_s = math.nextafter(limits.runlog_writer_lag_max_s, math.inf)
        with pytest.raises(RunLogError, match="runlog_writer_lag_max_s"):
            log.check_healthy()

        # Advance past commit_period_s and wait briefly for the writer thread to commit.
        fake_clock.now_s = commit_period_s + 0.1
        deadline = time.monotonic() + 2.0
        recovered = False
        while time.monotonic() < deadline:
            try:
                log.check_healthy()
                recovered = True
                break
            except RunLogError:
                time.sleep(0.02)
        assert recovered is True
    finally:
        log.close("lag_test_done")


def test_nan_clock_makes_check_healthy_fail_closed(tmp_path: Path) -> None:
    """A NaN reading from clock() fails closed in check_healthy() naming runlog_writer_lag_max_s."""
    limits = load_limits()
    fake_clock = _FakeClock(0.0)
    commit_period_s = 10.0 * limits.runlog_writer_lag_max_s
    log = RunLog(
        tmp_path, backend="sim", limits=limits, clock=fake_clock, commit_period_s=commit_period_s
    )

    try:
        log.log_reading(_make_state(read_time_s=1.0))
        fake_clock.now_s = math.nan
        with pytest.raises(RunLogError, match="runlog_writer_lag_max_s"):
            log.check_healthy()
    finally:
        fake_clock.now_s = 0.0
        log.close("nan_clock_test_done")


def test_stopped_writer_thread_is_reported_by_check_healthy(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A writer thread that stops unexpectedly makes check_healthy() raise RunLogError."""
    limits = load_limits()
    monkeypatch.setattr(RunLog, "_write_until_closed", lambda self: None)
    log = RunLog(tmp_path, backend="sim", limits=limits)
    log._writer.join(timeout=2.0)

    with pytest.raises(RunLogError, match="not running"):
        log.check_healthy()
    log.close("writer_already_stopped")


def test_wal_durability_second_connection_sees_committed_rows_while_open(tmp_path: Path) -> None:
    """With the log open, rows appear to another connection once commit_period_s elapses."""
    limits = load_limits()
    fake_clock = _FakeClock(0.0)
    commit_period_s = 1.0
    log = RunLog(
        tmp_path, backend="sim", limits=limits, clock=fake_clock, commit_period_s=commit_period_s
    )

    try:
        modes = _query_all(log.path, "PRAGMA journal_mode")
        assert modes == [("wal",)]

        for idx in range(5):
            log.log_reading(_make_state(read_time_s=1.0 + idx * 0.02))
        time.sleep(0.05)

        # Before commit_period_s passes, a second reader sees 0 rows.
        assert _query_all(log.path, "SELECT COUNT(*) FROM readings") == [(0,)]

        # Advance the fake clock past commit_period_s and verify all 5 rows appear while open.
        fake_clock.now_s = commit_period_s
        deadline = time.monotonic() + 2.0
        seen = 0
        while time.monotonic() < deadline:
            seen = _query_all(log.path, "SELECT COUNT(*) FROM readings")[0][0]
            if seen == 5:
                break
            time.sleep(0.02)
        assert seen == 5
    finally:
        log.close("wal_test_done")


# --- 6. Argument validation and closed-log refusals ---------------------------


def test_runlog_rejects_malformed_arguments_and_closed_calls(tmp_path: Path) -> None:
    """Malformed inputs raise TypeError/ValueError; closed log raises RunLogError."""
    limits = load_limits()

    with pytest.raises(TypeError):
        RunLog(str(tmp_path), backend="sim", limits=limits)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        RunLog(tmp_path, backend="unknown", limits=limits)
    with pytest.raises(TypeError):
        RunLog(tmp_path, backend="sim", limits="not limits")  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        RunLog(tmp_path, backend="sim", limits=limits, clock="not callable")  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        RunLog(tmp_path, backend="sim", limits=limits, commit_period_s=0.0)

    log = RunLog(tmp_path, backend="sim", limits=limits)
    with pytest.raises(TypeError):
        log.log_reading("not a state")  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        log.log_command("unknown", 1.0)
    with pytest.raises(ValueError):
        log.log_command("enable", 1.0, q_rad=np.zeros(N_JOINTS), tau_ff_nm=np.zeros(N_JOINTS))
    with pytest.raises(ValueError):
        log.log_command("enable", 1.0)
    with pytest.raises(ValueError):
        log.log_command("stop_hold", 1.0, tau_ff_nm=np.zeros(N_JOINTS))
    with pytest.raises(ValueError):
        log.log_command("enable", 1.0, tau_ff_nm=np.full(N_JOINTS, math.nan))
    with pytest.raises(TypeError):
        log.log_warnings(1.0, ["not a tuple"])  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        log.log_event("warning_start", 1.0, "wrong kind")
    with pytest.raises(ValueError):
        log.log_event("fault", 1.0, "bad joint", joint="joint7")
    with pytest.raises(TypeError):
        log.log_event("fault", 1.0, "bad class", fault_class="stop")  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        log.close(123)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        log.close("   ")

    log.close("done")
    with pytest.raises(RunLogError, match="closed"):
        log.log_reading(_make_state(read_time_s=1.0))
    with pytest.raises(RunLogError, match="closed"):
        log.check_healthy()
    with pytest.raises(RunLogError, match="closed"):
        log.close("twice")


def test_log_event_supports_request_kind(tmp_path: Path) -> None:
    """log_event records operator 'request' events cleanly in the events table (08b D10)."""
    limits = load_limits()
    with RunLog(tmp_path, backend="sim", limits=limits, clock=lambda: 0.0) as log:
        log.log_event("request", 1.25, "Enable: accepted in IDLE")
    rows = _query_all(log.path, "SELECT kind, read_time_s, joint, fault_class, message FROM events")
    assert rows == [("request", 1.25, None, None, "Enable: accepted in IDLE")]


def test_runlog_growth_rate_stays_within_runlog_bytes_per_s(tmp_path: Path) -> None:
    """Logging 6,000 cycles adds at most 60 s * RUNLOG_BYTES_PER_S vs 3,000 cycles (08b step 5)."""
    limits = load_limits()
    q_cmd = np.array([0.1, 0.2, 0.3, -0.1, 0.05, -0.05], dtype=float)
    dq_cmd = np.array([0.01, -0.01, 0.02, 0.0, 0.0, 0.0], dtype=float)
    tau_cmd = np.array([0.1, 1.5, 6.2, 1.8, 0.2, -0.02], dtype=float)

    def write_cycles(folder: Path, count: int) -> Path:
        folder.mkdir()
        with RunLog(folder, backend="sim", limits=limits, clock=lambda: 0.0) as log:
            for idx in range(1, count + 1):
                t_s = 1.0 + idx * 0.02
                offset = 1e-4 * (idx % 100)
                log.log_reading(
                    _make_state(
                        q_rad=q_cmd + offset,
                        torque_nm=tau_cmd + offset,
                        temp_c=np.full(N_JOINTS, 31.25 + offset),
                        age_s=np.full(N_JOINTS, 0.008 + 1e-5 * (idx % 10)),
                        seq=np.full(N_JOINTS, idx, dtype=np.int64),
                        read_time_s=t_s,
                    )
                )
                log.log_command(
                    "command",
                    t_s + 0.002,
                    q_rad=q_cmd + offset,
                    dq_rad_s=dq_cmd,
                    tau_ff_nm=tau_cmd + offset,
                )
            return log.path

    path_3k = write_cycles(tmp_path / "run_3k", 3000)
    path_6k = write_cycles(tmp_path / "run_6k", 6000)
    # After close(), SQLite checkpoints and removes -wal so .sqlite holds all data.
    delta_bytes = path_6k.stat().st_size - path_3k.stat().st_size
    assert 0 < delta_bytes <= 60.0 * RUNLOG_BYTES_PER_S
