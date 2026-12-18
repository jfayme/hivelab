"""Unit, session-drill, comparison, and CLI tests for ``hivelab.replay`` (sub-plan 09b)."""

import contextlib
import dataclasses
import hashlib
import math
import re
import shutil
import sqlite3
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from conftest import ScriptedOperator, make_sim_env

import hivelab.commands as commands_module
import hivelab.replay as replay_module
from hivelab.arm.backend import ArmBackendError, FaultClass, JointState
from hivelab.arm.sim import ManualClock, SimArm
from hivelab.cli import main
from hivelab.commands import MoveFault, move_joints
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.replay import (
    ReplayError,
    ReplayResult,
    _held_back,
    compare_with_log,
    read_run,
    replay_report,
    replay_run,
    run_limits,
)
from hivelab.runlog import RunLog, RunLogError
from hivelab.safety.feedback import FeedbackFault, check_state, start_feedback
from hivelab.safety.limits import RobotLimits, load_limits
from hivelab.supervisor import (
    Acknowledge,
    ArmController,
    ClearLatch,
    Enable,
    End,
    MoveTo,
    Operator,
    SessionState,
    TorqueOff,
)

# Valid off-park target that passes check_target and park <-> target check_path.
_POSE_CLEAR = np.array([0.4, 0.25, 0.25, 0.1, -0.1, 0.2], dtype=float)
# Seeded path park -> _POSE_B -> _POSE_C where _POSE_C -> park fails check_waypoint.
_POSE_B = np.array([-0.9116, 0.1046, 1.2194, -0.968, -1.3135, 0.2132], dtype=float)
_POSE_C = np.array([-1.9075, 0.5066, 2.6991, -0.044, -0.9937, 0.5336], dtype=float)


def _make_controller(
    arm: SimArm,
    limits: RobotLimits,
    run_log: RunLog,
    operator: Operator,
    clock: Callable[[], float],
    wait_until: Callable[[float], None],
) -> ArmController:
    return ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=operator,
        planned_duration_s=60.0,
    )


def _startup_readings(
    arm: SimArm, clock: ManualClock, limits: RobotLimits, n: int | None = None
) -> list[JointState]:
    """Collect consecutive fresh SimArm readings across distinct 50 Hz frames."""
    count = limits.feedback_startup_readings_min if n is None else n
    readings = []
    for _ in range(count):
        readings.append(arm.read_state())
        clock.advance(CONTROL_PERIOD_S)
    return readings


def _copy_run_db(src_dir: Path, dst_dir: Path) -> Path:
    """Copy a closed run folder into a writable sibling folder for mismatch tests."""
    dst_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src_dir / "run.sqlite", dst_dir / "run.sqlite")
    return dst_dir / "run.sqlite"


def _assert_session_reproduces(run_dir: Path) -> tuple[replay_module.RecordedRun, ReplayResult]:
    """Verify Part A fault matching, Part B zero mismatches, and CLI exit status 0."""
    run = read_run(run_dir)
    limits = run_limits(run)
    result = replay_run(run, limits)
    mismatches = compare_with_log(run, result)
    assert mismatches == ()
    assert main(["replay", str(run_dir)]) == 0

    fault_events = [e for e in run.events if e.kind == "fault"]
    logged_by_cycle: dict[int, list] = {}
    for event in fault_events:
        logged_by_cycle.setdefault(event.cycle, []).append(event)

    for decision in result.decisions:
        if decision.context == "startup" or decision.fault_class is None:
            continue
        events_here = logged_by_cycle.get(decision.cycle, [])
        if _held_back(decision):
            assert not events_here
        else:
            assert events_here
            assert any(
                all(f"- {reason}" in ev.message for reason in decision.reasons)
                for ev in events_here
            )
    return run, result


# --- 1. read_run & run_limits (D5, D7, pre-check note 3) -----------------------


def test_read_run_round_trip_nan_inf_negative_zero_and_large_seq(tmp_path: Path) -> None:
    limits = load_limits()
    runs_dir = tmp_path / "run folder with spaces"
    with RunLog(runs_dir, backend="sim", limits=limits, clock=lambda: 0.0) as run_log:
        q_rad = np.array([0.1, np.nan, np.inf, -0.0, -np.inf, 0.25], dtype=float)
        torque_nm = np.array([-0.0, 1.5, np.nan, -np.inf, np.inf, 0.0], dtype=float)
        temp_c = np.array([25.0, 26.5, np.inf, np.nan, 30.0, 31.0], dtype=float)
        age_s = np.array([0.002, np.inf, np.nan, 0.004, 0.005, 0.006], dtype=float)
        seq = np.array([1, 2, 2**50, 4, 5, 6], dtype=np.int64)
        fault_flags = np.array([0, 1, 0, 4, 0, 0], dtype=np.int64)
        state = JointState(
            q_rad=q_rad,
            torque_nm=torque_nm,
            temp_c=temp_c,
            age_s=age_s,
            seq=seq,
            fault_flags=fault_flags,
            read_time_s=12.5,
        )
        run_log.log_reading(state)
        run_log.log_warnings(0.0, ())

    run_dir = run_log.path.parent
    from_dir = read_run(run_dir)
    from_file = read_run(run_log.path)
    assert from_dir.path == from_file.path == run_log.path
    assert len(from_dir.readings) == 1
    got = from_dir.readings[0]
    assert np.array_equal(got.q_rad, q_rad, equal_nan=True)
    assert np.array_equal(got.torque_nm, torque_nm, equal_nan=True)
    assert np.array_equal(got.temp_c, temp_c, equal_nan=True)
    assert np.array_equal(got.age_s, age_s, equal_nan=True)
    assert np.array_equal(got.seq, seq)
    assert np.array_equal(got.fault_flags, fault_flags)
    assert got.read_time_s == 12.5
    # Verify SQLite preserves negative zero bit pattern in REAL columns.
    assert math.copysign(1.0, float(got.q_rad[3])) == -1.0
    assert math.copysign(1.0, float(got.torque_nm[0])) == -1.0


def test_read_run_crashed_wal_and_open_warning_reproduces(tmp_path: Path) -> None:
    """mode=ro reads WAL rows of an unclosed run and leaves open warnings open (note 2)."""
    runs_dir = tmp_path / "crashed wal space"
    runs_dir.mkdir(parents=True)
    script = """
import os, sys, time
from pathlib import Path
from hivelab.arm.sim import ManualClock, SimArm
from hivelab.constants import CONTROL_PERIOD_S
from hivelab.runlog import RunLog
from hivelab.safety.limits import load_limits
from hivelab.supervisor import ArmController, Enable

lim = load_limits()
clock = ManualClock(0.0)
arm = SimArm(clock=clock)
clock.advance(0.5 * CONTROL_PERIOD_S)
run_log = RunLog(
    Path(sys.argv[1]), backend="sim", limits=lim, clock=time.monotonic, commit_period_s=0.01
)

class Op:
    def __init__(self):
        self.sent = False
        self.steps = 0
    def poll(self):
        if not self.sent:
            self.sent = True
            return Enable()
        self.steps += 1
        if self.steps == 3:
            arm.set_temperature_c(2, lim.motor_temperature_warn_c)
        if self.steps >= 10:
            time.sleep(0.06)
            os._exit(0)
        return None
    def alert(self, msg):
        pass

def wait_until(target_s):
    delta = target_s - clock()
    if delta > 0:
        clock.advance(delta)

ArmController(
    arm,
    limits=lim,
    run_log=run_log,
    clock=clock,
    wait_until=wait_until,
    operator=Op(),
    planned_duration_s=60.0,
).run()
"""
    proc = subprocess.run(
        [sys.executable, "-c", script, str(runs_dir)],
        capture_output=True,
        text=True,
        check=True,
    )
    assert proc.returncode == 0
    run_dirs = [p for p in runs_dir.iterdir() if p.is_dir()]
    assert len(run_dirs) == 1
    run = read_run(run_dirs[0])
    assert run.run["ended_utc"] is None
    assert len(run.readings) >= 10
    assert any(e.kind == "warning_start" and e.joint == "joint2" for e in run.events)
    assert not any(e.kind == "warning_end" for e in run.events)

    limits = run_limits(run)
    result = replay_run(run, limits)
    # Unclosed run must not fabricate warning_end events from WarningEpisodes.finish().
    mismatches = compare_with_log(run, result)
    assert mismatches == ()
    report = replay_report(run, result, mismatches)
    assert "the run has no end" in report
    assert main(["replay", str(run_dirs[0])]) == 0


def test_read_run_and_limits_error_cases(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError):
        read_run(tmp_path / "missing_run")

    # Cycle gap raises ReplayError.
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path / "runs")
    op = ScriptedOperator([(lambda: True, Enable()), (lambda: True, End())])
    with run_log:
        _make_controller(arm, limits, run_log, op, clock, wait_until).run()

    gap_db = _copy_run_db(run_log.path.parent, tmp_path / "gap")
    with contextlib.closing(sqlite3.connect(gap_db)) as con:
        con.execute("DELETE FROM readings WHERE cycle = 2")
        con.commit()
    with pytest.raises(ReplayError, match="expected"):
        read_run(gap_db)

    # Tampered limits text refuses with both hashes.
    tampered_db = _copy_run_db(run_log.path.parent, tmp_path / "tampered_limits")
    with contextlib.closing(sqlite3.connect(tampered_db)) as con:
        old_text = con.execute("SELECT limits_csv FROM run").fetchone()[0]
        bad_text = old_text + "\n"
        con.execute("UPDATE run SET limits_csv = ?", (bad_text,))
        con.commit()
    tampered_run = read_run(tampered_db)
    expected_bad_sha = hashlib.sha256(bad_text.encode("utf-8")).hexdigest()
    with pytest.raises(ReplayError, match=expected_bad_sha) as exc_info:
        run_limits(tampered_run)
    assert str(tampered_run.run["limits_sha256"]) in str(exc_info.value)

    # run_limits loads from the run's own limits text, not today's file.
    custom_csv = tmp_path / "custom_limits.csv"
    custom_text = limits.path.read_text(encoding="utf-8").replace(
        "settle,timeout_s,2.0,", "settle,timeout_s,2.5,"
    )
    custom_csv.write_text(custom_text, encoding="utf-8")
    custom_limits = load_limits(custom_csv)
    with RunLog(tmp_path / "custom_runs", backend="sim", limits=custom_limits) as custom_log:
        pass
    loaded = run_limits(read_run(custom_log.path))
    assert loaded.settle_timeout_s == pytest.approx(2.5)
    assert limits.settle_timeout_s == pytest.approx(2.0)


# --- 2. FeedbackFault.warnings (D3) -------------------------------------------


def test_feedback_fault_warnings_matches_warning_only_reading() -> None:
    limits = load_limits()
    clock = ManualClock(0.0)
    arm = SimArm(clock=clock)
    clock.advance(0.5 * CONTROL_PERIOD_S)
    history, _ = start_feedback(_startup_readings(arm, clock, limits), limits)

    base = arm.read_state()
    q_bad = base.q_rad.copy()
    q_bad[4] += limits.feedback_jump_max_rad + 0.01

    temp_hot = base.temp_c.copy()
    temp_hot[2] = limits.motor_temperature_park_and_cool_c
    faulting = JointState(
        q_rad=q_bad,
        torque_nm=base.torque_nm,
        temp_c=temp_hot,
        age_s=base.age_s,
        seq=base.seq,
        fault_flags=base.fault_flags,
        read_time_s=base.read_time_s,
    )
    with pytest.raises(FeedbackFault) as exc_info:
        check_state(faulting, history, limits)
    assert exc_info.value.fault_class is FaultClass.SAFE_PARK

    temp_cool = base.temp_c.copy()
    temp_cool[2] = 30.0
    warning_only = JointState(
        q_rad=q_bad,
        torque_nm=base.torque_nm,
        temp_c=temp_cool,
        age_s=base.age_s,
        seq=base.seq,
        fault_flags=base.fault_flags,
        read_time_s=base.read_time_s,
    )
    _, expected_warnings = check_state(warning_only, history, limits)
    assert exc_info.value.warnings == expected_warnings
    assert len(expected_warnings) == 1
    assert "joint5" in expected_warnings[0]


# --- 3. Real session scenarios (Part A + Part B) -------------------------------


def test_replay_scenario_1_clean_enable_move_park_end(tmp_path: Path) -> None:
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path)
    controller: ArmController | None = None
    moved_a = False

    def at_a() -> bool:
        nonlocal moved_a
        if controller is not None and controller.state is SessionState.HOLDING:
            if np.max(np.abs(arm.true_q_rad - _POSE_CLEAR)) <= 0.01:
                moved_a = True
        return moved_a

    def back_at_park() -> bool:
        return (
            moved_a
            and controller is not None
            and controller.state is SessionState.HOLDING
            and np.max(np.abs(arm.true_q_rad)) <= 0.01
        )

    op = ScriptedOperator(
        [
            (lambda: True, Enable()),
            (lambda: controller.state is SessionState.HOLDING, MoveTo(_POSE_CLEAR)),
            (at_a, MoveTo(limits.park_pose_rad)),
            (back_at_park, End()),
        ]
    )
    controller = _make_controller(arm, limits, run_log, op, clock, wait_until)
    with run_log:
        controller.run()

    _, result = _assert_session_reproduces(run_log.path.parent)
    assert all(d.fault_class is None for d in result.decisions)
    contexts = {d.context for d in result.decisions}
    assert contexts == {"startup", "hold", "move"}


def test_replay_scenario_2_glitch_warning_and_75c_episode(tmp_path: Path) -> None:
    controller: ArmController | None = None
    injected_glitch = False
    hot_cycles = 0

    def on_wait(_count: int, _t: float) -> None:
        nonlocal injected_glitch, hot_cycles
        if controller is None or controller.state is not SessionState.MOVING:
            return
        if not injected_glitch:
            injected_glitch = True
            arm.inject_implausible(5, offset_rad=0.1, count=1)
            arm.set_temperature_c(3, limits.motor_temperature_warn_c + 1.0)
        else:
            hot_cycles += 1
            if hot_cycles == 4:
                arm.set_temperature_c(3, 40.0)

    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path, on_wait=on_wait)
    op = ScriptedOperator(
        [
            (lambda: True, Enable()),
            (lambda: controller.state is SessionState.HOLDING, MoveTo(_POSE_CLEAR)),
            (
                lambda: hot_cycles >= 4 and controller.state is SessionState.HOLDING,
                MoveTo(limits.park_pose_rad),
            ),
            (
                lambda: (
                    hot_cycles >= 4
                    and controller.state is SessionState.HOLDING
                    and np.max(np.abs(arm.true_q_rad)) <= 0.01
                ),
                End(),
            ),
        ]
    )
    controller = _make_controller(arm, limits, run_log, op, clock, wait_until)
    with run_log:
        controller.run()

    run, result = _assert_session_reproduces(run_log.path.parent)
    assert np.array_equal(result.bad_frames, [0, 0, 0, 0, 1, 0])
    assert any(e.kind == "warning_start" and e.joint == "joint3" for e in run.events)
    assert any(e.kind == "warning_end" and e.joint == "joint3" for e in run.events)


def test_replay_scenario_3_safe_park_and_parking_move_warnings(tmp_path: Path) -> None:
    controller: ArmController | None = None
    tripped = False

    def on_wait(_n: int, _t: float) -> None:
        nonlocal tripped
        if (
            not tripped
            and controller is not None
            and controller.state is SessionState.MOVING
            and np.max(np.abs(arm.true_q_rad)) >= 0.05
        ):
            tripped = True
            arm.set_temperature_c(3, limits.motor_temperature_park_and_cool_c)

    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path, on_wait=on_wait)
    phase = 0

    class _ParkingOp(ScriptedOperator):
        def poll(self):
            nonlocal phase
            if phase == 0:
                phase = 1
                return Enable()
            if phase == 1 and controller.state is SessionState.HOLDING:
                phase = 2
                return MoveTo(_POSE_CLEAR)
            if phase == 2 and controller.state is SessionState.LATCHED:
                phase = 3
                arm.set_temperature_c(3, limits.motor_temperature_resume_c - 5.0)
                return None
            if phase == 3 and controller.state is SessionState.LATCHED:
                phase = 4
                return ClearLatch()
            if phase == 4 and controller.state is SessionState.IDLE:
                phase = 5
                return End()
            return None

    controller = _make_controller(arm, limits, run_log, _ParkingOp(), clock, wait_until)
    with run_log:
        controller.run()

    _, result = _assert_session_reproduces(run_log.path.parent)
    assert any(d.fault_class is FaultClass.SAFE_PARK for d in result.decisions)
    parking_decisions = [d for d in result.decisions if d.context == "parking move"]
    assert parking_decisions
    assert any(d.fault_class is None and d.warnings for d in parking_decisions)


def test_replay_scenario_4_paused_motor_alerted_hold_and_backstop(tmp_path: Path) -> None:
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path)
    controller: ArmController | None = None
    phase = 0

    class _FaultOp(ScriptedOperator):
        def poll(self):
            nonlocal phase
            if phase == 0:
                phase = 1
                return Enable()
            if phase == 1 and controller.state is SessionState.HOLDING:
                phase = 2
                arm.set_feedback_paused(1, True)
                return None
            if phase == 2 and controller._alert_pending:
                phase = 3
                arm.set_temperature_c(2, limits.motor_temperature_final_c)
                return None
            if phase == 3 and controller.state is SessionState.LATCHED:
                phase = 4
                return End()
            return None

    controller = _make_controller(arm, limits, run_log, _FaultOp(), clock, wait_until)
    with run_log:
        controller.run()

    _, result = _assert_session_reproduces(run_log.path.parent)
    alerted_faults = [
        d for d in result.decisions if d.context == "alerted hold" and d.fault_class is not None
    ]
    held_back = [d for d in alerted_faults if _held_back(d)]
    assert held_back
    assert all(d.kept for d in held_back)
    assert any(d.fault_class is FaultClass.BACKSTOP for d in result.decisions)
    report = replay_report(read_run(run_log.path.parent), result, ())
    assert "(held back in an alerted hold)" in report


def test_replay_scenario_5_refused_enable_and_clear_latch_hot_then_cool(
    tmp_path: Path,
) -> None:
    """Consensus refusal on Enable + hot-resume refusal (consensus passed!) on ClearLatch."""
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path)
    controller: ArmController | None = None
    step = 0

    class _StartupRefusalOp(ScriptedOperator):
        def poll(self):
            nonlocal step
            if step == 0:
                step = 1
                # Break initial Enable startup consensus with one big J2 offset.
                arm.inject_implausible(2, offset_rad=0.1, count=1)
                return Enable()
            if step == 1 and any("Enable refused" in a for a in self.alerts):
                step = 2
                return Enable()
            if step == 2 and controller.state is SessionState.HOLDING:
                step = 3
                arm.set_temperature_c(2, limits.motor_temperature_park_and_cool_c)
                return None
            if step == 3 and controller.state is SessionState.LATCHED:
                step = 4
                # Consensus refusal while still at 90 degC.
                return ClearLatch()
            if step == 4 and any("ClearLatch refused" in a for a in self.alerts):
                step = 5
                # Pre-check note 1: 61 degC passes start_feedback consensus (<75), refused
                # by motor_temperature_resume_c (60 degC)!
                arm.set_temperature_c(2, limits.motor_temperature_resume_c + 1.0)
                return ClearLatch()
            if step == 5 and len([a for a in self.alerts if "ClearLatch refused" in a]) >= 2:
                step = 6
                arm.set_temperature_c(2, limits.motor_temperature_resume_c - 5.0)
                return ClearLatch()
            if step == 6 and controller.state is SessionState.IDLE:
                step = 7
                return End()
            return None

    controller = _make_controller(arm, limits, run_log, _StartupRefusalOp(), clock, wait_until)
    with run_log:
        controller.run()

    _, result = _assert_session_reproduces(run_log.path.parent)
    startups = [d for d in result.decisions if d.context == "startup"]
    assert any(d.fault_class is FaultClass.STOP_AND_ALERT and not d.kept for d in startups)
    assert any(d.fault_class is FaultClass.SAFE_PARK and not d.kept for d in startups)
    assert any(d.fault_class is None and d.kept for d in startups)


def test_replay_scenario_6_d7a_recovers_dropped_warning_and_lost_bad_frame(
    tmp_path: Path,
) -> None:
    """D7a recovery on move: both immediate re-read and 1-period-delayed next read."""
    # Part 1: 90 degC + single bad frame on joint 5 during MoveTo -> decision keeps warning
    # and bad_frames=[0,0,0,0,1,0].
    ctrl1: ArmController | None = None
    fired = False

    def on_wait1(_n: int, _t: float) -> None:
        nonlocal fired
        if ctrl1 is not None and ctrl1.state is SessionState.MOVING and not fired:
            fired = True
            arm1.inject_implausible(5, offset_rad=limits.feedback_jump_max_rad + 0.01, count=1)
            arm1.set_temperature_c(3, limits.motor_temperature_park_and_cool_c)

    arm1, clock1, limits, log1, wait1 = make_sim_env(tmp_path / "immediate", on_wait=on_wait1)
    step1 = 0

    class _D7aOp(ScriptedOperator):
        def poll(self):
            nonlocal step1
            if step1 == 0:
                step1 = 1
                return Enable()
            if step1 == 1 and ctrl1.state is SessionState.HOLDING:
                step1 = 2
                return MoveTo(_POSE_CLEAR)
            if step1 == 2 and ctrl1.state is SessionState.LATCHED:
                step1 = 3
                return End()
            return None

    ctrl1 = _make_controller(arm1, limits, log1, _D7aOp(), clock1, wait1)
    with log1:
        ctrl1.run()

    run1, res1 = _assert_session_reproduces(log1.path.parent)
    d7a = [
        d
        for d in res1.decisions
        if d.fault_class is FaultClass.SAFE_PARK and not d.kept and d.warnings
    ]
    assert len(d7a) == 1
    assert "joint5" in d7a[0].warnings[0]
    assert np.array_equal(d7a[0].bad_frames, [0, 0, 0, 0, 1, 0])
    report1 = replay_report(run1, res1, ())
    assert "warnings a raising call did not return (05b D7a): 1" in report1

    # Part 2: advance clock one period before alerted hold's first read so the next read
    # sees a newer frame; then the dropped J5 bad frame is truly never kept.
    ctrl2: ArmController | None = None
    fired2 = False

    def on_wait2(_n: int, _t: float) -> None:
        nonlocal fired2
        if ctrl2 is not None and ctrl2.state is SessionState.MOVING and not fired2:
            fired2 = True
            arm2.inject_implausible(5, offset_rad=limits2.feedback_jump_max_rad + 0.01, count=1)
            arm2.set_fault_flags(1, 1)

    arm2, clock2, limits2, log2, wait2 = make_sim_env(tmp_path / "lost", on_wait=on_wait2)
    s2 = 0

    class _LostOp(ScriptedOperator):
        def poll(self):
            nonlocal s2
            if s2 == 0:
                s2 = 1
                return Enable()
            if s2 == 1 and ctrl2.state is SessionState.HOLDING:
                s2 = 2
                return MoveTo(_POSE_CLEAR)
            if s2 == 2 and ctrl2._alert_pending:
                s2 = 3
                return TorqueOff()
            if s2 == 3 and ctrl2.state is SessionState.IDLE:
                s2 = 4
                return End()
            return None

    ctrl2 = _make_controller(arm2, limits2, log2, _LostOp(), clock2, wait2)
    orig_enter = ctrl2._enter_holding

    def enter_and_tick(why: str, *, alert_pending: bool = False) -> None:
        if alert_pending:
            clock2.advance(CONTROL_PERIOD_S)
        orig_enter(why, alert_pending=alert_pending)

    ctrl2._enter_holding = enter_and_tick  # type: ignore[method-assign]
    with log2:
        ctrl2.run()

    _, res2 = _assert_session_reproduces(log2.path.parent)
    assert np.array_equal(res2.bad_frames - res2.bad_frames_kept, [0, 0, 0, 0, 1, 0])


# --- 4. Errors (D2 rule 5) & D6(a) report provenance --------------------------


def test_replay_errors_on_bare_move_joints_and_bad_move_start(tmp_path: Path) -> None:
    limits = load_limits()
    clock = ManualClock(0.0)
    arm = SimArm(clock=clock)
    clock.advance(0.5 * CONTROL_PERIOD_S)
    history, _ = start_feedback(_startup_readings(arm, clock, limits), limits)
    arm.enable(np.zeros(N_JOINTS))

    def wait_until(target_s: float) -> None:
        delta = target_s - clock()
        if delta > 0:
            clock.advance(delta)

    with RunLog(tmp_path / "bare", backend="sim", limits=limits, clock=lambda: 0.0) as run_log:
        move_joints(
            arm,
            limits.park_pose_rad,
            q_held_rad=limits.park_pose_rad,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=wait_until,
            stop_requested=lambda: False,
        )

    run = read_run(run_log.path)
    with pytest.raises(ReplayError):
        replay_run(run, run_limits(run))

    # A raw reading at cycle 1 with no session startup/state event raises ReplayError ("cycle 1").
    with RunLog(tmp_path / "unmarked", backend="sim", limits=limits, clock=lambda: 0.0) as bare_log:
        bare_log.log_reading(arm.read_state())
        bare_log.log_warnings(0.0, ())
    unmarked = read_run(bare_log.path)
    with pytest.raises(ReplayError, match="cycle 1"):
        replay_run(unmarked, run_limits(unmarked))

    # Session run with move_start stripped of "; parking False" raises ReplayError.
    arm2, clock2, lim2, log2, wait2 = make_sim_env(tmp_path / "bad_marker")
    ctrl2: ArmController | None = None

    def at_park2() -> bool:
        return (
            ctrl2 is not None
            and ctrl2.state is SessionState.HOLDING
            and np.max(np.abs(arm2.true_q_rad)) <= 0.01
        )

    op2 = ScriptedOperator(
        [
            (lambda: True, Enable()),
            (lambda: ctrl2.state is SessionState.HOLDING, MoveTo(_POSE_CLEAR)),
            (
                lambda: (
                    ctrl2.state is SessionState.HOLDING
                    and np.max(np.abs(arm2.true_q_rad - _POSE_CLEAR)) <= 0.01
                ),
                MoveTo(lim2.park_pose_rad),
            ),
            (at_park2, End()),
        ]
    )
    ctrl2 = _make_controller(arm2, lim2, log2, op2, clock2, wait2)
    with log2:
        ctrl2.run()

    bad_db = _copy_run_db(log2.path.parent, tmp_path / "bad_marker_copy")
    with contextlib.closing(sqlite3.connect(bad_db)) as con:
        con.execute("UPDATE events SET message = 'move_start broken' WHERE kind = 'move_start'")
        con.commit()
    bad_run = read_run(bad_db)
    with pytest.raises(ReplayError, match="parking"):
        replay_run(bad_run, run_limits(bad_run))


def test_replay_report_d6a_code_version_header(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path)
    op = ScriptedOperator([(lambda: True, Enable()), (lambda: True, End())])
    with run_log:
        _make_controller(arm, limits, run_log, op, clock, wait_until).run()

    run = read_run(run_log.path.parent)
    result = replay_run(run, run_limits(run))
    run_commit = str(run.run["git_commit"])

    # Clean matching commit omits "the code differs".
    clean_db = _copy_run_db(run_log.path.parent, tmp_path / "clean_header")
    with contextlib.closing(sqlite3.connect(clean_db)) as con:
        con.execute("UPDATE run SET git_dirty = 0")
        con.commit()
    clean_run = read_run(clean_db)
    monkeypatch.setattr(replay_module, "code_version", lambda: (run_commit, False))
    matching_report = replay_report(clean_run, result, ())
    assert "the code differs from the run's" not in matching_report
    assert "the replay reproduces the run: every decision matches the log" in matching_report

    # Differing commit prints both commits and the code-differs notice.
    monkeypatch.setattr(replay_module, "code_version", lambda: ("deadbeef" * 5, True))
    diff_report = replay_report(clean_run, result, ())
    assert run_commit in diff_report
    assert "deadbeef" in diff_report
    assert "the code differs from the run's" in diff_report
    assert "the replay reproduces the run" in diff_report


# --- 5. Mismatch detection (Part B, D4) ---------------------------------------


def test_compare_with_log_detects_every_tampering_mismatch(tmp_path: Path) -> None:
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path / "base")
    ctrl: ArmController | None = None
    step = 0

    class _BaseOp(ScriptedOperator):
        def poll(self):
            nonlocal step
            if step == 0:
                step = 1
                return Enable()
            if step == 1 and ctrl.state is SessionState.HOLDING:
                step = 2
                arm.set_temperature_c(3, limits.motor_temperature_warn_c + 1.0)
                return MoveTo(_POSE_CLEAR)
            if step == 2 and ctrl.state is SessionState.HOLDING:
                step = 3
                arm.set_fault_flags(1, 1)
                return None
            if step == 3 and ctrl.state is SessionState.HOLDING and ctrl._alert_pending:
                step = 35
                arm.set_fault_flags(1, 0)
                return None
            if step == 35 and ctrl.state is SessionState.HOLDING and ctrl._alert_pending:
                step = 4
                return Acknowledge()
            if step == 4 and not ctrl._alert_pending:
                step = 5
                arm.set_temperature_c(2, limits.motor_temperature_park_and_cool_c)
                return None
            if step == 5 and ctrl.state is SessionState.LATCHED:
                step = 6
                arm.set_temperature_c(2, 40.0)
                arm.set_temperature_c(3, 40.0)
                return None
            if step == 6 and ctrl.state is SessionState.LATCHED:
                step = 7
                return ClearLatch()
            if step == 7 and ctrl.state is SessionState.IDLE:
                step = 8
                return End()
            return None

    ctrl = _make_controller(arm, limits, run_log, _BaseOp(), clock, wait_until)
    with run_log:
        ctrl.run()
    run_dir = run_log.path.parent
    _assert_session_reproduces(run_dir)

    # 1. Reading's temperature raised -> check_state raises where session passed.
    db1 = _copy_run_db(run_dir, tmp_path / "m1")
    with contextlib.closing(sqlite3.connect(db1)) as con:
        con.execute("UPDATE readings SET temp_c_4 = 95.0 WHERE cycle = 6")
        con.commit()
    r1 = read_run(db1)
    assert any("safe_park" in m for m in compare_with_log(r1, replay_run(r1, run_limits(r1))))
    assert main(["replay", str(db1)]) == 1

    # 2. warning_start event deleted -> warning mismatch.
    db2 = _copy_run_db(run_dir, tmp_path / "m2")
    with contextlib.closing(sqlite3.connect(db2)) as con:
        con.execute(
            "DELETE FROM events "
            "WHERE rowid = (SELECT MIN(rowid) FROM events WHERE kind = 'warning_start')"
        )
        con.commit()
    r2 = read_run(db2)
    assert any("warning" in m for m in compare_with_log(r2, replay_run(r2, run_limits(r2))))

    # 3. Fault event's first bullet edited -> gate fault + unexplained mismatch.
    db3 = _copy_run_db(run_dir, tmp_path / "m3")
    with contextlib.closing(sqlite3.connect(db3)) as con:
        row = con.execute(
            "SELECT rowid, message FROM events WHERE fault_class = 'stop_and_alert' LIMIT 1"
        ).fetchone()
        con.execute(
            "UPDATE events SET message = ? WHERE rowid = ?",
            (row[1].replace("- ", "- edited ", 1), row[0]),
        )
        con.commit()
    r3 = read_run(db3)
    m3 = compare_with_log(r3, replay_run(r3, run_limits(r3)))
    assert len(m3) >= 2

    # 4. Unknown fault line added -> unexplained mismatch.
    db4 = _copy_run_db(run_dir, tmp_path / "m4")
    with contextlib.closing(sqlite3.connect(db4)) as con:
        row = con.execute(
            "SELECT rowid, message FROM events WHERE fault_class = 'stop_and_alert' LIMIT 1"
        ).fetchone()
        edited = row[1].replace("1 broken check(s)", "2 broken check(s)") + "\n- unexpected line"
        con.execute("UPDATE events SET message = ? WHERE rowid = ?", (edited, row[0]))
        con.commit()
    r4 = read_run(db4)
    assert any("cannot explain" in m for m in compare_with_log(r4, replay_run(r4, run_limits(r4))))

    # 5a. Accepted Enable whose startup now fails consensus -> ReplayError / exit 1.
    db5a = _copy_run_db(run_dir, tmp_path / "m5a")
    with contextlib.closing(sqlite3.connect(db5a)) as con:
        con.execute("UPDATE readings SET q_rad_1 = 0.25 WHERE cycle = 2")
        con.commit()
    with pytest.raises(ReplayError, match="consensus"):
        r5a = read_run(db5a)
        replay_run(r5a, run_limits(r5a))
    assert main(["replay", str(db5a)]) == 1

    # 5b. Accepted ClearLatch whose startup now fails consensus -> compare_with_log catches it.
    db5b = _copy_run_db(run_dir, tmp_path / "m5b")
    with contextlib.closing(sqlite3.connect(db5b)) as con:
        msg = con.execute(
            "SELECT message FROM events WHERE kind = 'state' AND message LIKE 'LATCHED -> IDLE:%'"
        ).fetchone()[0]
        last_cycle = int(msg.split("-")[-1])
        con.execute("UPDATE readings SET q_rad_1 = 0.25 WHERE cycle = ?", (last_cycle,))
        con.commit()
    r5b = read_run(db5b)
    assert any(
        "accepted, but the replay's consensus refused it" in m
        for m in compare_with_log(r5b, replay_run(r5b, run_limits(r5b)))
    )


# --- 6. Every D4(d) other-check form reached through real code ----------------


def test_replay_recognises_all_d4d_real_session_faults(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Exercise every D4(d) fault/refusal form via real ArmController -> () mismatches."""
    limits = load_limits()

    # Refused start pose (out of limits, within 4pi).
    arm_s, clock_s, lim_s, log_s, wait_s = make_sim_env(
        tmp_path / "run_start",
        q_init=np.array([limits.joint_position_max_rad[0] + 0.1, 0, 0, 0, 0, 0]),
    )
    op_s = ScriptedOperator([(lambda: True, Enable()), (lambda: True, End())])
    with log_s:
        _make_controller(arm_s, lim_s, log_s, op_s, clock_s, wait_s).run()
    run_s, _ = _assert_session_reproduces(log_s.path.parent)
    assert any("start pose:" in e.message for e in run_s.events if e.kind == "fault")

    # Run A: refused goal + refused path + tracking jam + lost bus.
    arm_a, clock_a, lim_a, log_a, wait_a = make_sim_env(tmp_path / "run_a")
    ctrl_a: ArmController | None = None
    phase_a = 0

    class _RunAOp(ScriptedOperator):
        def poll(self):
            nonlocal phase_a
            if phase_a == 0:
                phase_a = 1
                return Enable()
            if phase_a == 1 and ctrl_a.state is SessionState.HOLDING:
                phase_a = 2
                return MoveTo(np.array([limits.joint_position_max_rad[0] + 0.1, 0, 0, 0, 0, 0]))
            if phase_a == 2 and any("MoveTo" in a and "refused" in a for a in self.alerts):
                phase_a = 3
                return MoveTo(_POSE_B)
            if (
                phase_a == 3
                and ctrl_a.state is SessionState.HOLDING
                and np.max(np.abs(arm_a.true_q_rad - _POSE_B)) <= 0.01
            ):
                phase_a = 4
                return MoveTo(_POSE_C)
            if (
                phase_a == 4
                and ctrl_a.state is SessionState.HOLDING
                and np.max(np.abs(arm_a.true_q_rad - _POSE_C)) <= 0.01
            ):
                phase_a = 5
                return MoveTo(lim_a.park_pose_rad)
            if phase_a == 5 and len([a for a in self.alerts if "refused" in a]) >= 2:
                phase_a = 6
                arm_a.set_jammed(1, True)
                return MoveTo(_POSE_B)
            if phase_a == 6 and ctrl_a._alert_pending:
                phase_a = 7
                arm_a.lose_bus()
                return None
            return None

    ctrl_a = _make_controller(arm_a, lim_a, log_a, _RunAOp(), clock_a, wait_a)
    with log_a:
        with pytest.raises((ArmBackendError, MoveFault)):
            ctrl_a.run()
    run_a, _ = _assert_session_reproduces(log_a.path.parent)
    msgs_a = "\n".join(e.message for e in run_a.events if e.kind == "fault")
    assert "tracking error" in msgs_a
    assert "the session cannot reach the arm: use the E-stop" in msgs_a
    assert any(e.fault_class is FaultClass.REFUSED for e in run_a.events)

    # Settle timeout in its own session (unjamming a deflected joint would jump > speed_max).
    arm_t, clock_t, lim_t, log_t, wait_t = make_sim_env(tmp_path / "run_settle")
    ctrl_t: ArmController | None = None
    tiny_goal = np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    step_t = 0

    class _SettleOp(ScriptedOperator):
        def poll(self):
            nonlocal step_t
            if step_t == 0:
                step_t = 1
                return Enable()
            if step_t == 1 and ctrl_t.state is SessionState.HOLDING:
                step_t = 2
                arm_t.set_jammed(1, True)
                return MoveTo(tiny_goal)
            if step_t == 2 and ctrl_t._alert_pending:
                step_t = 3
                return TorqueOff()
            if step_t == 3 and ctrl_t.state is SessionState.IDLE:
                step_t = 4
                return End()
            return None

    ctrl_t = _make_controller(arm_t, lim_t, log_t, _SettleOp(), clock_t, wait_t)
    with log_t:
        ctrl_t.run()
    run_t, _ = _assert_session_reproduces(log_t.path.parent)
    assert any("settle_timeout_s" in e.message for e in run_t.events if e.kind == "fault")

    # Run B: resume temp + waypoint re-check + stop request + failed run log.
    ctrl_b: ArmController | None = None
    phase_b = 0
    monkeypatch_active = False
    trigger_recheck = False
    trigger_stop = False
    moving_waits = 0

    def on_wait_b(_n: int, _t: float) -> None:
        nonlocal monkeypatch_active, trigger_recheck, trigger_stop, moving_waits
        if ctrl_b is None or ctrl_b.state is not SessionState.MOVING:
            moving_waits = 0
            return
        moving_waits += 1
        if trigger_recheck and moving_waits == 3:
            trigger_recheck = False
            monkeypatch_active = True
        if trigger_stop and moving_waits == 3:
            trigger_stop = False
            ctrl_b._stop_flag = True

    arm_b, clock_b, lim_b, log_b, wait_b = make_sim_env(tmp_path / "run_b", on_wait=on_wait_b)

    orig_check_waypoint = commands_module.check_waypoint

    def failing_recheck(q_prev, dq_prev, q_next, dq_next, dt_s, lims):
        nonlocal monkeypatch_active
        if monkeypatch_active:
            monkeypatch_active = False
            orig_check_waypoint(
                q_prev, dq_prev, limits.joint_position_max_rad + 0.1, dq_next, dt_s, lims
            )
        return orig_check_waypoint(q_prev, dq_prev, q_next, dq_next, dt_s, lims)

    monkeypatch.setattr(commands_module, "check_waypoint", failing_recheck)

    class _RunBOp(ScriptedOperator):
        def poll(self):
            nonlocal phase_b, trigger_recheck, trigger_stop
            if phase_b == 0:
                phase_b = 1
                arm_b.set_temperature_c(1, limits.motor_temperature_resume_c + 1.0)
                return Enable()
            if phase_b == 1 and any("motor_temperature_resume_c" in a for a in self.alerts):
                phase_b = 2
                arm_b.set_temperature_c(1, 30.0)
                return None
            if phase_b == 2:
                phase_b = 3
                return Enable()
            if phase_b == 3 and ctrl_b.state is SessionState.HOLDING:
                phase_b = 4
                trigger_recheck = True
                return MoveTo(_POSE_CLEAR)
            if phase_b == 4 and ctrl_b._alert_pending:
                phase_b = 5
                return Acknowledge()
            if phase_b == 5 and not ctrl_b._alert_pending:
                phase_b = 6
                trigger_stop = True
                return MoveTo(_POSE_CLEAR)
            if phase_b == 6 and ctrl_b._alert_pending:
                phase_b = 7
                return TorqueOff()
            if phase_b == 7 and ctrl_b.state is SessionState.IDLE:
                phase_b = 8
                orig_healthy = log_b.check_healthy

                def fail_once():
                    monkeypatch.setattr(log_b, "check_healthy", orig_healthy)
                    raise RunLogError("simulated lag")

                monkeypatch.setattr(log_b, "check_healthy", fail_once)
                return Enable()
            if phase_b == 8 and any("run log:" in a for a in self.alerts):
                phase_b = 9
                return End()
            return None

    ctrl_b = _make_controller(arm_b, lim_b, log_b, _RunBOp(), clock_b, wait_b)
    with log_b:
        ctrl_b.run()
    run_b, _ = _assert_session_reproduces(log_b.path.parent)
    msgs_b = "\n".join(e.message for e in run_b.events if e.kind == "fault")
    assert "motor_temperature_resume_c" in msgs_b
    assert "failed its re-check:" in msgs_b
    assert "stop requested" in msgs_b
    assert "run log:" in msgs_b


# --- 7. Command line (D7) -----------------------------------------------------


def test_replay_cli_exit_statuses_and_stdout(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path)
    op = ScriptedOperator([(lambda: True, Enable()), (lambda: True, End())])
    with run_log:
        _make_controller(arm, limits, run_log, op, clock, wait_until).run()

    capsys.readouterr()
    assert main(["replay", str(run_log.path.parent)]) == 0
    out = capsys.readouterr().out
    assert "hivelab replay of" in out
    assert "the replay reproduces the run: every decision matches the log" in out

    assert main(["replay", str(tmp_path / "does_not_exist")]) == 1
    with pytest.raises(SystemExit) as exc_info:
        main(["replay"])
    assert exc_info.value.code == 2


# --- 8. Regressions for the 09b sci-review MINORs (Claude, after the review) ----------


def test_refused_event_lines_must_be_a_refused_goal_or_path(tmp_path: Path) -> None:
    """MINOR 1: every line of a REFUSED event must be a refused goal or path.

    The real "waypoint i of N: " wording of a refused path is covered by run A of
    ``test_replay_recognises_all_d4d_real_session_faults``, which reproduces with no mismatch.
    """
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path / "base")
    ctrl: ArmController | None = None
    out_of_range = np.array([limits.joint_position_max_rad[0] + 0.1, 0, 0, 0, 0, 0])
    op = ScriptedOperator(
        [
            (lambda: True, Enable()),
            (lambda: ctrl.state is SessionState.HOLDING, MoveTo(out_of_range)),
            (lambda: any("MoveTo refused" in alert for alert in op.alerts), End()),
        ]
    )
    ctrl = _make_controller(arm, limits, run_log, op, clock, wait_until)
    with run_log:
        ctrl.run()
    run_dir = run_log.path.parent
    # The session's own refused goal reproduces with no mismatch.
    run, _ = _assert_session_reproduces(run_dir)
    refused = [e for e in run.events if e.fault_class is FaultClass.REFUSED]
    assert len(refused) == 1
    assert "\n- goal: " in refused[0].message

    # A REFUSED event with a line no refusal writes is a mismatch (the review's probe).
    bogus_db = _copy_run_db(run_dir, tmp_path / "bogus")
    with contextlib.closing(sqlite3.connect(bogus_db)) as con:
        con.execute(
            "UPDATE events SET message = ? WHERE fault_class = 'refused'",
            ("refused: 1 broken check(s)\n- TOTALLY BOGUS ALIEN MESSAGE",),
        )
        con.commit()
    bogus = read_run(bogus_db)
    mismatches = compare_with_log(bogus, replay_run(bogus, run_limits(bogus)))
    assert mismatches == (
        f"cycle {refused[0].cycle}: a fault line the replay cannot explain: "
        "'TOTALLY BOGUS ALIEN MESSAGE'",
    )
    assert main(["replay", str(bogus_db)]) == 1

    # A REFUSED event that is not a SafetyViolation's layout is a mismatch too.
    layout_db = _copy_run_db(run_dir, tmp_path / "layout")
    with contextlib.closing(sqlite3.connect(layout_db)) as con:
        con.execute("UPDATE events SET message = 'goal refused' WHERE fault_class = 'refused'")
        con.commit()
    bad_layout = read_run(layout_db)
    layout_mismatches = compare_with_log(bad_layout, replay_run(bad_layout, run_limits(bad_layout)))
    assert len(layout_mismatches) == 1
    assert "a fault event of unknown layout" in layout_mismatches[0]


def test_bad_frames_with_the_same_seq_after_two_enables_count_twice(tmp_path: Path) -> None:
    """MINOR 2: a frame is named by its Enable too, in case sequence numbers restart."""
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path / "base")
    ctrl: ArmController | None = None
    step = 0
    holding_polls = 0
    jump_rad = limits.feedback_jump_max_rad + 0.01

    class _TwoEnablesOp(ScriptedOperator):
        def poll(self):
            nonlocal step, holding_polls
            if ctrl.state is SessionState.HOLDING:
                holding_polls += 1
            if step == 0:
                step = 1
                return Enable()
            # The first hold is long, so that the second Enable's sequence numbers can be
            # shifted down onto the first bad frame's and still stay positive.
            if step == 1 and holding_polls == 40:
                step = 2
                arm.inject_implausible(5, offset_rad=jump_rad, count=1)
            elif step == 2 and holding_polls == 45:
                step = 3
                return TorqueOff()
            elif step == 3 and ctrl.state is SessionState.IDLE:
                step = 4
                holding_polls = 0
                return Enable()
            elif step == 4 and holding_polls == 5:
                step = 5
                arm.inject_implausible(5, offset_rad=jump_rad, count=1)
            elif step == 5 and holding_polls == 10:
                step = 6
                return End()
            return None

    ctrl = _make_controller(arm, limits, run_log, _TwoEnablesOp(), clock, wait_until)
    with run_log:
        ctrl.run()
    run_dir = run_log.path.parent
    run, result = _assert_session_reproduces(run_dir)
    # One bad frame on joint 5 in each Enable, both counted by a kept call (one bad frame
    # in a row is allowed: a warning, not a fault).
    bad_cycles = [d.cycle for d in result.decisions if d.bad_frames[4] == 1]
    assert len(bad_cycles) == 2
    assert np.array_equal(result.bad_frames, [0, 0, 0, 0, 2, 0])
    assert np.array_equal(result.bad_frames_kept, [0, 0, 0, 0, 2, 0])

    # Restart joint 5's sequence numbers at the second Enable, so that its bad frame has
    # the first one's number: the review's probe, which counted 1 before the fix.
    seq_first = int(run.readings[bad_cycles[0] - 1].seq[4])
    seq_second = int(run.readings[bad_cycles[1] - 1].seq[4])
    enables = [
        e for e in run.events if e.kind == "state" and e.message.startswith("IDLE -> HOLDING")
    ]
    assert len(enables) == 2
    second_startup_first = int(re.search(r"cycles (\d+)-", enables[1].message)[1])
    shift = seq_second - seq_first
    assert int(run.readings[second_startup_first - 1].seq[4]) - shift >= 1
    reset_db = _copy_run_db(run_dir, tmp_path / "seq_reset")
    with contextlib.closing(sqlite3.connect(reset_db)) as con:
        con.execute(
            "UPDATE readings SET seq_5 = seq_5 - ? WHERE cycle >= ?", (shift, second_startup_first)
        )
        con.commit()
    reset = read_run(reset_db)
    assert reset.readings[bad_cycles[0] - 1].seq[4] == reset.readings[bad_cycles[1] - 1].seq[4]
    reset_result = replay_run(reset, run_limits(reset))
    assert np.array_equal(reset_result.bad_frames, [0, 0, 0, 0, 2, 0])
    assert np.array_equal(reset_result.bad_frames_kept, [0, 0, 0, 0, 2, 0])


def test_events_after_the_last_reading_are_read_too(tmp_path: Path) -> None:
    """MINOR 3: a malformed move_start logged after the last reading stops the replay."""
    arm, clock, limits, run_log, wait_until = make_sim_env(tmp_path / "base")
    op = ScriptedOperator([(lambda: True, Enable()), (lambda: True, End())])
    with run_log:
        _make_controller(arm, limits, run_log, op, clock, wait_until).run()
    run_dir = run_log.path.parent
    # The session's own last events follow its last reading, and are read without error.
    run, _ = _assert_session_reproduces(run_dir)
    assert any(e.kind == "state" and e.cycle == len(run.readings) for e in run.events)

    trailing_db = _copy_run_db(run_dir, tmp_path / "trailing")
    with contextlib.closing(sqlite3.connect(trailing_db)) as con:
        con.execute(
            "INSERT INTO events (cycle, read_time_s, wall_time_utc, kind, message) "
            "SELECT MAX(cycle), 0.0, '2026-12-18T00:00:00+00:00', 'move_start', "
            "'q_goal_rad [0.0] from q_held_rad [0.0]' FROM readings"
        )
        con.commit()
    trailing = read_run(trailing_db)
    assert trailing.events[-1].kind == "move_start"
    assert trailing.events[-1].cycle == len(trailing.readings)
    with pytest.raises(ReplayError, match="parking"):
        replay_run(trailing, run_limits(trailing))
    assert main(["replay", str(trailing_db)]) == 1


@pytest.mark.parametrize("column", ["limits_csv", "limits_sha256"])
def test_run_limits_refuses_limits_that_are_not_text(tmp_path: Path, column: str) -> None:
    """MINOR 4: NULL limits text or hash is an altered file (ReplayError), not a crash."""
    with RunLog(tmp_path / "runs", backend="sim", limits=load_limits()) as run_log:
        pass
    run = read_run(run_log.path)
    altered = dataclasses.replace(run, run={**run.run, column: None})
    with pytest.raises(ReplayError, match="not text"):
        run_limits(altered)
