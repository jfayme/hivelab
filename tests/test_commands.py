"""Unit, fault-drill, and integration tests for ``hivelab.commands.move_joints``."""

import contextlib
import dataclasses
import math
import sqlite3
from pathlib import Path

import numpy as np
import pytest

import hivelab.commands as commands_module
from hivelab.arm.backend import ArmBackendError, FaultClass, JointState
from hivelab.arm.sim import ManualClock, SimArm
from hivelab.commands import MoveFault, MoveResult, hold_joints, move_joints
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import gravity_torque_nm
from hivelab.runlog import RunLog, RunLogError
from hivelab.safety.feedback import FeedbackHistory, check_state, start_feedback
from hivelab.safety.gate import SafetyViolation, check_waypoint
from hivelab.safety.limits import RobotLimits, load_limits


def _make_setup(
    tmp_path: Path,
    *,
    q_init: np.ndarray | None = None,
    time_constant_s: float = 0.05,
    limits: RobotLimits | None = None,
) -> tuple[SimArm, ManualClock, FeedbackHistory, RobotLimits, RunLog]:
    """Create SimArm (half-period offset), run startup consensus, enable, and open RunLog."""
    lim = load_limits() if limits is None else limits
    clock = ManualClock(0.0)
    arm = SimArm(q_rad=q_init, clock=clock, time_constant_s=time_constant_s)
    # Start the drill clock half a frame period off the grid (step 07 re-review, MINOR 3).
    clock.advance(0.5 * CONTROL_PERIOD_S)

    readings = [arm.read_state()]
    for _ in range(lim.feedback_startup_readings_min - 1):
        clock.advance(CONTROL_PERIOD_S)
        readings.append(arm.read_state())
    history, _ = start_feedback(readings, lim)

    q_hold = np.zeros(N_JOINTS, dtype=float) if q_init is None else np.asarray(q_init, dtype=float)
    arm.enable(gravity_torque_nm(q_hold))
    # RunLog uses a fixed clock=lambda: 0.0 so GIL/commit lag never disturbs SimArm drills.
    run_log = RunLog(tmp_path, backend="sim", limits=lim, clock=lambda: 0.0)
    return arm, clock, history, lim, run_log


def _wait_until(clock: ManualClock):
    """Return a wait_until callback that advances ``clock`` directly to ``target_s``."""

    def waiter(target_s: float) -> None:
        delta = target_s - clock()
        if delta > 0.0:
            clock.advance(delta)

    return waiter


def _query_all(db_path: Path, sql: str) -> list[tuple]:
    """Query the SQLite run log via a separate read connection."""
    with contextlib.closing(sqlite3.connect(db_path)) as con:
        return con.execute(sql).fetchall()


# --- 1. Success, planning from q_held, zero move, and overrun handling --------


def test_move_joints_success_matches_planned_waypoints_gravity_and_runlog(tmp_path: Path) -> None:
    """Successful move sends N planned (q, dq, g(q)) commands, settles, and logs everything."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.5, 0.35, 0.35, 0.15, -0.15, 0.25], dtype=float)
    q_plan, dq_plan = min_jerk_trajectory(q_held, q_goal, limits)
    n_expected = len(q_plan)
    assert n_expected > 0

    try:
        result = move_joints(
            arm,
            q_goal,
            q_held_rad=q_held,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=_wait_until(clock),
            stop_requested=lambda: False,
        )
    finally:
        run_log.close("done")

    assert isinstance(result, MoveResult)
    assert result.cycles == n_expected
    assert result.overruns == 0
    assert result.settle_time_s == pytest.approx(CONTROL_PERIOD_S)
    np.testing.assert_array_equal(result.q_held_rad, q_goal)
    assert np.all(np.abs(result.residual_rad) <= limits.settle_joint_error_max_rad)
    assert result.q_held_rad.flags.writeable is False
    assert result.residual_rad.flags.writeable is False

    # Command log has initial enable + exactly the N planned waypoints (no extra hold sends).
    cmd_entries = [entry for entry in arm.command_log if entry.kind == "command"]
    assert len(cmd_entries) == n_expected
    for idx, entry in enumerate(cmd_entries):
        np.testing.assert_array_equal(entry.q_rad, q_plan[idx])
        np.testing.assert_array_equal(entry.dq_rad_s, dq_plan[idx])
        np.testing.assert_allclose(entry.tau_ff_nm, gravity_torque_nm(q_plan[idx]))

    # Run log recorded 1 pre-move + N stream + 1 settle reading, N commands, start & end.
    assert _query_all(run_log.path, "SELECT COUNT(*) FROM readings") == [(n_expected + 2,)]
    assert _query_all(run_log.path, "SELECT COUNT(*) FROM commands") == [(n_expected,)]
    ev_kinds = [
        row[0] for row in _query_all(run_log.path, "SELECT kind FROM events ORDER BY rowid")
    ]
    assert ev_kinds == ["move_start", "move_end"]


def test_move_joints_overrun_shifts_schedule_without_back_to_back_sends(tmp_path: Path) -> None:
    """A cycle > 1 period late increments overruns and shifts t0 instead of catching up."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.2, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    waits = 0

    def delayed_wait(target_s: float) -> None:
        nonlocal waits
        waits += 1
        delta = target_s - clock()
        if delta > 0.0:
            clock.advance(delta)
        if waits == 10:
            clock.advance(1.5 * CONTROL_PERIOD_S)

    try:
        result = move_joints(
            arm,
            q_goal,
            q_held_rad=q_held,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=delayed_wait,
            stop_requested=lambda: False,
        )
    finally:
        run_log.close("done")

    assert result.overruns == 1
    send_times = [e.time_s for e in arm.command_log if e.kind == "command"]
    diffs = np.diff(send_times)
    assert np.all(diffs >= CONTROL_PERIOD_S - 1e-12)


def test_move_joints_plans_from_q_held_not_measured_pose(tmp_path: Path) -> None:
    """With q_held 0.005 rad from measured pose, first waypoint is planned from q_held."""
    q_measured = np.zeros(N_JOINTS, dtype=float)
    q_held = np.array([0.005, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_goal = np.array([0.3, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    arm, clock, history, limits, run_log = _make_setup(tmp_path, q_init=q_measured)

    q_from_held, dq_from_held = min_jerk_trajectory(q_held, q_goal, limits)
    q_from_meas, _ = min_jerk_trajectory(q_measured, q_goal, limits)
    assert not np.allclose(q_from_held[0], q_from_meas[0])

    try:
        move_joints(
            arm,
            q_goal,
            q_held_rad=q_held,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=_wait_until(clock),
            stop_requested=lambda: False,
        )
    finally:
        run_log.close("done")

    cmds = [e for e in arm.command_log if e.kind == "command"]
    np.testing.assert_array_equal(cmds[0].q_rad, q_from_held[0])
    np.testing.assert_array_equal(cmds[0].dq_rad_s, dq_from_held[0])


def test_move_joints_zero_delta_q_sends_nothing(tmp_path: Path) -> None:
    """When q_goal == q_held, zero commands are sent and settle_time_s is 0.0."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_park = np.zeros(N_JOINTS, dtype=float)
    before_len = len(arm.command_log)

    try:
        result = move_joints(
            arm,
            q_park,
            q_held_rad=q_park,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=_wait_until(clock),
            stop_requested=lambda: False,
        )
    finally:
        run_log.close("done")

    assert result.cycles == 0
    assert result.settle_time_s == 0.0
    assert result.overruns == 0
    assert len(arm.command_log) == before_len
    assert _query_all(run_log.path, "SELECT COUNT(*) FROM commands") == [(0,)]
    assert [r[0] for r in _query_all(run_log.path, "SELECT kind FROM events ORDER BY rowid")] == [
        "move_start",
        "move_end",
    ]


# --- 2. Pre-move refusals (REFUSED) -------------------------------------------


def test_move_joints_refused_goal_and_waypoint_leave_arm_untouched(tmp_path: Path) -> None:
    """Out-of-limit goal and path leaving task-space raise MoveFault(REFUSED) with no sends."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_park = np.zeros(N_JOINTS, dtype=float)
    q_bad_goal = np.array([0.0, 3.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    before_len = len(arm.command_log)

    try:
        with pytest.raises(MoveFault) as exc_goal:
            move_joints(
                arm,
                q_bad_goal,
                q_held_rad=q_park,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=_wait_until(clock),
                stop_requested=lambda: False,
            )
    finally:
        run_log.close("refused_goal")

    assert exc_goal.value.fault_class is FaultClass.REFUSED
    assert any("goal:" in r and "joint2" in r for r in exc_goal.value.reasons)
    assert exc_goal.value.q_held_rad.flags.writeable is False
    np.testing.assert_array_equal(exc_goal.value.q_held_rad, q_park)
    assert len(arm.command_log) == before_len
    assert _query_all(run_log.path, "SELECT kind, fault_class FROM events ORDER BY rowid") == [
        ("move_start", None),
        ("fault", "refused"),
    ]

    # Now start and end at two poses that each pass check_target, whose path fails check_waypoint.
    sub_dir = tmp_path / "path_refusal"
    sub_dir.mkdir()
    q_start = np.array([1.659, 1.202, 1.717, -1.319, 0.796, 0.12], dtype=float)
    q_end = np.array([-0.878, 2.802, 3.033, 1.375, -1.437, 1.026], dtype=float)
    arm2, clock2, hist2, lim2, log2 = _make_setup(sub_dir, q_init=q_start, limits=limits)
    before_len2 = len(arm2.command_log)

    try:
        with pytest.raises(MoveFault) as exc_wp:
            move_joints(
                arm2,
                q_end,
                q_held_rad=q_start,
                history=hist2,
                limits=lim2,
                run_log=log2,
                clock=clock2,
                wait_until=_wait_until(clock2),
                stop_requested=lambda: False,
            )
    finally:
        log2.close("refused_waypoint")

    assert exc_wp.value.fault_class is FaultClass.REFUSED
    assert any("waypoint " in r and " of " in r for r in exc_wp.value.reasons)
    assert len(arm2.command_log) == before_len2


# --- 3. Mid-move faults (stale, implausible, tracking, settle, stop, log) -----


def test_move_joints_stale_feedback_mid_move_stops_and_holds(tmp_path: Path) -> None:
    """Pausing feedback mid-move raises STOP_AND_ALERT and ends command log with stop(HOLD)."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.8, 0.3, 0.3, 0.1, -0.1, 0.2], dtype=float)
    waits = 0

    def wait_and_pause(target_s: float) -> None:
        nonlocal waits
        waits += 1
        _wait_until(clock)(target_s)
        if waits == 20:
            arm.set_feedback_paused(2, True)

    try:
        with pytest.raises(MoveFault) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=wait_and_pause,
                stop_requested=lambda: False,
            )
    finally:
        run_log.close("stale_fault")

    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint2" in r and "stale" in r for r in exc_info.value.reasons)
    assert arm.command_log[-1].kind == "stop"
    assert arm.command_log[-1].behaviour.value == "hold"
    cmds_sql = _query_all(run_log.path, "SELECT kind FROM commands ORDER BY rowid")
    assert cmds_sql[-1] == ("stop_hold",)


def test_move_joints_one_implausible_frame_completes_without_tracking_fault(tmp_path: Path) -> None:
    """One 0.5 rad glitch emits 1 warning, never reaches tracking, and finishes cleanly."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.4, 0.2, 0.2, 0.0, 0.0, 0.0], dtype=float)
    waits = 0

    def wait_and_glitch(target_s: float) -> None:
        nonlocal waits
        waits += 1
        _wait_until(clock)(target_s)
        if waits == 20:
            arm.inject_implausible(3, 0.5, count=1)

    try:
        result = move_joints(
            arm,
            q_goal,
            q_held_rad=q_held,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=wait_and_glitch,
            stop_requested=lambda: False,
        )
    finally:
        run_log.close("done")

    assert result.history.bad_total[2] == 1
    assert result.history.bad_in_a_row[2] == 0
    warn_events = _query_all(
        run_log.path,
        "SELECT kind, joint, cycles FROM events WHERE kind IN ('warning_start', 'warning_end') "
        "ORDER BY rowid",
    )
    assert warn_events == [("warning_start", "joint3", None), ("warning_end", "joint3", 1)]


def test_move_joints_tracking_fault_brief_excursion_and_exact_grace_boundary(
    tmp_path: Path,
) -> None:
    """Slow lag > grace trips tracking; brief lag passes; 4/64 s exact grace boundary."""
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([1.0, 0.5, 0.5, 0.25, -0.25, 0.75], dtype=float)

    # 1. Slow lag (tau = 0.5 s) stays > 0.10 rad beyond tracking_grace_s -> STOP_AND_ALERT.
    dir_slow = tmp_path / "slow_lag"
    dir_slow.mkdir()
    arm_slow, clock_slow, hist_slow, lim_slow, log_slow = _make_setup(dir_slow, time_constant_s=0.5)
    try:
        with pytest.raises(MoveFault) as exc_slow:
            move_joints(
                arm_slow,
                q_goal,
                q_held_rad=q_held,
                history=hist_slow,
                limits=lim_slow,
                run_log=log_slow,
                clock=clock_slow,
                wait_until=_wait_until(clock_slow),
                stop_requested=lambda: False,
            )
    finally:
        log_slow.close("tracking_slow")
    assert exc_slow.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any(
        "tracking_joint_error_max_rad" in r and "tracking_grace_s" in r
        for r in exc_slow.value.reasons
    )
    assert arm_slow.command_log[-1].kind == "stop"

    # 2. Brief lag above tracking_joint_error_max_rad for fewer readings than grace completes.
    dir_brief = tmp_path / "brief_lag"
    dir_brief.mkdir()
    arm_b, clock_b, hist_b, lim_b, log_b = _make_setup(dir_brief, time_constant_s=0.22)
    brief_waits = 0
    above_limit_waits = 0
    unjammed = False

    def wait_with_brief_jam(target_s: float) -> None:
        nonlocal brief_waits, above_limit_waits, unjammed
        brief_waits += 1
        _wait_until(clock_b)(target_s)
        if brief_waits == 180:
            arm_b.set_jammed(1, True)
        if brief_waits >= 180 and not unjammed:
            cmds_sent = [e for e in arm_b.command_log if e.kind == "command"]
            if cmds_sent:
                err = abs(float(cmds_sent[-1].q_rad[0] - arm_b.true_q_rad[0]))
                if err > lim_b.tracking_joint_error_max_rad:
                    above_limit_waits += 1
                    # Keep the excursion strictly shorter than tracking_grace_s (0.10 s),
                    # then release so the joint catches up cleanly below feedback_speed_max_rad_s.
                    if above_limit_waits >= 2:
                        arm_b.set_jammed(1, False)
                        unjammed = True

    try:
        res_b = move_joints(
            arm_b,
            q_goal,
            q_held_rad=q_held,
            history=hist_b,
            limits=lim_b,
            run_log=log_b,
            clock=clock_b,
            wait_until=wait_with_brief_jam,
            stop_requested=lambda: False,
        )
    finally:
        log_b.close("brief_ok")
    assert res_b.cycles > 0
    assert unjammed is True
    assert np.all(res_b.history.bad_total == 0)
    # Confirm from run.sqlite that measured readings actually exceeded tracking_joint_error_max_rad
    # for 1 < readings_above < tracking_grace_s / dt and still completed cleanly.
    rd_rows = _query_all(log_b.path, "SELECT cycle, q_rad_1 FROM readings ORDER BY cycle")
    cm_rows = _query_all(
        log_b.path, "SELECT cycle, q_rad_1 FROM commands WHERE kind='command' ORDER BY cycle"
    )
    cmd_q1_by_cycle = {row[0]: float(row[1]) for row in cm_rows}
    held_q1 = float(q_held[0])
    excursion_errors: list[float] = []
    for cyc, meas_q1 in rd_rows:
        err = abs(float(meas_q1) - held_q1)
        if err > lim_b.tracking_joint_error_max_rad:
            excursion_errors.append(err)
        if cyc in cmd_q1_by_cycle:
            held_q1 = cmd_q1_by_cycle[cyc]
    assert 1 <= len(excursion_errors) <= 4
    assert max(excursion_errors) > lim_b.tracking_joint_error_max_rad

    # 3. Exact boundary with binary 1/64 s steps and tracking_grace_s = 4/64 s.
    dir_exact = tmp_path / "exact_grace"
    dir_exact.mkdir()
    lim_exact = dataclasses.replace(load_limits(), tracking_grace_s=4.0 / 64.0)
    clock_e = ManualClock(0.0)
    arm_e = SimArm(clock=clock_e, frame_period_s=1.0 / 64.0, time_constant_s=0.5)
    clock_e.advance(0.5 / 64.0)
    readings_e = [arm_e.read_state()]
    for _ in range(lim_exact.feedback_startup_readings_min - 1):
        clock_e.advance(1.0 / 64.0)
        readings_e.append(arm_e.read_state())
    hist_e, _ = start_feedback(readings_e, lim_exact)
    arm_e.enable(gravity_torque_nm(q_held))
    log_e = RunLog(dir_exact, backend="sim", limits=lim_exact, clock=lambda: 0.0)

    def wait_64hz(target_s: float) -> None:
        while clock_e() + 1e-12 < target_s:
            clock_e.advance(1.0 / 64.0)

    try:
        with pytest.raises(MoveFault) as exc_exact:
            move_joints(
                arm_e,
                q_goal,
                q_held_rad=q_held,
                history=hist_e,
                limits=lim_exact,
                run_log=log_e,
                clock=clock_e,
                wait_until=wait_64hz,
                stop_requested=lambda: False,
            )
    finally:
        log_e.close("exact_grace")
    assert exc_exact.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any(
        "for 0.0625 s" in r and "tracking_grace_s 0.0625" in r for r in exc_exact.value.reasons
    )


def test_move_joints_settle_timeout_when_joint_jammed_near_goal(tmp_path: Path) -> None:
    """Jamming joint1 between settle and tracking tolerances triggers settle_timeout_s."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.5, 0.3, 0.3, 0.1, -0.1, 0.2], dtype=float)
    jammed = False

    def wait_and_jam(target_s: float) -> None:
        nonlocal jammed
        _wait_until(clock)(target_s)
        gap = abs(float(q_goal[0] - arm.true_q_rad[0]))
        if (
            not jammed
            and limits.settle_joint_error_max_rad < gap < limits.tracking_joint_error_max_rad
        ):
            arm.set_jammed(1, True)
            jammed = True

    try:
        with pytest.raises(MoveFault) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=wait_and_jam,
                stop_requested=lambda: False,
            )
    finally:
        run_log.close("settle_timeout")

    assert jammed is True
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("settle_timeout_s" in r for r in exc_info.value.reasons)
    assert arm.command_log[-1].kind == "stop"

    # Confirm the timeout fired right when waited_s reached >= settle_timeout_s.
    cmd_entries = [e for e in arm.command_log if e.kind == "command"]
    n_planned = len(min_jerk_trajectory(q_held, q_goal, limits)[0])
    last_wp_t = cmd_entries[n_planned - 1].time_s
    last_read_t = _query_all(run_log.path, "SELECT MAX(read_time_s) FROM readings")[0][0]
    assert last_read_t - last_wp_t >= limits.settle_timeout_s


def test_move_joints_stop_flag_stops_and_holds_at_cycle_k(tmp_path: Path) -> None:
    """stop_requested returning True at cycle k stops with STOP_AND_ALERT and holds."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.8, 0.3, 0.3, 0.1, -0.1, 0.2], dtype=float)
    k = 10

    def stop_at_k() -> bool:
        sent_commands = sum(1 for e in arm.command_log if e.kind == "command")
        return sent_commands >= k

    try:
        with pytest.raises(MoveFault) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=_wait_until(clock),
                stop_requested=stop_at_k,
            )
    finally:
        run_log.close("stop_flag")

    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert exc_info.value.reasons == ("stop requested",)
    sent_commands = [e for e in arm.command_log if e.kind == "command"]
    assert len(sent_commands) == k
    assert arm.command_log[-1].kind == "stop"


def test_move_joints_run_log_failure_mid_move_stops_and_holds(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """If check_healthy raises RunLogError mid-move, move_joints holds and raises STOP_AND_ALERT."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.5, 0.3, 0.3, 0.1, -0.1, 0.2], dtype=float)
    calls = 0

    def failing_health() -> None:
        nonlocal calls
        calls += 1
        if calls >= 15:
            raise RunLogError("simulated writer failure")

    monkeypatch.setattr(run_log, "check_healthy", failing_health)

    try:
        with pytest.raises(MoveFault) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=_wait_until(clock),
                stop_requested=lambda: False,
            )
    finally:
        run_log.close("log_failed")

    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("run log:" in r and "simulated writer failure" in r for r in exc_info.value.reasons)
    assert arm.command_log[-1].kind == "stop"


def test_move_joints_per_cycle_recheck_refusal_becomes_stop_and_alert(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A mid-move check_waypoint failure raises STOP_AND_ALERT, not REFUSED, after k-1 sends."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.5, 0.3, 0.3, 0.1, -0.1, 0.2], dtype=float)
    n_planned = len(min_jerk_trajectory(q_held, q_goal, limits)[0])
    k = 7
    wp_calls = 0

    def fail_on_stream_k(q_prev, dq_prev, q_next, dq_next, dt_s, lim) -> None:
        nonlocal wp_calls
        wp_calls += 1
        # Since the 08b follow-up (D2), check_path does the check before the move, so
        # the k-th check_waypoint call is waypoint k's per-cycle re-check.
        if wp_calls == k:
            raise SafetyViolation(["synthetic mid-move breach"], FaultClass.REFUSED)
        check_waypoint(q_prev, dq_prev, q_next, dq_next, dt_s, lim)

    monkeypatch.setattr(commands_module, "check_waypoint", fail_on_stream_k)

    try:
        with pytest.raises(MoveFault) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=_wait_until(clock),
                stop_requested=lambda: False,
            )
    finally:
        run_log.close("recheck_failed")

    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any(
        f"waypoint {k} of {n_planned} failed its re-check" in r for r in exc_info.value.reasons
    )
    sent_commands = [e for e in arm.command_log if e.kind == "command"]
    assert len(sent_commands) == k - 1
    assert arm.command_log[-1].kind == "stop"


# --- 4. Temperature ladder, parking, precedence, lost bus, and after-fault ----


def test_move_joints_temperature_classes_parking_and_precedence(tmp_path: Path) -> None:
    """90 C -> SAFE_PARK (warning if parking=True), 125 C -> BACKSTOP, combined -> worst class."""
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.4, 0.2, 0.2, 0.0, 0.0, 0.0], dtype=float)

    # 1. 90 degC mid-move -> SAFE_PARK + hold.
    d1 = tmp_path / "t90"
    d1.mkdir()
    arm1, clk1, h1, lim1, log1 = _make_setup(d1)
    w1 = 0

    def wait_90(t: float) -> None:
        nonlocal w1
        w1 += 1
        _wait_until(clk1)(t)
        if w1 == 15:
            arm1.set_temperature_c(4, lim1.motor_temperature_park_and_cool_c)

    try:
        with pytest.raises(MoveFault) as exc1:
            move_joints(
                arm1,
                q_goal,
                q_held_rad=q_held,
                history=h1,
                limits=lim1,
                run_log=log1,
                clock=clk1,
                wait_until=wait_90,
                stop_requested=lambda: False,
            )
    finally:
        log1.close("safe_park")
    assert exc1.value.fault_class is FaultClass.SAFE_PARK
    assert arm1.command_log[-1].kind == "stop"

    # 2. 90 degC with parking=True -> move completes with warning logged.
    d2_hot = tmp_path / "t90_parking"
    d2_hot.mkdir()
    arm2, clk2, h2, lim2, log2 = _make_setup(d2_hot)
    w2 = 0

    def wait_90_park(t: float) -> None:
        nonlocal w2
        w2 += 1
        _wait_until(clk2)(t)
        if w2 == 15:
            arm2.set_temperature_c(4, lim2.motor_temperature_park_and_cool_c)

    try:
        res2 = move_joints(
            arm2,
            q_goal,
            q_held_rad=q_held,
            history=h2,
            limits=lim2,
            run_log=log2,
            clock=clk2,
            wait_until=wait_90_park,
            stop_requested=lambda: False,
            parking=True,
        )
    finally:
        log2.close("park_ok")
    assert res2.cycles > 0
    warn_rows = _query_all(log2.path, "SELECT joint, kind FROM events WHERE kind='warning_start'")
    assert ("joint4", "warning_start") in warn_rows

    # 3. 125 degC mid-move -> BACKSTOP + Layer 1 HOLD (never TORQUE_OFF inside move_joints).
    d3 = tmp_path / "t125"
    d3.mkdir()
    arm3, clk3, h3, lim3, log3 = _make_setup(d3)
    w3 = 0

    def wait_125(t: float) -> None:
        nonlocal w3
        w3 += 1
        _wait_until(clk3)(t)
        if w3 == 15:
            arm3.set_temperature_c(4, lim3.motor_temperature_final_c)

    try:
        with pytest.raises(MoveFault) as exc3:
            move_joints(
                arm3,
                q_goal,
                q_held_rad=q_held,
                history=h3,
                limits=lim3,
                run_log=log3,
                clock=clk3,
                wait_until=wait_125,
                stop_requested=lambda: False,
                parking=True,
            )
    finally:
        log3.close("backstop")
    assert exc3.value.fault_class is FaultClass.BACKSTOP
    assert arm3.command_log[-1].kind == "stop"
    assert arm3.command_log[-1].behaviour.value == "hold"

    # 4. 90 degC + stop_requested on the same cycle -> STOP_AND_ALERT listing both reasons.
    d4 = tmp_path / "t90_plus_stop"
    d4.mkdir()
    arm4, clk4, h4, lim4, log4 = _make_setup(d4)
    stop_now = False
    w4 = 0

    def wait_both(t: float) -> None:
        nonlocal w4, stop_now
        w4 += 1
        # Inject temperature BEFORE advancing clk4 so the frame sampled in this cycle carries 90 C.
        if w4 == 15:
            arm4.set_temperature_c(4, lim4.motor_temperature_park_and_cool_c)
            stop_now = True
        _wait_until(clk4)(t)

    try:
        with pytest.raises(MoveFault) as exc4:
            move_joints(
                arm4,
                q_goal,
                q_held_rad=q_held,
                history=h4,
                limits=lim4,
                run_log=log4,
                clock=clk4,
                wait_until=wait_both,
                stop_requested=lambda: stop_now,
            )
    finally:
        log4.close("combined")
    assert exc4.value.fault_class is FaultClass.STOP_AND_ALERT
    assert len(exc4.value.reasons) == 2
    assert any("motor_temperature_park_and_cool_c" in r for r in exc4.value.reasons)
    assert any("stop requested" in r for r in exc4.value.reasons)

    # 5. 125 degC + stop_requested on the same cycle -> BACKSTOP listing both reasons.
    d5 = tmp_path / "t125_plus_stop"
    d5.mkdir()
    arm5, clk5, h5, lim5, log5 = _make_setup(d5)
    stop_5 = False
    w5 = 0

    def wait_both_125(t: float) -> None:
        nonlocal w5, stop_5
        w5 += 1
        if w5 == 15:
            arm5.set_temperature_c(4, lim5.motor_temperature_final_c)
            stop_5 = True
        _wait_until(clk5)(t)

    try:
        with pytest.raises(MoveFault) as exc5:
            move_joints(
                arm5,
                q_goal,
                q_held_rad=q_held,
                history=h5,
                limits=lim5,
                run_log=log5,
                clock=clk5,
                wait_until=wait_both_125,
                stop_requested=lambda: stop_5,
            )
    finally:
        log5.close("combined_125")
    assert exc5.value.fault_class is FaultClass.BACKSTOP
    assert len(exc5.value.reasons) == 2
    assert any("motor_temperature_final_c" in r for r in exc5.value.reasons)
    assert any("stop requested" in r for r in exc5.value.reasons)


def test_move_joints_lost_bus_propagates_arm_backend_error_chained_to_fault(
    tmp_path: Path,
) -> None:
    """When bus is lost mid-move, hold fails and ArmBackendError propagates with MoveFault cause."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([0.4, 0.2, 0.2, 0.0, 0.0, 0.0], dtype=float)
    waits = 0

    def wait_and_drop_bus(target_s: float) -> None:
        nonlocal waits
        waits += 1
        _wait_until(clock)(target_s)
        if waits == 15:
            arm.lose_bus()

    try:
        with pytest.raises(ArmBackendError) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=wait_and_drop_bus,
                stop_requested=lambda: False,
            )
    finally:
        run_log.close("bus_lost")

    cause = exc_info.value.__cause__
    assert isinstance(cause, MoveFault)
    assert cause.fault_class is FaultClass.STOP_AND_ALERT
    assert any("read_state failed" in r for r in cause.reasons)


def test_move_joints_first_waypoint_send_failure_holds_and_handles_dead_bus(
    tmp_path: Path,
) -> None:
    """First command_position ArmBackendError triggers stop(HOLD) and chains on dead bus."""
    q_held = np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_goal = np.array([0.4, 0.2, 0.2, 0.0, 0.0, 0.0], dtype=float)

    # 1. Live bus refuses the first send: move_joints still calls stop(HOLD) and keeps q_held.
    dir_live = tmp_path / "live_bus"
    dir_live.mkdir()
    arm1, clk1, hist1, lim1, log1 = _make_setup(dir_live, q_init=q_held)
    before_len = len(arm1.command_log)

    def fail_first_send(q: np.ndarray, dq: np.ndarray, tau: np.ndarray) -> None:
        raise ArmBackendError("simulated partial CAN write on waypoint 1")

    arm1.command_position = fail_first_send  # type: ignore[method-assign]
    try:
        with pytest.raises(MoveFault) as exc_live:
            move_joints(
                arm1,
                q_goal,
                q_held_rad=q_held,
                history=hist1,
                limits=lim1,
                run_log=log1,
                clock=clk1,
                wait_until=_wait_until(clk1),
                stop_requested=lambda: False,
            )
    finally:
        log1.close("first_send_refused")

    assert exc_live.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("command_position failed" in r for r in exc_live.value.reasons)
    np.testing.assert_array_equal(exc_live.value.q_held_rad, q_held)
    assert exc_live.value.q_held_rad.flags.writeable is False
    new_cmds = arm1.command_log[before_len:]
    assert len(new_cmds) == 1
    assert new_cmds[0].kind == "stop"
    assert new_cmds[0].behaviour.value == "hold"
    assert _query_all(log1.path, "SELECT kind FROM commands ORDER BY rowid") == [("stop_hold",)]
    assert _query_all(log1.path, "SELECT kind, fault_class FROM events ORDER BY rowid") == [
        ("move_start", None),
        ("fault", "stop_and_alert"),
    ]

    # 2. Dead bus during first send: hold fails and ArmBackendError propagates chained to MoveFault.
    dir_dead = tmp_path / "dead_bus"
    dir_dead.mkdir()
    arm2, clk2, hist2, lim2, log2 = _make_setup(dir_dead, q_init=q_held)

    def lose_bus_on_first_send(q: np.ndarray, dq: np.ndarray, tau: np.ndarray) -> None:
        arm2.lose_bus()
        raise ArmBackendError("bus dropped during waypoint 1")

    arm2.command_position = lose_bus_on_first_send  # type: ignore[method-assign]
    try:
        with pytest.raises(ArmBackendError, match="cannot send stop\\(hold\\)") as exc_dead:
            move_joints(
                arm2,
                q_goal,
                q_held_rad=q_held,
                history=hist2,
                limits=lim2,
                run_log=log2,
                clock=clk2,
                wait_until=_wait_until(clk2),
                stop_requested=lambda: False,
            )
    finally:
        log2.close("first_send_dead_bus")

    cause = exc_dead.value.__cause__
    assert isinstance(cause, MoveFault)
    assert cause.fault_class is FaultClass.STOP_AND_ALERT
    assert any("command_position failed" in r for r in cause.reasons)
    np.testing.assert_array_equal(cause.q_held_rad, q_held)
    assert _query_all(log2.path, "SELECT kind, fault_class FROM events ORDER BY rowid") == [
        ("move_start", None),
        ("fault", "stop_and_alert"),
        ("fault", None),
    ]


def test_move_joints_fault_history_and_q_held_let_session_keep_watching(tmp_path: Path) -> None:
    """After stopping mid-move, MoveFault.history passes next reads while old history faults."""
    arm, clock, initial_history, limits, run_log = _make_setup(tmp_path)
    q_held = np.zeros(N_JOINTS, dtype=float)
    q_goal = np.array([1.0, 0.5, 0.5, 0.25, -0.25, 0.75], dtype=float)
    k = 150

    try:
        with pytest.raises(MoveFault) as exc_info:
            move_joints(
                arm,
                q_goal,
                q_held_rad=q_held,
                history=initial_history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=_wait_until(clock),
                stop_requested=lambda: sum(1 for e in arm.command_log if e.kind == "command") >= k,
            )
    finally:
        run_log.close("after_fault")

    fault = exc_info.value
    last_cmd = [e for e in arm.command_log if e.kind == "command"][-1]
    np.testing.assert_array_equal(fault.q_held_rad, last_cmd.q_rad)
    assert fault.q_held_rad.flags.writeable is False
    # Confirm the arm actually moved past jump_max from the pre-move pose.
    assert np.max(np.abs(fault.history.last_good_q_rad - initial_history.last_good_q_rad)) > (
        limits.feedback_jump_max_rad
    )

    # MoveFault.history judges the held arm cleanly across further cycles.
    hist = fault.history
    for _ in range(10):
        clock.advance(CONTROL_PERIOD_S)
        hist, w = check_state(arm.read_state(), hist, limits)
        assert w == ()

    # The pre-move history rejects the arm at its new pose (moved well beyond jump_max).
    clock.advance(CONTROL_PERIOD_S)
    held_state = arm.read_state()
    with pytest.raises(SafetyViolation):
        hist_bad, _ = check_state(held_state, initial_history, limits)
        clock.advance(CONTROL_PERIOD_S)
        check_state(arm.read_state(), hist_bad, limits)


# --- 5. Malformed call validation before first read ---------------------------


def test_move_joints_rejects_malformed_arguments_before_reading_arm(tmp_path: Path) -> None:
    """Wrong types, shapes, or non-finite values raise before arm.read_state is ever called."""
    arm, clock, history, limits, run_log = _make_setup(tmp_path)
    q_ok = np.zeros(N_JOINTS, dtype=float)
    read_calls = 0
    real_read_state = arm.read_state

    def counting_read() -> JointState:
        nonlocal read_calls
        read_calls += 1
        return real_read_state()

    arm.read_state = counting_read  # type: ignore[method-assign]

    bad_type_cases = [
        {"arm": "not an arm"},
        {"q_goal_rad": [True] * N_JOINTS},
        {"q_held_rad": ["0.0"] * N_JOINTS},
        {"history": "not history"},
        {"limits": "not limits"},
        {"run_log": "not run_log"},
        {"clock": "not callable"},
        {"wait_until": "not callable"},
        {"stop_requested": "not callable"},
        {"parking": 1},
    ]
    bad_value_cases = [
        {"q_goal_rad": np.zeros(5)},
        {"q_goal_rad": [math.nan, 0.0, 0.0, 0.0, 0.0, 0.0]},
        {"q_held_rad": [math.inf, 0.0, 0.0, 0.0, 0.0, 0.0]},
    ]

    try:
        for override in bad_type_cases:
            kwargs = {
                "arm": arm,
                "q_goal_rad": q_ok,
                "q_held_rad": q_ok,
                "history": history,
                "limits": limits,
                "run_log": run_log,
                "clock": clock,
                "wait_until": _wait_until(clock),
                "stop_requested": lambda: False,
                "parking": False,
                **override,
            }
            with pytest.raises(TypeError):
                move_joints(
                    kwargs.pop("arm"),
                    kwargs.pop("q_goal_rad"),
                    **kwargs,
                )

        for override in bad_value_cases:
            kwargs = {
                "arm": arm,
                "q_goal_rad": q_ok,
                "q_held_rad": q_ok,
                "history": history,
                "limits": limits,
                "run_log": run_log,
                "clock": clock,
                "wait_until": _wait_until(clock),
                "stop_requested": lambda: False,
                "parking": False,
                **override,
            }
            with pytest.raises(ValueError):
                move_joints(
                    kwargs.pop("arm"),
                    kwargs.pop("q_goal_rad"),
                    **kwargs,
                )
    finally:
        run_log.close("type_checks")

    assert read_calls == 0


# --- 6. hold_joints and move_start parking field (sub-plan 08b D3, D11) -----


def test_hold_joints_sends_q_held_and_gravity_until_callback_returns_true(tmp_path: Path) -> None:
    """hold_joints sends (q_held, 0, g(q_held)) every cycle until until(history) returns True."""
    q_held = np.array([0.2, 0.3, 0.4, 0.05, -0.05, 0.1], dtype=float)
    arm, clock, history, limits, run_log = _make_setup(tmp_path, q_init=q_held)
    before_len = len(arm.command_log)
    expected_tau = gravity_torque_nm(q_held)
    cycles_seen = 0

    def stop_after_five(hist: FeedbackHistory) -> bool:
        nonlocal cycles_seen
        assert isinstance(hist, FeedbackHistory)
        cycles_seen += 1
        return cycles_seen >= 5

    try:
        final_hist = hold_joints(
            arm,
            q_held_rad=q_held,
            history=history,
            limits=limits,
            run_log=run_log,
            clock=clock,
            wait_until=_wait_until(clock),
            stop_requested=lambda: False,
            until=stop_after_five,
        )
    finally:
        run_log.close("hold_ok")

    assert isinstance(final_hist, FeedbackHistory)
    hold_cmds = arm.command_log[before_len:]
    assert len(hold_cmds) == 5
    for entry in hold_cmds:
        assert entry.kind == "command"
        np.testing.assert_array_equal(entry.q_rad, q_held)
        np.testing.assert_array_equal(entry.dq_rad_s, np.zeros(N_JOINTS))
        np.testing.assert_allclose(entry.tau_ff_nm, expected_tau)
    assert _query_all(run_log.path, "SELECT COUNT(*) FROM commands") == [(5,)]


def test_hold_joints_stale_feedback_raises_stop_and_alert_after_hold(tmp_path: Path) -> None:
    """Paused feedback during a plain hold stops with stop(HOLD) and raises STOP_AND_ALERT."""
    q_held = np.array([0.1, 0.2, 0.2, 0.0, 0.0, 0.0], dtype=float)
    arm, clock, history, limits, run_log = _make_setup(tmp_path, q_init=q_held)
    seen = 0

    def pause_on_cycle_two(hist: FeedbackHistory) -> bool:
        nonlocal seen
        seen += 1
        if seen == 2:
            arm.set_feedback_paused(2, True)
        return False

    try:
        with pytest.raises(MoveFault) as exc_info:
            hold_joints(
                arm,
                q_held_rad=q_held,
                history=history,
                limits=limits,
                run_log=run_log,
                clock=clock,
                wait_until=_wait_until(clock),
                stop_requested=lambda: False,
                until=pause_on_cycle_two,
            )
    finally:
        run_log.close("hold_stale")

    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint2" in r and "stale" in r for r in exc_info.value.reasons)
    assert arm.command_log[-1].kind == "stop"
    assert arm.command_log[-1].behaviour.value == "hold"


def test_hold_joints_alerted_continues_through_stale_and_raises_on_backstop_or_lost_bus(
    tmp_path: Path,
) -> None:
    """With alerted=True, stale holds keep going; 125 C raises BACKSTOP and lost bus raises."""
    q_held = np.array([0.1, 0.2, 0.2, 0.0, 0.0, 0.0], dtype=float)

    # 1. Stale feedback does not raise; 125 C raises BACKSTOP.
    dir_hot = tmp_path / "alerted_hot"
    dir_hot.mkdir()
    arm1, clk1, h1, lim1, log1 = _make_setup(dir_hot, q_init=q_held)
    arm1.set_feedback_paused(2, True)
    seen1 = 0

    def heat_after_ten(hist: FeedbackHistory) -> bool:
        nonlocal seen1
        seen1 += 1
        if seen1 == 10:
            arm1.set_temperature_c(4, lim1.motor_temperature_final_c)
        return False

    try:
        with pytest.raises(MoveFault) as exc1:
            hold_joints(
                arm1,
                q_held_rad=q_held,
                history=h1,
                limits=lim1,
                run_log=log1,
                clock=clk1,
                wait_until=_wait_until(clk1),
                stop_requested=lambda: False,
                until=heat_after_ten,
                alerted=True,
            )
    finally:
        log1.close("alerted_backstop")

    assert seen1 >= 10
    assert exc1.value.fault_class is FaultClass.BACKSTOP
    assert any("motor_temperature_final_c" in r for r in exc1.value.reasons)

    # 2. Lost bus (read_state ArmBackendError) is never swallowed by alerted=True.
    dir_bus = tmp_path / "alerted_lost_bus"
    dir_bus.mkdir()
    arm2, clk2, h2, lim2, log2 = _make_setup(dir_bus, q_init=q_held)
    seen2 = 0

    def drop_bus_after_three(hist: FeedbackHistory) -> bool:
        nonlocal seen2
        seen2 += 1
        if seen2 == 3:
            arm2.lose_bus()
        return False

    try:
        with pytest.raises(ArmBackendError) as exc2:
            hold_joints(
                arm2,
                q_held_rad=q_held,
                history=h2,
                limits=lim2,
                run_log=log2,
                clock=clk2,
                wait_until=_wait_until(clk2),
                stop_requested=lambda: False,
                until=drop_bus_after_three,
                alerted=True,
            )
    finally:
        log2.close("alerted_lost_bus")

    assert isinstance(exc2.value.__cause__, MoveFault)
    assert exc2.value.__cause__.fault_class is FaultClass.STOP_AND_ALERT


def test_hold_joints_validates_arguments_and_move_start_names_parking(tmp_path: Path) -> None:
    """hold_joints checks arguments before read_state; move_start records parking flag."""
    d_bad = tmp_path / "bad_args"
    d_bad.mkdir()
    arm, clk, h, lim, log = _make_setup(d_bad)
    try:
        with pytest.raises(ValueError):
            hold_joints(
                arm,
                q_held_rad=np.array([math.nan, 0.0, 0.0, 0.0, 0.0, 0.0]),
                history=h,
                limits=lim,
                run_log=log,
                clock=clk,
                wait_until=_wait_until(clk),
                stop_requested=lambda: False,
                until=lambda _: True,
            )
        with pytest.raises(TypeError):
            hold_joints(
                arm,
                q_held_rad=np.zeros(N_JOINTS),
                history=h,
                limits=lim,
                run_log=log,
                clock=clk,
                wait_until=_wait_until(clk),
                stop_requested=lambda: False,
                until="not callable",  # type: ignore[arg-type]
            )
        with pytest.raises(TypeError):
            hold_joints(
                arm,
                q_held_rad=np.zeros(N_JOINTS),
                history=h,
                limits=lim,
                run_log=log,
                clock=clk,
                wait_until=_wait_until(clk),
                stop_requested=lambda: False,
                until=lambda _: True,
                alerted=1,  # type: ignore[arg-type]
            )
    finally:
        log.close("bad_args")

    # Verify move_start records parking True and parking False.
    for parking_flag in (False, True):
        sub = tmp_path / f"parking_{parking_flag}"
        sub.mkdir()
        arm_p, clk_p, h_p, lim_p, log_p = _make_setup(sub)
        try:
            move_joints(
                arm_p,
                np.zeros(N_JOINTS),
                q_held_rad=np.zeros(N_JOINTS),
                history=h_p,
                limits=lim_p,
                run_log=log_p,
                clock=clk_p,
                wait_until=_wait_until(clk_p),
                stop_requested=lambda: False,
                parking=parking_flag,
            )
        finally:
            log_p.close("parking_done")
        msgs = _query_all(log_p.path, "SELECT message FROM events WHERE kind='move_start'")
        assert len(msgs) == 1
        assert f"parking {parking_flag}" in msgs[0][0]


class _DriftingArm:
    """Wrap SimArm and add a controlled per-reading drift offset to one joint (test 6b)."""

    def __init__(self, inner: SimArm, *, joint_idx: int, step_rad: float) -> None:
        self._inner = inner
        self._joint_idx = joint_idx
        self._step_rad = step_rad
        self.offset_rad = 0.0
        self.drift_enabled = False
        self.recorded_states: list[JointState] = []

    def enable(self, tau_ff_nm: np.ndarray) -> None:
        self._inner.enable(tau_ff_nm)

    def command_position(
        self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
    ) -> None:
        self._inner.command_position(q_rad, dq_rad_s, tau_ff_nm)

    def stop(self, behaviour) -> None:
        self._inner.stop(behaviour)

    def read_state(self) -> JointState:
        raw = self._inner.read_state()
        if self.drift_enabled:
            self.offset_rad += self._step_rad
        q = raw.q_rad.copy()
        q[self._joint_idx] += self.offset_rad
        state = JointState(
            q_rad=q,
            torque_nm=raw.torque_nm,
            temp_c=raw.temp_c,
            age_s=raw.age_s,
            seq=raw.seq,
            fault_flags=raw.fault_flags,
            read_time_s=raw.read_time_s,
        )
        self.recorded_states.append(state)
        return state


def test_hold_joints_alerted_tracks_slow_drift_through_95c_and_backstops_at_125c(
    tmp_path: Path,
) -> None:
    """Alerted hold follows slow drift past jump_max so 125 C backstop still fires (test 6b)."""
    # Part A: Joint 4 at 95 C drifting 0.005 rad/cycle (> 0.025 rad after 6 cycles) with
    # joint 1 stale; at cycle 20 joint 4 hits 125 C and BACKSTOP MUST fire with all reasons.
    d1 = tmp_path / "drift_backstop"
    d1.mkdir()
    sim1, clk1, h1, lim1, log1 = _make_setup(d1)
    arm1 = _DriftingArm(sim1, joint_idx=3, step_rad=0.005)
    sim1.set_temperature_c(4, 95.0)
    sim1.set_feedback_paused(1, True)
    # Advance past feedback_age_max_s so joint 1 is stale from cycle 0, and 95 C has arrived.
    clk1.advance(lim1.feedback_age_max_s + 2.0 * CONTROL_PERIOD_S)
    arm1.drift_enabled = True

    suppressed_batches: list[list[tuple[FaultClass, str]]] = []
    cycles = 0

    def until_25(h: FeedbackHistory) -> bool:
        nonlocal cycles
        cycles += 1
        if cycles == 18:
            sim1.set_temperature_c(4, lim1.motor_temperature_final_c)
        return cycles >= 40

    try:
        with pytest.raises(MoveFault) as exc_backstop:
            hold_joints(
                arm1,
                q_held_rad=np.zeros(N_JOINTS),
                history=h1,
                limits=lim1,
                run_log=log1,
                clock=clk1,
                wait_until=_wait_until(clk1),
                stop_requested=lambda: False,
                until=until_25,
                alerted=True,
                note_suppressed=lambda fs: suppressed_batches.append(list(fs)),
            )
    finally:
        log1.close("drift_backstop")

    assert exc_backstop.value.fault_class is FaultClass.BACKSTOP
    assert arm1.offset_rad > lim1.feedback_jump_max_rad
    assert any("motor_temperature_final_c" in r for r in exc_backstop.value.reasons)
    assert any("joint1" in r and "stale" in r for r in exc_backstop.value.reasons)
    # Suppressed batches before 125 C carried both STOP_AND_ALERT and SAFE_PARK separately.
    assert len(suppressed_batches) >= 15
    assert any(fc is FaultClass.SAFE_PARK for fc, _ in suppressed_batches[0])
    assert any(fc is FaultClass.STOP_AND_ALERT for fc, _ in suppressed_batches[0])

    # Part B (negative control): replaying the exact same recorded readings with a frozen
    # history (pre-fix behavior) NEVER raises BACKSTOP because drift > jump_max blinds it.
    frozen_saw_backstop = False
    for st in arm1.recorded_states:
        try:
            check_state(st, h1, lim1)
        except SafetyViolation as err:
            if err.fault_class is FaultClass.BACKSTOP:
                frozen_saw_backstop = True
    assert frozen_saw_backstop is False

    # Part C: outside an alerted hold, MoveFault.history is still the pre-fault history.
    d2 = tmp_path / "non_alerted_history"
    d2.mkdir()
    sim2, clk2, h2, lim2, log2 = _make_setup(d2)
    sim2.set_temperature_c(4, 95.0)
    clk2.advance(2.0 * CONTROL_PERIOD_S)
    try:
        with pytest.raises(MoveFault) as exc_plain:
            hold_joints(
                sim2,
                q_held_rad=np.zeros(N_JOINTS),
                history=h2,
                limits=lim2,
                run_log=log2,
                clock=clk2,
                wait_until=_wait_until(clk2),
                stop_requested=lambda: False,
                until=lambda _: False,
                alerted=False,
            )
        # Part D: malformed note_suppressed raises TypeError before reading.
        with pytest.raises(TypeError, match="note_suppressed"):
            hold_joints(
                sim2,
                q_held_rad=np.zeros(N_JOINTS),
                history=h2,
                limits=lim2,
                run_log=log2,
                clock=clk2,
                wait_until=_wait_until(clk2),
                stop_requested=lambda: False,
                until=lambda _: True,
                note_suppressed="not_callable",  # type: ignore[arg-type]
            )
    finally:
        log2.close("non_alerted_history")

    assert exc_plain.value.fault_class is FaultClass.SAFE_PARK
    np.testing.assert_array_equal(exc_plain.value.history.last_seq, h2.last_seq)
    np.testing.assert_array_equal(exc_plain.value.history.last_good_q_rad, h2.last_good_q_rad)
