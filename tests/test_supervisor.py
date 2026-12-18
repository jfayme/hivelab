"""Session, fault-drill, signal, latch, and contract tests for ``hivelab.supervisor``."""

import contextlib
import math
import signal
import sqlite3
import threading
from collections import deque
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import hivelab.supervisor as supervisor_module
from hivelab.arm.backend import ArmBackendError, JointState, StopBehaviour
from hivelab.arm.sim import ManualClock, SimArm
from hivelab.commands import MoveFault
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS, RUNLOG_BYTES_PER_S
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import gravity_torque_nm
from hivelab.runlog import RunLog, RunLogError
from hivelab.safety.gate import SafetyViolation, check_waypoint
from hivelab.safety.limits import RobotLimits, load_limits
from hivelab.supervisor import (
    Acknowledge,
    ArmController,
    ClearLatch,
    Enable,
    End,
    MoveTo,
    Operator,
    Request,
    SessionError,
    SessionState,
    TorqueOff,
)

# Clear pose A (all waypoints from/to park pass the gate cleanly).
_POSE_A = np.array([0.4, 0.25, 0.25, 0.1, -0.1, 0.2], dtype=float)
# Seeded path park -> B -> C where C -> park fails check_waypoint (08b step 5).
_POSE_B = np.array([-0.9116, 0.1046, 1.2194, -0.968, -1.3135, 0.2132], dtype=float)
_POSE_C = np.array([-1.9075, 0.5066, 2.6991, -0.044, -0.9937, 0.5336], dtype=float)


class _ScriptedOperator:
    """Deterministic Operator driving scripted requests and recording alerts."""

    def __init__(self, script: list[tuple[Callable[[], bool], Request]] | None = None) -> None:
        self._steps: deque[tuple[Callable[[], bool], object]] = deque(script or [])
        self.alerts: list[str] = []

    def poll(self) -> object | None:
        if self._steps and self._steps[0][0]():
            _, request = self._steps.popleft()
            return request
        return None

    def alert(self, message: str) -> None:
        self.alerts.append(message)


def _query_all(db_path: Path, sql: str) -> list[tuple]:
    """Read SQLite rows from a separate connection."""
    with contextlib.closing(sqlite3.connect(db_path)) as con:
        return con.execute(sql).fetchall()


def _make_sim_env(
    tmp_path: Path,
    *,
    q_init: np.ndarray | None = None,
    time_constant_s: float = 0.05,
    limits: RobotLimits | None = None,
    on_wait: Callable[[int, float], None] | None = None,
    max_waits: int = 10_000,
) -> tuple[SimArm, ManualClock, RobotLimits, RunLog, Callable[[float], None]]:
    """Build SimArm (half-period offset clock), RunLog (still clock), and wait_until."""
    lim = load_limits() if limits is None else limits
    clock = ManualClock(0.0)
    arm = SimArm(q_rad=q_init, clock=clock, time_constant_s=time_constant_s)
    # Start the drill clock half a frame period off the grid (step 07 re-review, MINOR 3).
    clock.advance(0.5 * CONTROL_PERIOD_S)
    run_log = RunLog(tmp_path, backend="sim", limits=lim, clock=lambda: 0.0)
    wait_count = 0

    def wait_until(target_s: float) -> None:
        nonlocal wait_count
        wait_count += 1
        if wait_count > max_waits:
            raise AssertionError(
                f"scripted drill stalled after {max_waits} waits at t={clock():.3f}s"
            )
        delta = target_s - clock()
        if delta > 0.0:
            clock.advance(delta)
        if on_wait is not None:
            on_wait(wait_count, clock())

    return arm, clock, lim, run_log, wait_until


# --- 1. Full session flow & D2 state transitions ------------------------------


def test_session_end_to_end_idle_holding_moving_park_end(tmp_path: Path) -> None:
    """Enable -> MoveTo A -> MoveTo park -> End transitions cleanly and restores signals."""
    controller: ArmController | None = None
    in_pose_a = False

    def at_pose_a() -> bool:
        nonlocal in_pose_a
        if controller is not None and controller.state is SessionState.HOLDING:
            if float(np.max(np.abs(arm.true_q_rad - _POSE_A))) <= 0.01:
                in_pose_a = True
        return in_pose_a

    def at_park_after_a() -> bool:
        return (
            in_pose_a
            and controller is not None
            and controller.state is SessionState.HOLDING
            and float(np.max(np.abs(arm.true_q_rad - limits.park_pose_rad))) <= 0.01
        )

    op = _ScriptedOperator(
        [
            (lambda: controller is not None and controller.state is SessionState.IDLE, Enable()),
            (
                lambda: controller is not None and controller.state is SessionState.HOLDING,
                MoveTo(_POSE_A),
            ),
            (at_pose_a, MoveTo(np.zeros(N_JOINTS))),
            (at_park_after_a, End()),
        ]
    )
    assert isinstance(op, Operator)

    arm, clock, limits, run_log, wait_until = _make_sim_env(tmp_path)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=600.0,
    )
    prev_sigint = signal.getsignal(signal.SIGINT)
    prev_sigterm = signal.getsignal(signal.SIGTERM)

    try:
        final_state = controller.run()
    finally:
        run_log.close("session_done")

    assert final_state is SessionState.IDLE
    assert controller.state is SessionState.IDLE
    assert arm.is_enabled is False
    assert signal.getsignal(signal.SIGINT) is prev_sigint
    assert signal.getsignal(signal.SIGTERM) is prev_sigterm
    assert op.alerts == []

    # Verify command log order: enable -> commands/holds -> stop(TORQUE_OFF).
    assert arm.command_log[0].kind == "enable"
    assert arm.command_log[-1].kind == "stop"
    assert arm.command_log[-1].behaviour is StopBehaviour.TORQUE_OFF
    # Hold commands send zero velocity and exact gravity torque at held target.
    cmd_entries = [e for e in arm.command_log if e.kind == "command"]
    n_to_a = len(min_jerk_trajectory(limits.park_pose_rad, _POSE_A, limits)[0])
    n_back = len(min_jerk_trajectory(_POSE_A, limits.park_pose_rad, limits)[0])
    # At least one hold cycle after Enable, at A, and at park before End executes.
    assert len(cmd_entries) >= n_to_a + n_back + 3
    first_hold = cmd_entries[0]
    np.testing.assert_allclose(first_hold.dq_rad_s, np.zeros(N_JOINTS))
    np.testing.assert_allclose(first_hold.tau_ff_nm, gravity_torque_nm(first_hold.q_rad))

    # Run log records state transitions, requests, and stop_torque_off.
    states = [
        r[0] for r in _query_all(run_log.path, "SELECT message FROM events WHERE kind='state'")
    ]
    assert any("IDLE -> HOLDING" in s and "startup readings in cycles" in s for s in states)
    assert any("HOLDING -> MOVING: MoveTo" in s for s in states)
    assert any("MOVING -> HOLDING: the move settled" in s for s in states)
    assert any("HOLDING -> IDLE: End at the park pose" in s for s in states)

    reqs = [
        r[0] for r in _query_all(run_log.path, "SELECT message FROM events WHERE kind='request'")
    ]
    assert len(reqs) == 4
    assert all("accepted" in msg for msg in reqs)
    cmds_sql = _query_all(run_log.path, "SELECT kind FROM commands ORDER BY rowid")
    assert cmds_sql[0] == ("enable",)
    assert cmds_sql[-1] == ("stop_torque_off",)


# --- 2. Fault responses: REFUSED, STOP_AND_ALERT, SAFE_PARK, BACKSTOP ---------


def test_session_refused_move_stays_holding_and_keeps_command_log(tmp_path: Path) -> None:
    """Out-of-limit MoveTo alerts with every reason, holds unchanged, and accepts next MoveTo."""
    controller: ArmController | None = None
    q_bad = np.array([0.0, 3.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_next = np.array([0.2, 0.1, 0.1, 0.0, 0.0, 0.0], dtype=float)

    op = _ScriptedOperator(
        [
            (lambda: controller is not None and controller.state is SessionState.IDLE, Enable()),
            (
                lambda: controller is not None and controller.state is SessionState.HOLDING,
                MoveTo(q_bad),
            ),
            (lambda: any("MoveTo refused" in a for a in op.alerts), MoveTo(q_next)),
            (
                lambda: (
                    controller is not None
                    and controller.state is SessionState.HOLDING
                    and float(np.max(np.abs(arm.true_q_rad - q_next))) <= 0.01
                ),
                TorqueOff(),
            ),
            (lambda: any("TorqueOff" in msg for msg in op.alerts) or True, End()),
        ]
    )
    # Wait cleanly until state returns to IDLE after TorqueOff before End.
    op._steps[-1] = (
        lambda: (
            controller is not None
            and controller.state is SessionState.IDLE
            and any("MoveTo refused" in a for a in op.alerts)
        ),
        End(),
    )

    arm, clock, limits, run_log, wait_until = _make_sim_env(tmp_path)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        assert controller.run() is SessionState.IDLE
    finally:
        run_log.close("refused_done")

    assert any("MoveTo refused" in a and "joint2" in a for a in op.alerts)
    # Next MoveTo succeeded and moved the arm to q_next.
    assert np.any(
        [
            np.allclose(e.q_rad, q_next)
            for e in arm.command_log
            if e.kind == "command" and e.q_rad is not None
        ]
    )
    # No command ever targeted q_bad.
    assert not any(
        np.allclose(e.q_rad, q_bad)
        for e in arm.command_log
        if e.kind == "command" and e.q_rad is not None
    )


def test_session_stop_and_alert_holds_refuses_moveto_until_acknowledge(tmp_path: Path) -> None:
    """STOP_AND_ALERT holds q_held, blocks MoveTo until Acknowledge, then accepts MoveTo."""
    controller: ArmController | None = None
    paused = False
    unpaused_at_s: float | None = None
    tried_before_ack = False
    acknowledged = False

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal paused
        if not paused and sum(1 for e in arm.command_log if e.kind == "command") >= 15:
            arm.set_feedback_paused(2, True)
            paused = True

    def should_try_blocked_move() -> bool:
        return any("Acknowledge, then MoveTo" in a for a in op.alerts)

    def should_ack() -> bool:
        nonlocal unpaused_at_s, tried_before_ack
        if any("an alert is pending" in a for a in op.alerts) and not tried_before_ack:
            if unpaused_at_s is None:
                # Resume feedback at least two control cycles before Acknowledge so
                # SimArm delivers a fresh joint-2 frame before hold_joints cycle 0 reads.
                arm.set_feedback_paused(2, False)
                unpaused_at_s = clock()
                return False
            if clock() >= unpaused_at_s + 2.0 * CONTROL_PERIOD_S:
                tried_before_ack = True
                return True
        return False

    def should_move_after_ack() -> bool:
        nonlocal acknowledged
        # Next poll after Acknowledge runs once ArmController returns to plain HOLDING.
        if tried_before_ack and not acknowledged:
            acknowledged = True
            return True
        return False

    q_follow = np.array([0.5, 0.25, 0.25, 0.0, 0.0, 0.0], dtype=float)
    op = _ScriptedOperator(
        [
            (lambda: controller is not None and controller.state is SessionState.IDLE, Enable()),
            (
                lambda: controller is not None and controller.state is SessionState.HOLDING,
                MoveTo(_POSE_A),
            ),
            (should_try_blocked_move, MoveTo(q_follow)),
            (should_ack, Acknowledge()),
            (should_move_after_ack, MoveTo(q_follow)),
            (
                lambda: (
                    acknowledged
                    and controller is not None
                    and controller.state is SessionState.HOLDING
                    and float(np.max(np.abs(arm.true_q_rad - q_follow))) <= 0.01
                ),
                TorqueOff(),
            ),
            (lambda: acknowledged and controller.state is SessionState.IDLE, End()),
        ]
    )

    arm, clock, limits, run_log, wait_until = _make_sim_env(tmp_path, on_wait=on_wait)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        assert controller.run() is SessionState.IDLE
    finally:
        run_log.close("stop_and_alert_done")

    # After stop(HOLD), held commands held the target until q_follow was sent post-Acknowledge.
    stop_hold_idx = next(
        i
        for i, e in enumerate(arm.command_log)
        if e.kind == "stop" and e.behaviour is StopBehaviour.HOLD
    )
    q_stopped = arm.command_log[stop_hold_idx - 1].q_rad
    assert q_stopped is not None
    assert not np.allclose(q_stopped, q_follow)
    assert any("MoveTo" in a and "Acknowledge first" in a for a in op.alerts)
    assert np.any(
        [
            np.allclose(e.q_rad, q_follow)
            for e in arm.command_log[stop_hold_idx + 1 :]
            if e.kind == "command" and e.q_rad is not None
        ]
    )


def test_session_safe_park_clear_path_parks_torques_off_and_latches(tmp_path: Path) -> None:
    """90 C mid-move triggers SAFE_PARK (parking=True), stop_torque_off, and LATCHED."""
    controller: ArmController | None = None
    heated = False

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal heated
        if not heated and sum(1 for e in arm.command_log if e.kind == "command") >= 25:
            arm.set_temperature_c(4, limits.motor_temperature_park_and_cool_c)
            heated = True

    op = _ScriptedOperator(
        [
            (lambda: controller is not None and controller.state is SessionState.IDLE, Enable()),
            (
                lambda: controller is not None and controller.state is SessionState.HOLDING,
                MoveTo(_POSE_A),
            ),
            (lambda: controller is not None and controller.state is SessionState.LATCHED, End()),
        ]
    )

    arm, clock, limits, run_log, wait_until = _make_sim_env(tmp_path, on_wait=on_wait)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        final_state = controller.run()
    finally:
        run_log.close("safe_park_clear")

    assert final_state is SessionState.LATCHED
    assert arm.is_enabled is False
    assert arm.command_log[-1].kind == "stop"
    assert arm.command_log[-1].behaviour is StopBehaviour.TORQUE_OFF
    move_starts = _query_all(
        run_log.path, "SELECT message FROM events WHERE kind='move_start' ORDER BY rowid"
    )
    assert len(move_starts) == 2
    assert "parking False" in move_starts[0][0]
    assert "parking True" in move_starts[1][0]
    assert any("LATCHED: parked after a safe park" in a for a in op.alerts)


def test_session_safe_park_blocked_path_holds_retries_on_ack_and_backstops_at_125c(
    tmp_path: Path,
) -> None:
    """When park path is blocked, 90 C holds & alerts once; Ack retries park; 125 C latches."""
    # Sanity-prove the seeded pose C -> park really fails check_waypoint.
    limits = load_limits()
    q_to_park, dq_to_park = min_jerk_trajectory(_POSE_C, limits.park_pose_rad, limits)
    with pytest.raises(SafetyViolation):
        for i in range(len(q_to_park)):
            qp = _POSE_C if i == 0 else q_to_park[i - 1]
            dqp = np.zeros(N_JOINTS) if i == 0 else dq_to_park[i - 1]
            check_waypoint(qp, dqp, q_to_park[i], dq_to_park[i], CONTROL_PERIOD_S, limits)

    controller: ArmController | None = None
    phase = "init"

    def reached_b() -> bool:
        nonlocal phase
        if (
            phase == "moving_b"
            and controller is not None
            and controller.state is SessionState.HOLDING
            and float(np.max(np.abs(arm.true_q_rad - _POSE_B))) <= 0.01
        ):
            phase = "moving_c"
            return True
        return False

    def reached_c() -> bool:
        nonlocal phase
        if (
            phase == "moving_c"
            and controller is not None
            and controller.state is SessionState.HOLDING
            and float(np.max(np.abs(arm.true_q_rad - _POSE_C))) <= 0.01
        ):
            arm.set_temperature_c(4, limits.motor_temperature_park_and_cool_c)
            phase = "park_blocked_1"
        return False

    def saw_blocked_park_then_try_move() -> bool:
        nonlocal phase
        reached_c()
        if phase == "park_blocked_1" and any(
            "Acknowledge to try the park again" in a for a in op.alerts
        ):
            phase = "tried_move_while_pending"
            return True
        return False

    def saw_refused_move_then_ack() -> bool:
        nonlocal phase
        if phase == "tried_move_while_pending" and any("Acknowledge first" in a for a in op.alerts):
            phase = "acked"
            return True
        return False

    def saw_second_park_attempt_then_125c() -> bool:
        nonlocal phase
        if phase == "acked":
            if sum(1 for a in op.alerts if "the safe park failed" in a) >= 2:
                arm.set_temperature_c(4, limits.motor_temperature_final_c)
                phase = "latched"
        return False

    op = _ScriptedOperator(
        [
            (lambda: controller is not None and controller.state is SessionState.IDLE, Enable()),
            (
                lambda: (
                    controller is not None
                    and controller.state is SessionState.HOLDING
                    and phase == "init"
                ),
                MoveTo(_POSE_B),
            ),
            (reached_b, MoveTo(_POSE_C)),
            (saw_blocked_park_then_try_move, MoveTo(_POSE_B)),
            (saw_refused_move_then_ack, Acknowledge()),
            (lambda: controller is not None and controller.state is SessionState.LATCHED, End()),
        ]
    )

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal phase
        if phase == "init" and controller is not None and controller.state is SessionState.MOVING:
            phase = "moving_b"
        saw_second_park_attempt_then_125c()

    arm, clock, _, run_log, wait_until = _make_sim_env(tmp_path, limits=limits, on_wait=on_wait)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        final_state = controller.run()
    finally:
        run_log.close("blocked_park_done")

    assert final_state is SessionState.LATCHED
    assert arm.is_enabled is False
    # Only two park attempts (once at first 90 C, once after Acknowledge), never every cycle.
    park_starts = _query_all(
        run_log.path,
        "SELECT message FROM events WHERE kind='move_start' AND message LIKE '%parking True%'",
    )
    assert len(park_starts) == 2
    assert any(
        "HOLDING (alert pending)" in r[0]
        for r in _query_all(run_log.path, "SELECT message FROM events WHERE kind='state'")
    )


def test_session_stop_and_alert_during_safe_park_holds_then_backstops(tmp_path: Path) -> None:
    """R3 Option (b): STOP_AND_ALERT during safe park holds & alerts; 125 C still cuts torque."""
    controller: ArmController | None = None
    heated = False
    paused_in_park = False
    escalated_125 = False

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal heated, paused_in_park, escalated_125
        cmds = sum(1 for e in arm.command_log if e.kind == "command")
        park_started = any("safe park: moving to the park pose" in a for a in op.alerts)
        if not heated and cmds >= 20:
            arm.set_temperature_c(4, limits.motor_temperature_park_and_cool_c)
            heated = True
        elif heated and not paused_in_park and park_started and cmds >= 30:
            arm.set_feedback_paused(2, True)
            paused_in_park = True
        elif (
            paused_in_park
            and not escalated_125
            and any("the safe park failed" in a for a in op.alerts)
        ):
            assert arm.is_enabled is True
            arm.set_temperature_c(4, limits.motor_temperature_final_c)
            escalated_125 = True

    op = _ScriptedOperator(
        [
            (lambda: controller is not None and controller.state is SessionState.IDLE, Enable()),
            (
                lambda: controller is not None and controller.state is SessionState.HOLDING,
                MoveTo(_POSE_A),
            ),
            (lambda: controller is not None and controller.state is SessionState.LATCHED, End()),
        ]
    )

    arm, clock, limits, run_log, wait_until = _make_sim_env(tmp_path, on_wait=on_wait)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        assert controller.run() is SessionState.LATCHED
    finally:
        run_log.close("park_fault_done")

    assert escalated_125 is True
    assert any("the safe park failed" in a for a in op.alerts)
    assert any("backstop" in a for a in op.alerts)
    assert arm.command_log[-1].behaviour is StopBehaviour.TORQUE_OFF


def _run_backstop_scenario(tmp_path: Path, mode: str) -> None:
    """Run one 125 C backstop drill (mid_move or mid_hold)."""
    sub = tmp_path / mode
    sub.mkdir()
    controller: ArmController | None = None
    fired = False

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal fired
        if fired:
            return
        if (
            mode == "mid_move"
            and controller is not None
            and controller.state is SessionState.MOVING
        ):
            if sum(1 for e in arm.command_log if e.kind == "command") >= 10:
                arm.set_temperature_c(4, limits.motor_temperature_final_c)
                fired = True
        elif (
            mode == "mid_hold"
            and controller is not None
            and controller.state is SessionState.HOLDING
        ):
            if sum(1 for e in arm.command_log if e.kind == "command") >= 3:
                arm.set_temperature_c(4, limits.motor_temperature_final_c)
                fired = True

    script = [(lambda: controller is not None and controller.state is SessionState.IDLE, Enable())]
    if mode == "mid_move":
        script.append(
            (
                lambda: controller is not None and controller.state is SessionState.HOLDING,
                MoveTo(_POSE_A),
            )
        )
    script.append(
        (lambda: controller is not None and controller.state is SessionState.LATCHED, End())
    )
    op = _ScriptedOperator(script)
    arm, clock, limits, run_log, wait_until = _make_sim_env(sub, on_wait=on_wait)
    controller = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clock,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        assert controller.run() is SessionState.LATCHED
    finally:
        run_log.close(f"backstop_{mode}")
    assert fired is True
    assert arm.is_enabled is False
    assert arm.command_log[-1].behaviour is StopBehaviour.TORQUE_OFF


def test_session_backstop_125c_mid_move_and_mid_hold_latches(tmp_path: Path) -> None:
    """125 C mid-move and mid-hold both cut torque immediately and go to LATCHED."""
    for scenario in ("mid_move", "mid_hold"):
        _run_backstop_scenario(tmp_path, scenario)


# --- 3. Ctrl-C signals & handler restoration -------------------------------


def test_session_ctrl_c_mid_move_in_alerted_hold_and_in_idle_and_restores_handlers(
    tmp_path: Path,
) -> None:
    """SIGINT holds mid-move, re-alerts in alerted hold, ends IDLE, and restores handlers."""
    # 1. Mid-move SIGINT -> holds, stops & alerts; second SIGINT in alerted hold re-alerts;
    # TorqueOff -> IDLE; third SIGINT in IDLE ends run().
    d1 = tmp_path / "sigint_flow"
    d1.mkdir()
    ctrl1: ArmController | None = None
    sent_move_sig = False
    sent_alert_sig = False
    sent_torque_off = False
    sent_idle_sig = False

    def on_wait1(waits: int, now_s: float) -> None:
        nonlocal sent_move_sig, sent_alert_sig, sent_idle_sig
        if (
            not sent_move_sig
            and ctrl1 is not None
            and ctrl1.state is SessionState.MOVING
            and sum(1 for e in arm1.command_log if e.kind == "command") >= 12
        ):
            sent_move_sig = True
            signal.raise_signal(signal.SIGINT)
        elif (
            sent_move_sig and not sent_alert_sig and any("stop requested" in a for a in op1.alerts)
        ):
            sent_alert_sig = True
            signal.raise_signal(signal.SIGINT)
        elif (
            sent_torque_off
            and not sent_idle_sig
            and ctrl1 is not None
            and ctrl1.state is SessionState.IDLE
        ):
            sent_idle_sig = True
            signal.raise_signal(signal.SIGINT)

    def should_torque_off() -> bool:
        nonlocal sent_torque_off
        if sent_alert_sig and any("TorqueOff, or Acknowledge" in a for a in op1.alerts):
            sent_torque_off = True
            return True
        return False

    op1 = _ScriptedOperator(
        [
            (
                lambda: (
                    ctrl1 is not None and ctrl1.state is SessionState.IDLE and not sent_move_sig
                ),
                Enable(),
            ),
            (
                lambda: (
                    ctrl1 is not None and ctrl1.state is SessionState.HOLDING and not sent_move_sig
                ),
                MoveTo(_POSE_A),
            ),
            (should_torque_off, TorqueOff()),
        ]
    )
    arm1, clk1, lim1, log1, wait1 = _make_sim_env(d1, on_wait=on_wait1)
    ctrl1 = ArmController(
        arm1,
        limits=lim1,
        run_log=log1,
        clock=clk1,
        wait_until=wait1,
        operator=op1,
        planned_duration_s=60.0,
    )
    orig_int = signal.getsignal(signal.SIGINT)
    orig_term = signal.getsignal(signal.SIGTERM)
    try:
        assert ctrl1.run() is SessionState.IDLE
    finally:
        log1.close("sigint_flow")
    assert signal.getsignal(signal.SIGINT) is orig_int
    assert signal.getsignal(signal.SIGTERM) is orig_term
    assert sent_idle_sig is True
    assert any("TorqueOff, or Acknowledge" in a for a in op1.alerts)

    # 2. Signal handlers are also restored when run() raises (e.g. lost bus mid-hold).
    d2 = tmp_path / "sigint_raise"
    d2.mkdir()
    ctrl2: ArmController | None = None
    op2 = _ScriptedOperator(
        [
            (lambda: ctrl2 is not None and ctrl2.state is SessionState.IDLE, Enable()),
        ]
    )

    def on_wait2(waits: int, now_s: float) -> None:
        if (
            ctrl2 is not None
            and ctrl2.state is SessionState.HOLDING
            and sum(1 for e in arm2.command_log if e.kind == "command") >= 1
        ):
            arm2.lose_bus()

    arm2, clk2, lim2, log2, wait2 = _make_sim_env(d2, on_wait=on_wait2)
    ctrl2 = ArmController(
        arm2,
        limits=lim2,
        run_log=log2,
        clock=clk2,
        wait_until=wait2,
        operator=op2,
        planned_duration_s=60.0,
    )
    try:
        with pytest.raises(ArmBackendError):
            ctrl2.run()
    finally:
        log2.close("sigint_raise")
    assert signal.getsignal(signal.SIGINT) is orig_int
    assert signal.getsignal(signal.SIGTERM) is orig_term


# --- 4. Latch, restart cooling (D7 a), watchdog (D8), enable refusals -------


def test_session_latch_clear_temperature_thresholds_and_restart_cooling(tmp_path: Path) -> None:
    """ClearLatch refuses 60.1 C, accepts 60.0 C; new ArmController at 61 C refuses Enable."""
    d1 = tmp_path / "latch_session"
    d1.mkdir()
    ctrl1: ArmController | None = None
    latched_once = False
    set_60_1_at_s: float | None = None
    tried_hot_clear = False
    set_60_0_at_s: float | None = None
    cooled_for_clear = False

    def on_wait1(waits: int, now_s: float) -> None:
        nonlocal latched_once
        if (
            not latched_once
            and ctrl1 is not None
            and ctrl1.state is SessionState.HOLDING
            and sum(1 for e in arm.command_log if e.kind == "command") >= 2
        ):
            arm.set_temperature_c(4, limits.motor_temperature_final_c)
            latched_once = True

    def try_enable_while_latched() -> bool:
        return ctrl1 is not None and ctrl1.state is SessionState.LATCHED

    def try_clear_at_60_1() -> bool:
        nonlocal set_60_1_at_s, tried_hot_clear
        if any("ClearLatch first" in a for a in op1.alerts) and not tried_hot_clear:
            if set_60_1_at_s is None:
                # Let two cycles pass after cooling so startup reading 0 is not stale 125 C.
                arm.set_temperature_c(4, limits.motor_temperature_resume_c + 0.1)
                set_60_1_at_s = clk()
                return False
            if clk() >= set_60_1_at_s + 2.0 * CONTROL_PERIOD_S:
                tried_hot_clear = True
                return True
        return False

    def try_clear_at_60_0() -> bool:
        nonlocal set_60_0_at_s, cooled_for_clear
        if (
            tried_hot_clear
            and any(
                "motor_temperature_resume_c" in a and "ClearLatch refused" in a for a in op1.alerts
            )
            and not cooled_for_clear
        ):
            if set_60_0_at_s is None:
                arm.set_temperature_c(4, limits.motor_temperature_resume_c)
                set_60_0_at_s = clk()
                return False
            if clk() >= set_60_0_at_s + 2.0 * CONTROL_PERIOD_S:
                cooled_for_clear = True
                return True
        return False

    op1 = _ScriptedOperator(
        [
            (
                lambda: (
                    ctrl1 is not None and ctrl1.state is SessionState.IDLE and not cooled_for_clear
                ),
                Enable(),
            ),
            (try_enable_while_latched, Enable()),
            (try_clear_at_60_1, ClearLatch()),
            (try_clear_at_60_0, ClearLatch()),
            (
                lambda: cooled_for_clear and ctrl1 is not None and ctrl1.state is SessionState.IDLE,
                End(),
            ),
        ]
    )
    arm, clk, limits, log1, wait1 = _make_sim_env(d1, on_wait=on_wait1)
    ctrl1 = ArmController(
        arm,
        limits=limits,
        run_log=log1,
        clock=clk,
        wait_until=wait1,
        operator=op1,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl1.run() is SessionState.IDLE
    finally:
        log1.close("latch_cleared")

    assert cooled_for_clear is True
    assert any("60.1 degC is above motor_temperature_resume_c" in a for a in op1.alerts)

    # D7 Option (a): restart in a new ArmController on the same hot arm (61 C) refuses Enable.
    d2 = tmp_path / "restart_hot"
    d2.mkdir()
    arm.set_temperature_c(4, 61.0)
    clk.advance(2.0 * CONTROL_PERIOD_S)
    log2 = RunLog(d2, backend="sim", limits=limits, clock=lambda: 0.0)
    ctrl2: ArmController | None = None
    op2 = _ScriptedOperator(
        [
            (lambda: True, Enable()),
            (lambda: any("Enable refused" in a for a in op2.alerts), End()),
        ]
    )
    waits2 = 0

    def wait2(target_s: float) -> None:
        nonlocal waits2
        waits2 += 1
        if waits2 > 1_000:
            raise AssertionError("restart_hot drill stalled")
        if target_s > clk():
            clk.advance(target_s - clk())

    ctrl2 = ArmController(
        arm,
        limits=limits,
        run_log=log2,
        clock=clk,
        wait_until=wait2,
        operator=op2,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl2.run() is SessionState.IDLE
    finally:
        log2.close("restart_refused")
    assert arm.is_enabled is False
    assert any("Enable refused" in a and "motor_temperature_resume_c" in a for a in op2.alerts)


def test_session_hold_watchdog_alerts_at_60s_and_120s_without_moving(tmp_path: Path) -> None:
    """Hold watchdog alerts at 60 s and 120 s (including alerted holds) while holding steady."""
    ctrl: ArmController | None = None
    t_enabled_s: float | None = None

    def ready_to_end() -> bool:
        return len([a for a in op.alerts if "holding for " in a]) >= 2

    op = _ScriptedOperator(
        [
            (lambda: ctrl is not None and ctrl.state is SessionState.IDLE, Enable()),
            (ready_to_end, End()),
        ]
    )
    arm, clk, limits, run_log, wait_until = _make_sim_env(tmp_path)

    def track_enable_time(target_s: float) -> None:
        nonlocal t_enabled_s
        wait_until(target_s)
        if t_enabled_s is None and ctrl is not None and ctrl.state is SessionState.HOLDING:
            t_enabled_s = clk()

    ctrl = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clk,
        wait_until=track_enable_time,
        operator=op,
        planned_duration_s=300.0,
    )
    try:
        assert ctrl.run() is SessionState.IDLE
    finally:
        run_log.close("watchdog_done")

    watchdog_alerts = [a for a in op.alerts if "holding for " in a]
    assert len(watchdog_alerts) == 2
    assert "60.0 s" in watchdog_alerts[0]
    assert "120.0 s" in watchdog_alerts[1]
    for entry in arm.command_log:
        if entry.kind == "command":
            np.testing.assert_allclose(entry.q_rad, limits.park_pose_rad)


@pytest.mark.parametrize(
    "case",
    ["implausible", "hot_61c", "out_of_range_pose", "unhealthy_log", "refuse_next_enable"],
)
def test_session_enable_refusals_keep_idle_and_skip_backend_except_refuse(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, case: str
) -> None:
    """Implausible frame, 61 C, bad pose, unhealthy RunLog, and refuse_next_enable stay IDLE."""
    sub = tmp_path / case
    sub.mkdir()
    q_init = np.array([0.0, 2.98, 0.0, 0.0, 0.0, 0.0]) if case == "out_of_range_pose" else None
    arm, clk, limits, run_log, wait_until = _make_sim_env(sub, q_init=q_init)
    if case == "implausible":
        arm.inject_implausible(2, 0.5, count=1)
    elif case == "hot_61c":
        arm.set_temperature_c(3, 61.0)
    elif case == "unhealthy_log":
        monkeypatch.setattr(
            run_log, "check_healthy", lambda: (_ for _ in ()).throw(RunLogError("lagged"))
        )
    elif case == "refuse_next_enable":
        arm.refuse_next_enable()

    op = _ScriptedOperator(
        [
            (lambda: True, Enable()),
            (lambda: len(op.alerts) >= 1, End()),
        ]
    )
    ctrl = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clk,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl.run() is SessionState.IDLE
    finally:
        run_log.close(f"enable_refused_{case}")

    assert arm.is_enabled is False
    assert any("Enable refused" in a for a in op.alerts)
    if case == "refuse_next_enable":
        # Only refuse_next_enable reached arm.enable (SimArm omits failed enable from log).
        assert any("enable failed" in a for a in op.alerts)
    else:
        # Verify enable was never even attempted on the backend.
        assert arm.command_log == ()


# --- 5. Disk check, End/TorqueOff, D2 table, lost bus, wrong thread ---------


def test_session_disk_check_exact_ceil_and_one_byte_less_fails_before_read(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Free disk >= ceil(floor + rate * duration) passes; one byte less raises before read_state."""
    limits = load_limits()
    duration_s = 100.0
    needed = math.ceil(limits.runlog_disk_free_min_gb * 1e9 + RUNLOG_BYTES_PER_S * duration_s)

    # 1. Exactly needed bytes succeeds.
    d_ok = tmp_path / "disk_ok"
    d_ok.mkdir()
    arm1, clk1, _, log1, wait1 = _make_sim_env(d_ok, limits=limits)
    monkeypatch.setattr(
        supervisor_module.shutil, "disk_usage", lambda p: SimpleNamespace(free=needed)
    )
    ctrl1 = ArmController(
        arm1,
        limits=limits,
        run_log=log1,
        clock=clk1,
        wait_until=wait1,
        operator=_ScriptedOperator([(lambda: True, End())]),
        planned_duration_s=duration_s,
    )
    try:
        assert ctrl1.run() is SessionState.IDLE
    finally:
        log1.close("disk_ok")

    # 2. One byte less raises SessionError before read_state is ever called.
    d_low = tmp_path / "disk_low"
    d_low.mkdir()
    arm2, clk2, _, log2, wait2 = _make_sim_env(d_low, limits=limits)
    reads = 0
    real_read = arm2.read_state

    def counting_read() -> JointState:
        nonlocal reads
        reads += 1
        return real_read()

    arm2.read_state = counting_read  # type: ignore[method-assign]
    monkeypatch.setattr(
        supervisor_module.shutil, "disk_usage", lambda p: SimpleNamespace(free=needed - 1)
    )
    ctrl2 = ArmController(
        arm2,
        limits=limits,
        run_log=log2,
        clock=clk2,
        wait_until=wait2,
        operator=_ScriptedOperator(),
        planned_duration_s=duration_s,
    )
    try:
        with pytest.raises(SessionError, match="free disk"):
            ctrl2.run()
    finally:
        log2.close("disk_low")
    assert reads == 0


def test_session_end_vs_unsettled_park_and_torque_off_from_holds(tmp_path: Path) -> None:
    """End away from park or unsettled at park refuses; TorqueOff works in plain & alerted hold."""
    ctrl: ArmController | None = None
    step = 0
    jammed_park = False

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal jammed_park
        if step == 4 and ctrl is not None and ctrl.state is SessionState.MOVING and not jammed_park:
            if 0.02 < abs(float(arm.true_q_rad[0])) < 0.05:
                arm.set_jammed(1, True)
                jammed_park = True

    arm, clk, limits, run_log, wait_until = _make_sim_env(tmp_path, on_wait=on_wait)

    # Drive step transitions cleanly with a small wrapper operator for the multi-stage drill.
    class _StageOp(_ScriptedOperator):
        def poll(self) -> object | None:
            nonlocal step
            assert ctrl is not None
            if step == 0 and ctrl.state is SessionState.IDLE:
                step = 1
                return Enable()
            if step == 1 and ctrl.state is SessionState.HOLDING:
                step = 2
                return MoveTo(_POSE_A)
            if (
                step == 2
                and ctrl.state is SessionState.HOLDING
                and float(np.max(np.abs(arm.true_q_rad - _POSE_A))) <= 0.01
            ):
                step = 3
                return End()  # refused (not at park)
            if step == 3 and any("not at the park pose" in a for a in self.alerts):
                step = 4
                # Drive toward park, jam J1 before settle -> settle_timeout_s alerted hold!
                return MoveTo(np.zeros(N_JOINTS))
            if step == 4 and any("settle_timeout_s" in a for a in self.alerts):
                step = 5
                return End()  # refused (q_held == 0, but measured q_rad != 0: pre-check note 3!)
            if step == 5 and sum(1 for a in self.alerts if "not at the park pose" in a) >= 2:
                step = 6
                return TorqueOff()  # TorqueOff works from alerted hold too!
            if step == 6 and ctrl.state is SessionState.IDLE:
                step = 7
                return End()
            return None

    stage_op = _StageOp()
    ctrl = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clk,
        wait_until=wait_until,
        operator=stage_op,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl.run() is SessionState.IDLE
    finally:
        run_log.close("end_torqueoff_done")

    assert step == 7
    assert jammed_park is True
    assert sum(1 for a in stage_op.alerts if "not at the park pose" in a) == 2


def test_session_d2_refused_table_cells_and_non_request(tmp_path: Path) -> None:
    """Every refused cell in the D2 matrix (and non-Request poll) logs refusal & changes nothing."""
    # Test all refused requests across IDLE, HOLDING, HOLDING(alert pending), LATCHED.
    ctrl: ArmController | None = None

    class _MatrixOp(_ScriptedOperator):
        def __init__(self) -> None:
            super().__init__()
            self.stage = "idle"
            self.idx = 0
            self.idle_refused: list[object] = [
                MoveTo(np.zeros(N_JOINTS)),
                TorqueOff(),
                Acknowledge(),
                ClearLatch(),
                "not_a_request",
            ]
            self.holding_refused: list[object] = [Enable(), Acknowledge(), ClearLatch()]
            self.alerted_refused: list[object] = [
                Enable(),
                MoveTo(np.zeros(N_JOINTS)),
                ClearLatch(),
            ]
            self.latched_refused: list[object] = [
                Enable(),
                MoveTo(np.zeros(N_JOINTS)),
                TorqueOff(),
                Acknowledge(),
            ]

        def poll(self) -> object | None:
            assert ctrl is not None
            if self.stage == "idle":
                if self.idx < len(self.idle_refused):
                    req = self.idle_refused[self.idx]
                    self.idx += 1
                    return req
                self.stage = "holding"
                self.idx = 0
                return Enable()
            if self.stage == "holding" and ctrl.state is SessionState.HOLDING:
                if self.idx < len(self.holding_refused):
                    req = self.holding_refused[self.idx]
                    self.idx += 1
                    return req
                self.stage = "trigger_alert"
                self.idx = 0
                signal.raise_signal(signal.SIGINT)
                return None
            if self.stage == "trigger_alert" and any("stop requested" in a for a in self.alerts):
                self.stage = "alerted"
                self.idx = 0
            if self.stage == "alerted" and ctrl.state is SessionState.HOLDING:
                if self.idx < len(self.alerted_refused):
                    req = self.alerted_refused[self.idx]
                    self.idx += 1
                    return req
                self.stage = "trigger_latch"
                self.idx = 0
                arm.set_temperature_c(4, limits.motor_temperature_final_c)
                return None
            if self.stage == "trigger_latch" and ctrl.state is SessionState.LATCHED:
                self.stage = "latched"
                self.idx = 0
            if self.stage == "latched" and ctrl.state is SessionState.LATCHED:
                if self.idx < len(self.latched_refused):
                    req = self.latched_refused[self.idx]
                    self.idx += 1
                    return req
                self.stage = "done"
                return End()
            return None

    op = _MatrixOp()
    arm, clk, limits, run_log, wait_until = _make_sim_env(tmp_path)
    ctrl = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clk,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl.run() is SessionState.LATCHED
    finally:
        run_log.close("d2_matrix_done")

    reqs = _query_all(run_log.path, "SELECT message FROM events WHERE kind='request'")
    refused_reqs = [r[0] for r in reqs if ": refused in " in r[0]]
    assert len(refused_reqs) == 5 + 3 + 3 + 4  # 15 cells covered across the 4 contexts


def test_session_lost_bus_in_alerted_hold_raises_once_with_estop_alert(tmp_path: Path) -> None:
    """Lost bus in alerted hold raises once with E-stop alert instead of looping (choice 3)."""
    ctrl: ArmController | None = None
    signaled = False
    dropped = False

    def on_wait(waits: int, now_s: float) -> None:
        nonlocal signaled, dropped
        if ctrl is not None and ctrl.state is SessionState.HOLDING:
            if not signaled:
                signaled = True
                signal.raise_signal(signal.SIGINT)
            elif not dropped and any("stop requested" in a for a in op.alerts):
                dropped = True
                arm.lose_bus()

    op = _ScriptedOperator(
        [(lambda: ctrl is not None and ctrl.state is SessionState.IDLE, Enable())]
    )
    arm, clk, limits, run_log, wait_until = _make_sim_env(tmp_path, on_wait=on_wait)
    ctrl = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clk,
        wait_until=wait_until,
        operator=op,
        planned_duration_s=60.0,
    )
    try:
        with pytest.raises((MoveFault, ArmBackendError)):
            ctrl.run()
    finally:
        run_log.close("lost_in_alerted")

    assert sum(1 for a in op.alerts if "use the E-stop" in a) == 1


def test_session_rejects_wrong_thread_double_run_and_malformed_inputs(tmp_path: Path) -> None:
    """run() refuses non-main thread and second call; init & MoveTo reject malformed args."""
    arm, clk, limits, run_log, wait_until = _make_sim_env(tmp_path)
    op = _ScriptedOperator([(lambda: True, End())])

    # 1. Malformed MoveTo goals.
    for bad_goal in (np.zeros(5), [True] * N_JOINTS, ["0"] * N_JOINTS):
        with pytest.raises((TypeError, ValueError)):
            MoveTo(bad_goal)  # type: ignore[arg-type]
    for non_finite in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            MoveTo([non_finite, 0.0, 0.0, 0.0, 0.0, 0.0])

    # MoveTo keeps a read-only copy.
    src = np.zeros(N_JOINTS, dtype=float)
    req = MoveTo(src)
    src[0] = 99.0
    assert req.q_goal_rad[0] == 0.0
    assert req.q_goal_rad.flags.writeable is False

    # 2. Malformed ArmController arguments.
    try:
        for bad_kwargs in (
            {"arm": "not an arm"},
            {"limits": "not limits"},
            {"run_log": "not run_log"},
            {"clock": "not callable"},
            {"wait_until": "not callable"},
            {"operator": object()},
            {"planned_duration_s": True},
            {"planned_duration_s": "60"},
        ):
            kw = {
                "arm": arm,
                "limits": limits,
                "run_log": run_log,
                "clock": clk,
                "wait_until": wait_until,
                "operator": op,
                "planned_duration_s": 60.0,
                **bad_kwargs,
            }
            with pytest.raises(TypeError):
                ArmController(kw.pop("arm"), **kw)  # type: ignore[arg-type]

        for bad_dur in (0.0, -5.0, math.nan, math.inf):
            with pytest.raises(ValueError):
                ArmController(
                    arm,
                    limits=limits,
                    run_log=run_log,
                    clock=clk,
                    wait_until=wait_until,
                    operator=op,
                    planned_duration_s=bad_dur,
                )

        # 3. Non-main thread raises SessionError without starting.
        ctrl = ArmController(
            arm,
            limits=limits,
            run_log=run_log,
            clock=clk,
            wait_until=wait_until,
            operator=op,
            planned_duration_s=60.0,
        )
        caught: list[Exception] = []

        def worker() -> None:
            try:
                ctrl.run()
            except Exception as exc:
                caught.append(exc)

        t = threading.Thread(target=worker)
        t.start()
        t.join(timeout=2.0)
        assert len(caught) == 1 and isinstance(caught[0], SessionError)

        # 4. Run once on main thread, then second call raises SessionError.
        assert ctrl.run() is SessionState.IDLE
        with pytest.raises(SessionError, match="already run"):
            ctrl.run()
    finally:
        run_log.close("bad_inputs_done")


# --- 6. Step 8b sci-review follow-up regressions (MAJOR, MINOR 1-2, D3 a) ---


class _SessionDriftArm:
    """Wrap SimArm to add a controlled measured-angle offset on one joint."""

    def __init__(self, inner: SimArm, *, joint_idx: int) -> None:
        self._inner = inner
        self._joint_idx = joint_idx
        self.offset_rad = 0.0
        self.step_rad = 0.0

    def enable(self, tau_ff_nm: np.ndarray) -> None:
        self._inner.enable(tau_ff_nm)

    def command_position(
        self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
    ) -> None:
        self._inner.command_position(q_rad, dq_rad_s, tau_ff_nm)

    def stop(self, behaviour: StopBehaviour) -> None:
        self._inner.stop(behaviour)

    def read_state(self) -> JointState:
        raw = self._inner.read_state()
        self.offset_rad += self.step_rad
        q = raw.q_rad.copy()
        q[self._joint_idx] += self.offset_rad
        return JointState(
            q_rad=q,
            torque_nm=raw.torque_nm,
            temp_c=raw.temp_c,
            age_s=raw.age_s,
            seq=raw.seq,
            fault_flags=raw.fault_flags,
            read_time_s=raw.read_time_s,
        )


def test_session_alerted_hold_hot_alert_once_drift_backstop_and_runlog_alert(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Alerted hold alerts once for 90 C and RunLogError, tracks drift, and latches at 125 C."""
    # Case 1: Non-thermal alerted hold (stale J2) -> J4 hits 95 C & drifts 0.005 rad/cycle
    # past jump_max -> "a motor is hot" alerts ONCE -> 125 C cuts torque and latches.
    d1 = tmp_path / "non_thermal_hot_drift"
    d1.mkdir()
    ctrl1: ArmController | None = None
    phase1 = "init"
    heated_at_s = 0.0

    def on_wait1(waits: int, now_s: float) -> None:
        nonlocal phase1, heated_at_s
        if (
            phase1 == "init"
            and ctrl1 is not None
            and ctrl1.state is SessionState.HOLDING
            and sum(1 for e in sim1.command_log if e.kind == "command") >= 2
        ):
            sim1.set_feedback_paused(2, True)
            phase1 = "stale"
        elif phase1 == "stale" and any("Acknowledge, then MoveTo" in a for a in op1.alerts):
            sim1.set_temperature_c(4, 95.0)
            drift1.step_rad = 0.005
            heated_at_s = now_s
            phase1 = "drifting_hot"
        elif phase1 == "drifting_hot" and now_s >= heated_at_s + 0.6:
            sim1.set_temperature_c(4, lim1.motor_temperature_final_c)
            phase1 = "backstop"

    op1 = _ScriptedOperator(
        [
            (lambda: ctrl1 is not None and ctrl1.state is SessionState.IDLE, Enable()),
            (lambda: ctrl1 is not None and ctrl1.state is SessionState.LATCHED, End()),
        ]
    )
    sim1, clk1, lim1, log1, wait1 = _make_sim_env(d1, on_wait=on_wait1)
    drift1 = _SessionDriftArm(sim1, joint_idx=3)
    ctrl1 = ArmController(
        drift1,
        limits=lim1,
        run_log=log1,
        clock=clk1,
        wait_until=wait1,
        operator=op1,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl1.run() is SessionState.LATCHED
    finally:
        log1.close("non_thermal_hot_drift")

    assert drift1.offset_rad > lim1.feedback_jump_max_rad
    assert sum(1 for a in op1.alerts if "a motor is hot" in a) == 1
    assert sim1.is_enabled is False
    assert sim1.command_log[-1].behaviour is StopBehaviour.TORQUE_OFF

    # Case 2 (MINOR 1): RunLogError during an alerted hold alerts ONCE while 125 C still latches.
    d2 = tmp_path / "alerted_runlog_fail"
    d2.mkdir()
    ctrl2: ArmController | None = None
    phase2 = "init"
    log_failed_at_s = 0.0

    def on_wait2(waits: int, now_s: float) -> None:
        nonlocal phase2, log_failed_at_s
        if (
            phase2 == "init"
            and ctrl2 is not None
            and ctrl2.state is SessionState.HOLDING
            and sum(1 for e in sim2.command_log if e.kind == "command") >= 2
        ):
            signal.raise_signal(signal.SIGINT)
            phase2 = "signaled"
        elif phase2 == "signaled" and any("stop requested" in a for a in op2.alerts):
            monkeypatch.setattr(
                log2, "check_healthy", lambda: (_ for _ in ()).throw(RunLogError("disk full"))
            )
            log_failed_at_s = now_s
            phase2 = "log_broken"
        elif phase2 == "log_broken" and now_s >= log_failed_at_s + 0.5:
            sim2.set_temperature_c(4, lim2.motor_temperature_final_c)
            phase2 = "backstop"

    op2 = _ScriptedOperator(
        [
            (lambda: ctrl2 is not None and ctrl2.state is SessionState.IDLE, Enable()),
            (lambda: ctrl2 is not None and ctrl2.state is SessionState.LATCHED, End()),
        ]
    )
    sim2, clk2, lim2, log2, wait2 = _make_sim_env(d2, on_wait=on_wait2)
    ctrl2 = ArmController(
        sim2,
        limits=lim2,
        run_log=log2,
        clock=clk2,
        wait_until=wait2,
        operator=op2,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl2.run() is SessionState.LATCHED
    finally:
        log2.close("alerted_runlog_fail")

    assert sum(1 for a in op2.alerts if "the run log failed" in a) == 1
    assert any("backstop" in a for a in op2.alerts)
    assert sim2.is_enabled is False

    # Case 3: Thermal alerted hold (blocked safe park) does NOT re-alert "a motor is hot".
    d3 = tmp_path / "thermal_no_dup_hot"
    d3.mkdir()
    ctrl3: ArmController | None = None
    phase3 = "init"
    failed_park_at_s = 0.0

    def on_wait3(waits: int, now_s: float) -> None:
        nonlocal phase3, failed_park_at_s
        if phase3 == "init" and ctrl3 is not None and ctrl3.state is SessionState.MOVING:
            phase3 = "to_b"
        elif (
            phase3 == "wait_park_fail"
            and any("the safe park failed" in a for a in op3.alerts)
            and failed_park_at_s == 0.0
        ):
            failed_park_at_s = now_s
        elif (
            phase3 == "wait_park_fail"
            and failed_park_at_s > 0.0
            and now_s >= failed_park_at_s + 0.4
        ):
            sim3.set_temperature_c(4, lim3.motor_temperature_final_c)
            phase3 = "backstop"

    def at_b() -> bool:
        nonlocal phase3
        if (
            phase3 == "to_b"
            and ctrl3 is not None
            and ctrl3.state is SessionState.HOLDING
            and float(np.max(np.abs(sim3.true_q_rad - _POSE_B))) <= 0.01
        ):
            phase3 = "to_c"
            return True
        return False

    def trigger_90c_at_c() -> bool:
        nonlocal phase3
        if (
            phase3 == "to_c"
            and ctrl3 is not None
            and ctrl3.state is SessionState.HOLDING
            and float(np.max(np.abs(sim3.true_q_rad - _POSE_C))) <= 0.01
        ):
            sim3.set_temperature_c(4, lim3.motor_temperature_park_and_cool_c)
            phase3 = "wait_park_fail"
        return ctrl3 is not None and ctrl3.state is SessionState.LATCHED

    op3 = _ScriptedOperator(
        [
            (lambda: ctrl3 is not None and ctrl3.state is SessionState.IDLE, Enable()),
            (
                lambda: (
                    phase3 == "init" and ctrl3 is not None and ctrl3.state is SessionState.HOLDING
                ),
                MoveTo(_POSE_B),
            ),
            (at_b, MoveTo(_POSE_C)),
            (trigger_90c_at_c, End()),
        ]
    )
    sim3, clk3, lim3, log3, wait3 = _make_sim_env(d3, on_wait=on_wait3)
    ctrl3 = ArmController(
        sim3,
        limits=lim3,
        run_log=log3,
        clock=clk3,
        wait_until=wait3,
        operator=op3,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl3.run() is SessionState.LATCHED
    finally:
        log3.close("thermal_no_dup_hot")

    assert sum(1 for a in op3.alerts if "a motor is hot" in a) == 0


def test_session_disk_check_overflow_raises_session_error_before_read(tmp_path: Path) -> None:
    """Huge planned_duration_s (1e308) raises SessionError before read_state (MINOR 2)."""
    arm, clk, limits, run_log, wait_until = _make_sim_env(tmp_path)
    reads = 0
    real_read = arm.read_state

    def counting_read() -> JointState:
        nonlocal reads
        reads += 1
        return real_read()

    arm.read_state = counting_read  # type: ignore[method-assign]
    ctrl = ArmController(
        arm,
        limits=limits,
        run_log=run_log,
        clock=clk,
        wait_until=wait_until,
        operator=_ScriptedOperator(),
        planned_duration_s=1e308,
    )
    try:
        with pytest.raises(SessionError, match="not finite"):
            ctrl.run()
    finally:
        run_log.close("disk_overflow")
    assert reads == 0


def test_session_refused_goal_stays_inside_hold_preserving_tracking_and_watchdog(
    tmp_path: Path,
) -> None:
    """Repeated out-of-range MoveTo stays in hold: tracking & watchdog keep ticking (D3 a)."""
    q_bad = np.array([0.0, 3.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

    # Part 1: Spam q_bad every 2nd cycle while joint 2 drifts steadily past tracking limit.
    # Tracking fault MUST still fire and zero move_start / MOVING events are logged.
    d1 = tmp_path / "refused_goal_tracking"
    d1.mkdir()
    ctrl1: ArmController | None = None
    sim1, clk1, lim1, log1, wait1 = _make_sim_env(d1)
    drift1 = _SessionDriftArm(sim1, joint_idx=1)

    class _SpamTrackingOp(_ScriptedOperator):
        def __init__(self) -> None:
            super().__init__()
            self.polls = 0
            self.enabled = False
            self.torqued_off = False

        def poll(self) -> object | None:
            assert ctrl1 is not None
            if not self.enabled and ctrl1.state is SessionState.IDLE:
                self.enabled = True
                return Enable()
            if self.torqued_off and ctrl1.state is SessionState.IDLE:
                return End()
            if any("tracking_joint_error_max_rad" in a for a in self.alerts):
                self.torqued_off = True
                return TorqueOff()
            if ctrl1.state is SessionState.HOLDING:
                # Slow physical drift (< speed_max & jump_max) past tracking_joint_error_max_rad.
                if drift1.offset_rad < float(lim1.tracking_joint_error_max_rad) + 0.05:
                    drift1.step_rad = 0.004
                else:
                    drift1.step_rad = 0.0
                self.polls += 1
                if self.polls % 2 == 0:
                    return MoveTo(q_bad)
            return None

    op1 = _SpamTrackingOp()
    ctrl1 = ArmController(
        drift1,
        limits=lim1,
        run_log=log1,
        clock=clk1,
        wait_until=wait1,
        operator=op1,
        planned_duration_s=60.0,
    )
    try:
        assert ctrl1.run() is SessionState.IDLE
    finally:
        log1.close("refused_goal_tracking")

    assert any("tracking_joint_error_max_rad" in a for a in op1.alerts)
    assert sum(1 for a in op1.alerts if "MoveTo refused" in a) >= 3
    assert _query_all(log1.path, "SELECT message FROM events WHERE kind='move_start'") == []
    states1 = [r[0] for r in _query_all(log1.path, "SELECT message FROM events WHERE kind='state'")]
    assert not any("MOVING" in s for s in states1)
    refused_faults = _query_all(
        log1.path, "SELECT message FROM events WHERE kind='fault' AND fault_class='refused'"
    )
    assert len(refused_faults) >= 3

    # Part 2: Spam q_bad every 5 s for 65 s -> 60.0 s watchdog still fires on time.
    d2 = tmp_path / "refused_goal_watchdog"
    d2.mkdir()
    ctrl2: ArmController | None = None
    sim2, clk2, lim2, log2, wait2 = _make_sim_env(d2)

    class _SpamWatchdogOp(_ScriptedOperator):
        def __init__(self) -> None:
            super().__init__()
            self.enabled = False
            self.next_spam_s = 5.0

        def poll(self) -> object | None:
            assert ctrl2 is not None
            if not self.enabled and ctrl2.state is SessionState.IDLE:
                self.enabled = True
                return Enable()
            if any("holding for " in a for a in self.alerts):
                return End()
            if ctrl2.state is SessionState.HOLDING and clk2() >= self.next_spam_s:
                self.next_spam_s += 5.0
                return MoveTo(q_bad)
            return None

    op2 = _SpamWatchdogOp()
    ctrl2 = ArmController(
        sim2,
        limits=lim2,
        run_log=log2,
        clock=clk2,
        wait_until=wait2,
        operator=op2,
        planned_duration_s=120.0,
    )
    try:
        assert ctrl2.run() is SessionState.IDLE
    finally:
        log2.close("refused_goal_watchdog")

    watchdog_alerts = [a for a in op2.alerts if "holding for " in a]
    assert len(watchdog_alerts) == 1
    assert "60.0 s" in watchdog_alerts[0]
    assert sum(1 for a in op2.alerts if "MoveTo refused" in a) >= 10
    assert _query_all(log2.path, "SELECT message FROM events WHERE kind='move_start'") == []
