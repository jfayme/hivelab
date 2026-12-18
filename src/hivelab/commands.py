"""Commands that move the arm. ``move_joints`` is the first code that sends motion.

Sub-plan 08a, Part B (D4-D6). A move goes from the target the motors hold to a goal:

1. Judge a fresh reading, as every cycle below does (without a waypoint).
2. Refuse a goal that breaks a limit (``check_target``).
3. Plan from the held target (``min_jerk_trajectory``), never from the measured pose:
   the first command would otherwise jump the motors' target by the gap between the two.
4. Refuse the move if any waypoint breaks a limit (``check_path``: ``check_waypoint``'s
   checks on every waypoint).
5. Stream one waypoint per 50 Hz cycle.
6. Keep sending the goal until every joint reads within ``settle_joint_error_max_rad``,
   or raise at ``settle_timeout_s``.

Nothing is sent before steps 1-4 pass. Each cycle judges, in this order: a fresh reading
(``check_state``), the tracking error (D5), the run log (``check_healthy``), the stop
flag, and the waypoint again (``check_waypoint``). It sends only if all pass. A failing
cycle raises one ``MoveFault`` listing every reason, with the most severe class (D6):
``REFUSED`` before anything is sent; otherwise ``BACKSTOP``, then ``STOP_AND_ALERT``, then
``SAFE_PARK``, the order of ``check_state``. Once a send has been tried, even one that
raised, the motors are first stopped with ``limits.fault_stop_behaviour`` (hold: the last
commanded target and feed-forward).
What happens next, torque off after ``BACKSTOP`` included, is the session's (Inc 8b).

``hold_joints`` (sub-plan 08b, D3) is the session's hold: the same checks each cycle, and
the held target sent each cycle, until the session has a request to act on.

Every reading, command and decision goes into the run log. Units are SI: rad, rad/s,
N·m, s.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import NoReturn

import numpy as np

from hivelab.arm.backend import ArmBackend, ArmBackendError, FaultClass, checked_joint_array
from hivelab.constants import CONTROL_PERIOD_S, JOINT_NAMES, N_JOINTS
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import gravity_torque_nm
from hivelab.runlog import RunLog, RunLogError
from hivelab.safety.feedback import SEVERITY_ORDER, FeedbackFault, FeedbackHistory, check_state
from hivelab.safety.gate import (
    SafetyViolation,
    check_path,
    check_target,
    check_waypoint,
    float_text,
)
from hivelab.safety.limits import RobotLimits

_Fault = tuple[FaultClass, str]
_Waypoint = tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]  # q_prev, dq_prev, q, dq

# Before anything is sent only REFUSED is raised, and never together with another class,
# so its place in this order does not matter; the rest is check_state's order (05b D7).
_CLASS_ORDER = (*SEVERITY_ORDER, FaultClass.REFUSED)


@dataclass(frozen=True, eq=False)
class MoveResult:
    """A move that finished: the motors hold the goal, and every joint read within tolerance.

    Attributes
    ----------
    history : FeedbackHistory
        The latest history: pass it to the next ``check_state``.
    q_held_rad : np.ndarray
        The target the motors now hold, q_goal, shape (6,), in rad, read-only.
    residual_rad : np.ndarray
        Last good angle minus q_goal at the end, shape (6,), in rad, read-only.
    settle_time_s : float
        From the send of the last waypoint to the reading that settled, in s; 0.0 when
        nothing was sent.
    cycles : int
        ``command_position`` calls sent.
    overruns : int
        Cycles that started more than one period late.
    """

    history: FeedbackHistory
    q_held_rad: np.ndarray
    residual_rad: np.ndarray
    settle_time_s: float
    cycles: int
    overruns: int

    def __post_init__(self) -> None:
        """Store read-only copies of the arrays."""
        for name in ("q_held_rad", "residual_rad"):
            array = checked_joint_array(name, getattr(self, name))
            array.flags.writeable = False
            object.__setattr__(self, name, array)


class MoveFault(SafetyViolation):
    """A move stopped. The motors hold ``q_held_rad``; ``history`` is the latest one.

    Attributes
    ----------
    reasons : tuple of str
        Every reason of the failing cycle.
    fault_class : FaultClass
        The most severe class among them.
    history : FeedbackHistory
        The latest history: pass it to the next ``check_state`` on the held arm. The
        history from before the move would judge the next frames against the pose the
        arm has left.
    q_held_rad : np.ndarray
        The last target the backend accepted, which the motors hold; ``q_held_rad`` as
        passed to ``move_joints`` if no send succeeded. Shape (6,), in rad, read-only.
    """

    def __init__(
        self,
        reasons: list[str],
        fault_class: FaultClass,
        *,
        history: FeedbackHistory,
        q_held_rad: np.ndarray,
    ) -> None:
        super().__init__(reasons, fault_class)
        self.history = history
        q_held = checked_joint_array("q_held_rad", q_held_rad)
        q_held.flags.writeable = False
        self.q_held_rad = q_held


class _Move:
    """What one move keeps between cycles, and the steps every cycle shares."""

    def __init__(
        self,
        arm: ArmBackend,
        q_goal: np.ndarray,
        q_held: np.ndarray,
        history: FeedbackHistory,
        limits: RobotLimits,
        run_log: RunLog,
        clock: Callable[[], float],
        wait_until: Callable[[float], None],
        stop_requested: Callable[[], bool],
        parking: bool,
    ) -> None:
        self.arm = arm
        self.q_goal = q_goal
        self.limits = limits
        self.run_log = run_log
        self.clock = clock
        self.wait_until = wait_until
        self.stop_requested = stop_requested
        self.parking = parking
        self.history = history
        # The target the motors follow: the held one until the first send (D5).
        self.q_commanded = q_held
        self.sent = 0  # commands the backend accepted
        # Set before the first command_position call: a send that raises may still have
        # reached some motors, so from then on a fault holds the arm (08a sci-review MINOR 1).
        self.send_attempted = False
        # When the last waypoint was sent: the settle time and its timeout count from it,
        # not from the hold commands that follow (D4.6).
        self.last_waypoint_time_s = math.nan
        self.read_time_s = clock()  # the latest reading's time, for the events
        self.t0_s = math.nan  # the stream's schedule starts here (D4.5)
        self.overruns = 0
        # Per joint, the reading time at which the tracking error went above its limit;
        # NaN while it is within it (D5; pre-check note 1: one timer per joint).
        self.tracking_since_s = np.full(N_JOINTS, math.nan)
        # A hold after you have been alerted (hold_joints, 08b D3): only BACKSTOP and a
        # backend that cannot be read still raise. The faults of the latest cycle that
        # it did not raise are kept for the session (08b sci-review MAJOR, MINOR 1).
        self.alerted = False
        self.suppressed: list[_Fault] = []

    def wait_for_cycle(self, i: int) -> None:
        """Wait for cycle i's start, t0 + i * CONTROL_PERIOD_S, and count it if late."""
        # A product, not a running sum, so rounding does not accumulate (step 07, MINOR 2).
        start_s = self.t0_s + i * CONTROL_PERIOD_S
        self.wait_until(start_s)
        late_s = self.clock() - start_s
        # More than one period late: count it and move the schedule by the delay. Catching
        # up instead would send several waypoints back to back, a jump of the target; this
        # way the arm moves more slowly along the same path.
        if late_s > CONTROL_PERIOD_S:
            self.overruns += 1
            self.t0_s += late_s

    def judge(self, waypoint: _Waypoint | None, where: str, settle: bool = False) -> bool:
        """Judge one fresh reading; raise MoveFault with every reason; return True if settled.

        ``waypoint`` is re-checked unless None (step 1). With ``settle``, the reading
        must also be settled before ``settle_timeout_s`` from the last waypoint (D4.6).
        """
        # check_state's faults come first, then the other checks'; the order and the
        # wording of each reason are read by replay.py (09b), D4.
        faults: list[_Fault] = []
        state_passed = False
        read_failed = False
        try:
            state = self.arm.read_state()
        except ArmBackendError as error:
            read_failed = True
            faults.append((FaultClass.STOP_AND_ALERT, f"read_state failed: {error}"))
        else:
            self.read_time_s = state.read_time_s
            self.run_log.log_reading(state)
            try:
                history, warnings = check_state(
                    state, self.history, self.limits, parking=self.parking
                )
            except FeedbackFault as violation:
                # Each reason keeps its own class, so the session can tell a 90 degC
                # reading from the stale motor that came with it.
                faults += violation.faults
                # An alerted hold keeps following the frames: with the old history, a
                # joint drifting 0.005 rad per cycle would after 5 cycles read as a bad
                # frame on every cycle, and a bad frame's 125 degC is never judged (08b
                # sci-review MAJOR). Tracking is not judged on this reading either way
                # (pre-check note 3).
                if self.alerted:
                    self.history = violation.history
            else:
                self.history = history
                self.run_log.log_warnings(state.read_time_s, warnings)
                faults += self._tracking_faults()
                state_passed = True

        try:
            self.run_log.check_healthy()
        except RunLogError as error:
            faults.append((FaultClass.STOP_AND_ALERT, f"run log: {error}"))
        if self.stop_requested():
            faults.append((FaultClass.STOP_AND_ALERT, "stop requested"))
        # The waypoint passed before the move, so a failure now means something changed:
        # STOP_AND_ALERT, not REFUSED (D6, R3).
        if waypoint is not None:
            try:
                check_waypoint(*waypoint, CONTROL_PERIOD_S, self.limits)
            except SafetyViolation as refusal:
                faults += [
                    (FaultClass.STOP_AND_ALERT, f"{where} failed its re-check: {reason}")
                    for reason in refusal.reasons
                ]

        settled = False
        if settle and state_passed:
            settled, settle_fault = self._settle_check()
            if settle_fault is not None:
                faults.append(settle_fault)
        # In an alerted hold you have already been told, so a cycle raises only for the
        # temperature backstop, then with every reason. The other faults are kept for the
        # session, which alerts you about new ones (a motor at 90 degC, the run log). A
        # backend that cannot be read is never held back: the arm could not be watched at
        # all (08b pre-check note 1).
        self.suppressed = []
        has_backstop = any(fault_class is FaultClass.BACKSTOP for fault_class, _ in faults)
        if self.alerted and not read_failed and not has_backstop:
            self.suppressed = faults
            faults = []
        if faults:
            self.fail(faults)
        return settled

    def _tracking_faults(self) -> list[_Fault]:
        """List the joints whose tracking error has stayed above its limit for the grace time."""
        # The last good angle, never the reading's: a bad frame's values are not used (5b).
        error_rad = np.abs(self.history.last_good_q_rad - self.q_commanded)
        limit_rad = self.limits.tracking_joint_error_max_rad
        grace_s = self.limits.tracking_grace_s
        faults: list[_Fault] = []
        for k in range(N_JOINTS):
            if not error_rad[k] > limit_rad:
                self.tracking_since_s[k] = math.nan
                continue
            if math.isnan(self.tracking_since_s[k]):
                self.tracking_since_s[k] = self.read_time_s
            lasted_s = self.read_time_s - float(self.tracking_since_s[k])
            # Inclusive, as every bound of the gate: lasting exactly the grace time is a fault.
            # Written so that NaN would also be a fault, as everywhere in the gate.
            if not lasted_s < grace_s:
                # This wording is read by replay.py (09b).
                reason = (
                    f"{JOINT_NAMES[k]} tracking error {float_text(error_rad[k])} rad "
                    f"has been above tracking_joint_error_max_rad {float_text(limit_rad)} "
                    f"for {float_text(lasted_s)} s, "
                    f"at or above tracking_grace_s {float_text(grace_s)}"
                )
                faults.append((FaultClass.STOP_AND_ALERT, reason))
        return faults

    def _settle_check(self) -> tuple[bool, _Fault | None]:
        """Return whether every joint has settled, and the settle-timeout fault if any."""
        residual_rad = self.history.last_good_q_rad - self.q_goal
        tolerance_rad = self.limits.settle_joint_error_max_rad
        latest_good = self.history.bad_in_a_row == 0
        within = np.abs(residual_rad) <= tolerance_rad
        if np.all(latest_good) and np.all(within):
            return True, None

        waited_s = self.read_time_s - self.last_waypoint_time_s
        timeout_s = self.limits.settle_timeout_s
        if waited_s < timeout_s:
            return False, None
        residuals = ", ".join(
            f"{JOINT_NAMES[k]} {float_text(residual_rad[k])} rad" for k in range(N_JOINTS)
        )
        # This wording is read by replay.py (09b).
        reason = (
            f"not settled {float_text(waited_s)} s after the last waypoint, at or above "
            f"settle_timeout_s {float_text(timeout_s)}: residual {residuals}; "
            f"settle_joint_error_max_rad {float_text(tolerance_rad)}"
        )
        bad_joints = [JOINT_NAMES[k] for k in range(N_JOINTS) if not latest_good[k]]
        if bad_joints:
            reason += f"; latest frame bad on {', '.join(bad_joints)}"
        return False, (FaultClass.STOP_AND_ALERT, reason)

    def send(self, q_rad: np.ndarray, dq_rad_s: np.ndarray) -> float:
        """Send one command, with the gravity feed-forward at the commanded q; log it.

        Returns the clock time of the send, in s.
        """
        tau_ff_nm = gravity_torque_nm(q_rad)
        send_time_s = self.clock()
        self.send_attempted = True
        try:
            self.arm.command_position(q_rad, dq_rad_s, tau_ff_nm)
        except ArmBackendError as error:
            self.fail([(FaultClass.STOP_AND_ALERT, f"command_position failed: {error}")])
        self.run_log.log_command(
            "command", send_time_s, q_rad=q_rad, dq_rad_s=dq_rad_s, tau_ff_nm=tau_ff_nm
        )
        self.q_commanded = q_rad
        self.sent += 1
        return send_time_s

    def fail(self, faults: list[_Fault]) -> NoReturn:
        """Stop the motors if a send was tried, log the fault, and raise one MoveFault (D6)."""
        # The most severe class present (D6).
        classes = {fault_class for fault_class, _ in faults}
        for fault_class in _CLASS_ORDER:
            if fault_class in classes:
                break
        fault = MoveFault(
            [reason for _, reason in faults],
            fault_class,
            history=self.history,
            q_held_rad=self.q_commanded,
        )
        # Layer 1 comes first, so nothing, not even the log, stands between the fault and
        # the hold. If no send was tried, the motors still hold what the session gave
        # them. A first send that raised counts as tried: on a real bus it may have
        # reached some motors before failing (Inc 11), and a dead bus must reach the
        # caller as the hold's ArmBackendError, as it does after any later send.
        if self.send_attempted:
            behaviour = self.limits.fault_stop_behaviour
            send_time_s = self.clock()
            try:
                self.arm.stop(behaviour)
            except ArmBackendError as hold_error:
                # The software cannot hold the arm: the E-stop's case (section 6).
                self.run_log.log_event(
                    "fault", self.read_time_s, str(fault), fault_class=fault_class
                )
                # This wording is read by replay.py (09b).
                failed = f"stop({behaviour.value}) failed: {hold_error}"
                self.run_log.log_event("fault", self.read_time_s, failed)
                raise hold_error from fault
            self.run_log.log_command(f"stop_{behaviour.value}", send_time_s)
        self.run_log.log_event("fault", self.read_time_s, str(fault), fault_class=fault_class)
        raise fault


def _check_arguments(
    arm: ArmBackend,
    history: FeedbackHistory,
    limits: RobotLimits,
    run_log: RunLog,
    functions: dict[str, Callable],
    flags: dict[str, bool],
) -> None:
    """Raise TypeError if an argument shared by move_joints and hold_joints is malformed."""
    if not isinstance(arm, ArmBackend):
        raise TypeError(f"arm must be an ArmBackend, got {type(arm).__name__}")
    if not isinstance(history, FeedbackHistory):
        raise TypeError(f"history must be a FeedbackHistory, got {type(history).__name__}")
    if not isinstance(limits, RobotLimits):
        raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
    if not isinstance(run_log, RunLog):
        raise TypeError(f"run_log must be a RunLog, got {type(run_log).__name__}")
    for name, function in functions.items():
        if not callable(function):
            raise TypeError(f"{name} must be callable, got {function!r}")
    for name, flag in flags.items():
        if not isinstance(flag, bool):
            raise TypeError(f"{name} must be a bool, got {flag!r}")


def move_joints(
    arm: ArmBackend,
    q_goal_rad: np.ndarray,
    *,
    q_held_rad: np.ndarray,
    history: FeedbackHistory,
    limits: RobotLimits,
    run_log: RunLog,
    clock: Callable[[], float],
    wait_until: Callable[[float], None],
    stop_requested: Callable[[], bool],
    parking: bool = False,
) -> MoveResult:
    """Move the arm from the target it holds to ``q_goal_rad``, checked and on the record.

    The motors must be enabled and holding ``q_held_rad``. The steps and the checks of
    each cycle are in the module docstring. Step 1 judges a fresh reading, as every
    cycle does. Stream cycle i (i = 0 .. N-1) starts at t0 + i * ``CONTROL_PERIOD_S``,
    with t0 the clock after planning, and sends waypoint i + 1; settle cycles continue
    the same schedule. A settle cycle sends ``(q_goal, 0, gravity)`` only if its reading
    has not settled, so a move settled at the first reading after the last waypoint
    sends N commands. With Δq = 0 nothing is sent (N = 0, ``settle_time_s`` 0.0). The
    run log gets a ``move_start`` event, then a ``move_end`` event or a ``fault`` event.

    Parameters
    ----------
    arm : ArmBackend
        The arm, enabled.
    q_goal_rad : np.ndarray
        Goal angles of joints 1-6, shape (6,), in rad.
    q_held_rad : np.ndarray
        The target the motors hold now, shape (6,), in rad: the move is planned from it.
    history : FeedbackHistory
        The latest history, from ``start_feedback`` or the previous call.
    limits : RobotLimits
        The limits, from ``load_limits``.
    run_log : RunLog
        The run's log.
    clock : callable
        Host monotonic time, in s; the same clock as the readings' ``read_time_s``.
    wait_until : callable
        Returns at or after the clock time it is given.
    stop_requested : callable
        Returns True once a stop is requested (the Ctrl-C flag the session sets).
    parking : bool, default False
        True only for the safe-park move; passed to ``check_state`` (05b D8).

    Returns
    -------
    MoveResult
        The latest history, the held target, the residual, the settle time, the
        commands sent and the overruns.

    Raises
    ------
    MoveFault
        Listing every reason of the failing cycle, with the most severe class (D6).
    ArmBackendError
        If the hold after a fault cannot be sent (use the E-stop); its cause is the
        ``MoveFault``.
    TypeError, ValueError
        If an argument is malformed; raised before anything is read.
    """
    # Every argument is checked before the first read: a malformed call is a bug in the
    # caller and must not touch the arm.
    q_goal = checked_joint_array("q_goal_rad", q_goal_rad, finite=True)
    q_held = checked_joint_array("q_held_rad", q_held_rad, finite=True)
    _check_arguments(
        arm,
        history,
        limits,
        run_log,
        {"clock": clock, "wait_until": wait_until, "stop_requested": stop_requested},
        {"parking": parking},
    )

    move = _Move(
        arm, q_goal, q_held, history, limits, run_log, clock, wait_until, stop_requested, parking
    )
    # parking is recorded so that a replay judges every reading as the move did (08b D11);
    # this wording is read by replay.py (09b).
    run_log.log_event(
        "move_start",
        move.read_time_s,
        f"q_goal_rad {q_goal.tolist()} from q_held_rad {q_held.tolist()}; parking {parking}",
    )

    # Steps 1-2: the arm as it is now, then the goal.
    move.judge(None, "the reading before the move")
    try:
        check_target(q_goal, limits)
    except SafetyViolation as refusal:
        # This wording, and check_path's "waypoint i of N: ", is read by replay.py (09b).
        move.fail([(FaultClass.REFUSED, f"goal: {reason}") for reason in refusal.reasons])

    # Steps 3-4: plan from the held target, then check every waypoint before sending any.
    # The same q_held array starts the plan and the first check (step 6 note). check_path
    # gives check_waypoint's reasons for the first refused waypoint, in one model pass per
    # waypoint: nothing is sent meanwhile (08b follow-up, your decision D2).
    q_plan, dq_plan = min_jerk_trajectory(q_held, q_goal, limits)
    n = len(q_plan)
    at_rest = np.zeros(N_JOINTS)
    try:
        check_path(q_held, at_rest, q_plan, dq_plan, CONTROL_PERIOD_S, limits)
    except SafetyViolation as refusal:
        move.fail([(FaultClass.REFUSED, reason) for reason in refusal.reasons])
    # Each cycle re-checks its own waypoint, the step from the one before.
    waypoints: list[_Waypoint] = []
    for i in range(n):
        q_prev, dq_prev = (q_held, at_rest) if i == 0 else (q_plan[i - 1], dq_plan[i - 1])
        waypoints.append((q_prev, dq_prev, q_plan[i], dq_plan[i]))

    if n == 0:
        residual_rad = move.history.last_good_q_rad - q_goal
        run_log.log_event("move_end", move.read_time_s, "no move: q_goal equals q_held_rad")
        return MoveResult(move.history, q_goal, residual_rad, 0.0, 0, 0)

    # Step 5: stream, one waypoint per cycle.
    move.t0_s = clock()
    for i, waypoint in enumerate(waypoints):
        move.wait_for_cycle(i)
        move.judge(waypoint, f"waypoint {i + 1} of {n}")
        move.last_waypoint_time_s = move.send(q_plan[i], dq_plan[i])

    # Step 6: settle, holding the goal; the re-check of (q_goal, 0) passes trivially.
    hold = (q_goal, at_rest, q_goal, at_rest)
    cycle = n
    while True:
        move.wait_for_cycle(cycle)
        if move.judge(hold, "the hold at q_goal", settle=True):
            break
        move.send(q_goal, at_rest)
        cycle += 1

    residual_rad = move.history.last_good_q_rad - q_goal
    settle_time_s = move.read_time_s - move.last_waypoint_time_s
    run_log.log_event(
        "move_end",
        move.read_time_s,
        f"settled {float_text(settle_time_s)} s after the last waypoint; {move.sent} commands, "
        f"{move.overruns} overruns; residual_rad {residual_rad.tolist()}",
    )
    return MoveResult(move.history, q_goal, residual_rad, settle_time_s, move.sent, move.overruns)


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
    until: Callable[[FeedbackHistory], bool],
    alerted: bool = False,
    note_suppressed: Callable[[list[tuple[FaultClass, str]]], None] | None = None,
) -> FeedbackHistory:
    """Hold ``q_held_rad`` at 50 Hz, judging every reading, until ``until`` returns True.

    Sub-plan 08b, D3: the session's hold. Each cycle runs on a fixed schedule from the
    hold's start, judges a fresh reading as a settle cycle of ``move_joints`` does
    (``check_state``, tracking against the held target, the run log, the stop flag),
    sends ``(q_held, 0, gravity_torque_nm(q_held))`` and logs it, then calls
    ``until(history)`` with the latest history. The session handles your requests and
    the hold watchdog inside ``until``, so the schedule and the tracking timers run on.

    With ``alerted``, you have already been alerted: a cycle raises only if one of its
    faults is ``BACKSTOP``, and the hold keeps sending and watching the temperature. The
    history keeps following the frames through the faults it does not raise, so a joint
    that drifts or a motor that stays hot is still judged (08b sci-review MAJOR). Those
    faults go to ``note_suppressed`` after the send. A ``read_state`` that fails is
    still raised, since the arm could not be watched. Every reading is logged either way.

    Parameters
    ----------
    arm : ArmBackend
        The arm, enabled and holding ``q_held_rad``.
    q_held_rad : np.ndarray
        The target to hold, shape (6,), in rad.
    history : FeedbackHistory
        The latest history.
    limits : RobotLimits
        The limits, from ``load_limits``.
    run_log : RunLog
        The run's log.
    clock : callable
        Host monotonic time, in s; the same clock as the readings' ``read_time_s``.
    wait_until : callable
        Returns at or after the clock time it is given.
    stop_requested : callable
        Returns True once a stop is requested.
    until : callable
        Called with the latest history after each cycle's send; True ends the hold.
    alerted : bool, default False
        True if you have already been alerted (see above).
    note_suppressed : callable, optional
        With ``alerted``: called after a cycle's send with the faults that cycle did not
        raise, as (class, reason) pairs, when there are any. The session alerts you
        about those that are new (08b sci-review MAJOR and MINOR 1).

    Returns
    -------
    FeedbackHistory
        The latest history, when ``until`` returned True.

    Raises
    ------
    MoveFault
        As ``move_joints`` does, after ``stop(fault_stop_behaviour)``.
    ArmBackendError
        If the hold after a fault cannot be sent (use the E-stop); its cause is the
        ``MoveFault``.
    TypeError, ValueError
        If an argument is malformed; raised before anything is read.
    """
    q_held = checked_joint_array("q_held_rad", q_held_rad, finite=True)
    _check_arguments(
        arm,
        history,
        limits,
        run_log,
        {
            "clock": clock,
            "wait_until": wait_until,
            "stop_requested": stop_requested,
            "until": until,
        },
        {"alerted": alerted},
    )
    if note_suppressed is not None and not callable(note_suppressed):
        raise TypeError(f"note_suppressed must be callable or None, got {note_suppressed!r}")

    # A hold is a settle phase that never ends by itself: the held target is both the
    # goal and the target the motors follow.
    hold = _Move(
        arm, q_held, q_held, history, limits, run_log, clock, wait_until, stop_requested, False
    )
    hold.alerted = alerted
    at_rest = np.zeros(N_JOINTS)
    hold.t0_s = clock()
    cycle = 0
    while True:
        hold.wait_for_cycle(cycle)
        hold.judge(None, "the hold")
        hold.send(q_held, at_rest)
        if hold.suppressed and note_suppressed is not None:
            note_suppressed(hold.suppressed)
        if until(hold.history):
            return hold.history
        cycle += 1
