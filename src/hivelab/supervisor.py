"""The session: one loop that owns the arm while the torque is on (sub-plan 08b).

Layer 2 of ``foundation.md`` section 6. ``ArmController.run`` starts with the torque off
and returns when you end the session. You ask for things through an ``Operator`` (Inc
12's console, or a test script), polled once per cycle; only the session calls the arm.
The four states (Gate 1 decision H1):

- IDLE: torque off; waits for ``Enable`` or ``End``.
- MOVING: ``move_joints`` is running.
- HOLDING: the held target is sent and every reading judged at 50 Hz (``hold_joints``),
  also while the session waits for you, so a hold is never left unwatched (D1). An alert
  may be pending: then ``MoveTo`` waits for your ``Acknowledge`` (D4), only 125 °C stops
  the hold, and you are alerted once more if a motor reaches 90 °C or the run log fails.
  A ``MoveTo`` whose goal breaks a limit is refused inside the hold.
- LATCHED: torque off after a safe park or a backstop; only ``ClearLatch`` leaves it.

After a fault (D4): ``REFUSED``, the session alerts and keeps holding; ``STOP_AND_ALERT``,
it holds where the motors stopped and alerts; ``SAFE_PARK``, it moves to the park pose,
turns the torque off and latches (D5); ``BACKSTOP``, it turns the torque off and latches.
Nothing moves on a timer. SIGINT (Ctrl-C), SIGTERM and SIGHUP only set a stop flag (D9).
Every request, accepted or refused, and every state change go into the run log (D10).

Units are SI: rad, s, N·m; temperatures in °C.
"""

import math
import shutil
import signal
import threading
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Protocol, runtime_checkable

import numpy as np

from hivelab.arm.backend import (
    ArmBackend,
    ArmBackendError,
    FaultClass,
    JointState,
    StopBehaviour,
    checked_joint_array,
    checked_real,
)
from hivelab.commands import MoveFault, hold_joints, move_joints
from hivelab.constants import CONTROL_PERIOD_S, JOINT_NAMES, N_JOINTS, RUNLOG_BYTES_PER_S
from hivelab.robot.model import gravity_torque_nm
from hivelab.runlog import RunLog, RunLogError
from hivelab.safety.feedback import FeedbackHistory, start_feedback
from hivelab.safety.gate import SafetyViolation, check_target, float_text
from hivelab.safety.limits import RobotLimits

# A GB in the limits file is 10^9 bytes (limits.py, units).
_BYTES_PER_GB = 1e9

# The signals that ask the session to stop (D9). Windows has no SIGHUP.
_STOP_SIGNALS = [signal.SIGINT, signal.SIGTERM]
if hasattr(signal, "SIGHUP"):
    _STOP_SIGNALS.append(signal.SIGHUP)


class SessionState(Enum):
    """The four states of the session (Gate 1 decision H1)."""

    IDLE = "idle"  # torque off; waits for Enable or End
    MOVING = "moving"  # move_joints is running
    HOLDING = "holding"  # enabled; the held target is sent and every reading judged at 50 Hz
    LATCHED = "latched"  # torque off after SAFE_PARK or BACKSTOP; only ClearLatch leaves it


@dataclass(frozen=True)
class Enable:
    """Switch the motors on where the arm is, once every startup check passes (D6)."""


@dataclass(frozen=True, eq=False)
class MoveTo:
    """Move to ``q_goal_rad``: joints 1-6, shape (6,), finite, in rad.

    The goal is checked when the request is made and kept as a read-only copy, so it
    cannot change between your request and the move.

    Raises
    ------
    TypeError
        If the goal holds bool, text or other non-real values.
    ValueError
        If the goal does not have shape (6,), or holds NaN or inf.
    """

    q_goal_rad: np.ndarray

    def __post_init__(self) -> None:
        """Check the goal and store a read-only copy."""
        goal = checked_joint_array("q_goal_rad", self.q_goal_rad, finite=True)
        goal.flags.writeable = False
        object.__setattr__(self, "q_goal_rad", goal)


@dataclass(frozen=True)
class TorqueOff:
    """Switch the motors off where the arm is; joints 2-3 drop unless it is folded."""


@dataclass(frozen=True)
class Acknowledge:
    """You have seen the pending alert, so ``MoveTo`` is accepted again (D4)."""


@dataclass(frozen=True)
class ClearLatch:
    """Your confirmation that the latch may clear, once the checks of D7 pass."""


@dataclass(frozen=True)
class End:
    """End the session: from IDLE or LATCHED, or from a hold at the park pose (D2)."""


Request = Enable | MoveTo | TorqueOff | Acknowledge | ClearLatch | End


@runtime_checkable
class Operator(Protocol):
    """You, through a console (Inc 12) or a test script.

    Only the session's thread calls these methods, and neither may block: a blocking
    call stalls the hold, and its next reading is then stale. A console reads your input
    on its own thread and hands the requests over through a queue.
    """

    def poll(self) -> Request | None:
        """Return your next request, or None if there is none; never blocks."""

    def alert(self, message: str) -> None:
        """Show you an alert; never blocks."""


class SessionError(RuntimeError):
    """The session cannot start: not on the main thread, run twice, or too little disk."""


def _cycles_text(cycles: list[int]) -> str:
    """Name the run-log cycles of the startup readings, for the replay (D11).

    The wording is read by replay.py (09b).
    """
    if not cycles:
        return "no startup reading logged"
    return f"startup readings in cycles {cycles[0]}-{cycles[-1]}"


class ArmController:
    """One session on one arm, from torque off to your ``End`` (sub-plan 08b).

    Parameters
    ----------
    arm : ArmBackend
        The arm, with the torque off.
    limits : RobotLimits
        The limits, from ``load_limits``.
    run_log : RunLog
        The run's log, open.
    clock : callable
        Host monotonic time, in s; the same clock as the readings' ``read_time_s``.
    wait_until : callable
        Returns at or after the clock time it is given. It must sleep, not spin: the
        run log's writer thread needs the time (08a build note).
    operator : Operator
        Where your requests come from and the alerts go.
    planned_duration_s : float
        How long you plan to run, in s, for the free-disk check (D11).

    Raises
    ------
    TypeError
        If an argument has the wrong type (a bool ``planned_duration_s`` included).
    ValueError
        If ``planned_duration_s`` is not finite and positive.
    """

    def __init__(
        self,
        arm: ArmBackend,
        *,
        limits: RobotLimits,
        run_log: RunLog,
        clock: Callable[[], float],
        wait_until: Callable[[float], None],
        operator: Operator,
        planned_duration_s: float,
    ) -> None:
        # Every argument is checked before the session exists: a malformed call is a bug
        # in the caller and must never reach the arm.
        if not isinstance(arm, ArmBackend):
            raise TypeError(f"arm must be an ArmBackend, got {type(arm).__name__}")
        if not isinstance(limits, RobotLimits):
            raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
        if not isinstance(run_log, RunLog):
            raise TypeError(f"run_log must be a RunLog, got {type(run_log).__name__}")
        if not callable(clock):
            raise TypeError(f"clock must be callable, got {clock!r}")
        if not callable(wait_until):
            raise TypeError(f"wait_until must be callable, got {wait_until!r}")
        if not isinstance(operator, Operator):
            raise TypeError(f"operator must have poll() and alert(), got {type(operator).__name__}")
        # checked_real refuses bool: Python counts True as the number 1 (pre-check note 5).
        duration_s = checked_real("planned_duration_s", planned_duration_s, positive=True)

        self._arm = arm
        self._limits = limits
        self._run_log = run_log
        self._clock = clock
        self._wait_until = wait_until
        self._operator = operator
        self._planned_duration_s = duration_s

        self._state = SessionState.IDLE
        self._alert_pending = False  # a flag of HOLDING (D2, D4)
        self._ran = False
        self._ended = False
        self._stop_flag = False  # set only by the signal handler (D9)
        # While the torque is on: the target the motors hold, and the latest history.
        self._q_held: np.ndarray | None = None
        self._history: FeedbackHistory | None = None
        # The hold watchdog (D8): when the hold started, and the alerts it has given.
        self._hold_since_s = math.nan
        self._hold_alerts = 0
        # In an alerted hold: whether you have been told of a motor at 90 degC, and of a
        # failed run log (08b sci-review MAJOR and MINOR 1); each is told once per hold.
        self._hot_alerted = False
        self._log_alerted = False
        # A request accepted inside a hold, acted on once hold_joints has returned.
        self._accepted: Request | None = None

    @property
    def state(self) -> SessionState:
        """The session's state."""
        return self._state

    def run(self) -> SessionState:
        """Run the session from IDLE until an accepted ``End``; return IDLE or LATCHED.

        Before anything else, the run log's disk must have room for the planned run
        (D11). Then each cycle either holds and polls the operator (HOLDING), or waits
        one control period and polls (IDLE, LATCHED). Moves run inside a cycle.

        Returns
        -------
        SessionState
            IDLE, or LATCHED if the session ended latched.

        Raises
        ------
        SessionError
            On a thread other than the main one, on a second call, or with too little
            free disk; raised before anything is read or any handler installed.
        ArmBackendError
            If the arm cannot be reached outside an enable: you have been alerted to
            use the E-stop, and it is logged.
        MoveFault
            If an alerted hold can no longer read or command the arm; as above.
        """
        # Only the main thread can install signal handlers, and without them Ctrl-C would
        # raise KeyboardInterrupt in the middle of a cycle (D9).
        if threading.current_thread() is not threading.main_thread():
            raise SessionError("run() must be called on the main thread, to own Ctrl-C (D9)")
        if self._ran:
            raise SessionError("this session has already run: start a new ArmController")
        self._ran = True
        disk_text = self._check_free_disk()

        previous_handlers = {}
        for signum in _STOP_SIGNALS:
            previous_handlers[signum] = signal.signal(signum, self._on_stop_signal)
        ended_by = "End"
        try:
            self._log_state(f"session started in IDLE; {disk_text}")
            while not self._ended:
                if self._state is SessionState.HOLDING:
                    self._hold()
                else:
                    self._torque_off_cycle()
        except ArmBackendError as error:
            ended_by = f"ArmBackendError: {error}"
            self._report_lost_arm(str(error))
            raise
        except BaseException as error:
            # Recorded only; it propagates unchanged. The arm is not touched here:
            # torque off would drop it, and the motors already hold.
            ended_by = f"{type(error).__name__}: {error}"
            raise
        finally:
            for signum, handler in previous_handlers.items():
                # None means a handler not installed from Python; the default is the
                # closest Python can restore.
                signal.signal(signum, signal.SIG_DFL if handler is None else handler)
            self._log_state(f"session ended in {self._state_text()} ({ended_by})")
        return self._state

    # --- Start ------------------------------------------------------------------------

    def _check_free_disk(self) -> str:
        """Raise SessionError unless the run log's disk has room for the run (D11)."""
        # Your R5 formula: the floor, plus the log's growth over the planned run. Rounded
        # up, because the free space is a whole number of bytes (pre-check note 5).
        floor_gb = self._limits.runlog_disk_free_min_gb
        needed_bytes = floor_gb * _BYTES_PER_GB + RUNLOG_BYTES_PER_S * self._planned_duration_s
        formula = (
            f"runlog_disk_free_min_gb {float_text(floor_gb)} x 1e9 + RUNLOG_BYTES_PER_S "
            f"{float_text(RUNLOG_BYTES_PER_S)} x planned_duration_s "
            f"{float_text(self._planned_duration_s)}"
        )
        # A finite but huge planned duration (1e308 s) overflows the product to inf, and
        # math.ceil(inf) would raise OverflowError instead of this refusal (sci-review
        # MINOR 2).
        if not math.isfinite(needed_bytes):
            raise SessionError(f"too little free disk for the run log: {formula} is not finite")
        needed = math.ceil(needed_bytes)
        folder = self._run_log.path.parent
        free = shutil.disk_usage(folder).free
        text = f"{free} bytes free on the disk of {folder}, {needed} needed: {formula}"
        if not free >= needed:
            raise SessionError(f"too little free disk for the run log: {text}")
        return text

    def _on_stop_signal(self, signum: int, frame: object) -> None:
        """Set the stop flag; nothing else happens in a handler (D9)."""
        self._stop_flag = True

    def _stop_requested(self) -> bool:
        """Return the stop flag, for move_joints and hold_joints."""
        return self._stop_flag

    # --- Torque off: IDLE and LATCHED ---------------------------------------------------

    def _torque_off_cycle(self) -> None:
        """One cycle with the torque off: the stop flag ends the session; else poll once."""
        self._wait_until(self._clock() + CONTROL_PERIOD_S)
        if self._stop_flag:
            # With the torque off, a stop request is an End (D9).
            self._stop_flag = False
            self._log_request(f"stop signal in {self._state_text()}: accepted as End")
            self._ended = True
            return
        request = self._operator.poll()
        if request is None or not self._take(request, None):
            return
        if isinstance(request, Enable):
            self._enable()
        elif isinstance(request, ClearLatch):
            self._clear_latch()
        elif isinstance(request, End):
            self._ended = True

    def _enable(self) -> None:
        """Switch the motors on once every check of D6 has passed; otherwise stay IDLE."""
        history, cycles_text, reasons = self._startup_checks()
        if history is not None:
            # The wording of these refusal reasons is read by replay.py (09b).
            # D6.4: the start pose, gravity feed-forward caps included.
            try:
                check_target(history.last_good_q_rad, self._limits)
            except SafetyViolation as refusal:
                reasons += [f"start pose: {reason}" for reason in refusal.reasons]
            # The arm must never run unrecorded (pre-check note 4).
            try:
                self._run_log.check_healthy()
            except RunLogError as error:
                reasons.append(f"run log: {error}")
            # Left set, so that in IDLE it then ends the session (D9).
            if self._stop_flag:
                reasons.append("stop requested")
        if history is None or reasons:
            self._refuse("Enable", reasons, cycles_text)
            return

        # D6.5: the held target is the consensus pose, held with gravity at it.
        q_rad = history.last_good_q_rad
        tau_ff_nm = gravity_torque_nm(q_rad)
        send_time_s = self._clock()
        try:
            self._arm.enable(tau_ff_nm)
        except ArmBackendError as error:
            # The contract leaves no motor enabled, so the session stays IDLE.
            self._refuse("Enable", [f"enable failed: {error}"], cycles_text)
            return
        self._run_log.log_command("enable", send_time_s, tau_ff_nm=tau_ff_nm)
        self._q_held = q_rad.copy()
        self._history = history
        self._enter_holding(f"enabled at q_rad {q_rad.tolist()}; {cycles_text}")

    def _clear_latch(self) -> None:
        """Leave LATCHED for IDLE if a fresh consensus passes and every motor is cool (D7)."""
        _, cycles_text, reasons = self._startup_checks()
        if reasons:
            self._refuse("ClearLatch", reasons, cycles_text)
            return
        self._set_state(SessionState.IDLE, f"latch cleared; {cycles_text}")

    def _startup_checks(self) -> tuple[FeedbackHistory | None, str, list[str]]:
        """Run steps 1-3 of D6: startup readings, their consensus, every motor cool enough.

        Returns the history (None if the consensus failed), the run-log cycles of the
        readings as text, and every reason to refuse.
        """
        readings: list[JointState] = []
        cycles: list[int] = []
        first_s = self._clock()
        for i in range(self._limits.feedback_startup_readings_min):
            # One reading per control period, on the session's schedule (D6.1).
            self._wait_until(first_s + i * CONTROL_PERIOD_S)
            try:
                state = self._arm.read_state()
            except ArmBackendError as error:
                # The torque is off, so there is nothing to stop: the request is refused.
                return None, _cycles_text(cycles), [f"read_state failed: {error}"]
            cycles.append(self._run_log.log_reading(state))
            readings.append(state)
        cycles_text = _cycles_text(cycles)

        try:
            history, warnings = start_feedback(readings, self._limits)
        except SafetyViolation as violation:
            # This label and the resume-temperature reason below are read by replay.py (09b).
            label = f"startup consensus ({violation.fault_class.value})"
            return None, cycles_text, [f"{label}: {reason}" for reason in violation.reasons]
        self._run_log.log_warnings(readings[-1].read_time_s, warnings)

        # D7 option (a), R4: every enable, in every process, waits until every motor has
        # cooled to the resume level, so a restart cannot skip the cooling.
        resume_c = self._limits.motor_temperature_resume_c
        reasons = []
        for k in range(N_JOINTS):
            temp_c = float(readings[-1].temp_c[k])
            if not temp_c <= resume_c:
                reasons.append(
                    f"{JOINT_NAMES[k]} temperature {float_text(temp_c)} degC is above "
                    f"motor_temperature_resume_c {float_text(resume_c)}"
                )
        return history, cycles_text, reasons

    def _refuse(self, what: str, reasons: list[str], cycles_text: str) -> None:
        """Log and alert a refused Enable or ClearLatch, with every reason; nothing is sent."""
        # This layout is read by replay.py (09b).
        lines = "\n".join(f"- {reason}" for reason in reasons)
        message = f"{what} refused ({cycles_text}):\n{lines}"
        self._run_log.log_event("fault", self._clock(), message, fault_class=FaultClass.REFUSED)
        self._operator.alert(message)

    # --- Torque on: HOLDING and MOVING ----------------------------------------------------

    def _hold(self) -> None:
        """Hold until a request or a fault ends the hold, then act on it (D3, D4)."""
        alerted = self._alert_pending
        self._accepted = None
        try:
            self._history = hold_joints(
                self._arm,
                q_held_rad=self._q_held,
                history=self._history,
                limits=self._limits,
                run_log=self._run_log,
                clock=self._clock,
                wait_until=self._wait_until,
                stop_requested=self._stop_requested,
                until=self._hold_cycle,
                alerted=alerted,
                note_suppressed=self._note_suppressed,
            )
        except MoveFault as fault:
            # An alerted hold raises only BACKSTOP, or a backend it could not read or
            # command (pre-check note 1). Holding again would only repeat that failure
            # every cycle, so the session ends with the E-stop alert.
            if alerted and fault.fault_class is not FaultClass.BACKSTOP:
                self._report_lost_arm(str(fault))
                raise
            self._handle_fault(fault)
            return

        request = self._accepted
        if isinstance(request, MoveTo):
            self._move(request.q_goal_rad)
        elif isinstance(request, Acknowledge):
            # The hold goes on; its watchdog timer is not restarted.
            self._set_state(SessionState.HOLDING, "alert acknowledged")
        elif isinstance(request, TorqueOff):
            self._torque_off()
            self._set_state(SessionState.IDLE, "TorqueOff")
        elif isinstance(request, End):
            self._torque_off()
            self._set_state(SessionState.IDLE, "End at the park pose")
            self._ended = True

    def _hold_cycle(self, history: FeedbackHistory) -> bool:
        """Do the session's part of each hold cycle: watchdog, stop flag, one poll.

        ``hold_joints`` calls it after each send; True ends the hold. Refused requests
        and watchdog alerts stay inside the hold, so its schedule and tracking timers
        run on (pre-check note 2).
        """
        self._watch_hold()
        if self._stop_flag and self._alert_pending:
            # An alerted hold does not raise "stop requested": you are alerted again (D9).
            self._stop_flag = False
            self._log_request("stop signal with an alert pending: alerted again")
            self._operator.alert(
                f"stop requested: the arm holds q_rad {self._q_held.tolist()} with an alert "
                "pending: TorqueOff, or Acknowledge then MoveTo the park pose"
            )
        request = self._operator.poll()
        if request is None or not self._take(request, history):
            return False
        self._accepted = request
        return True

    def _note_suppressed(self, faults: list[tuple[FaultClass, str]]) -> None:
        """Alert once per alerted hold if a motor reaches 90 degC, or the run log fails.

        An alerted hold raises only BACKSTOP; these two are news for you if they appear
        after the alert (08b sci-review MAJOR, MINOR 1). The hold goes on either way, and
        its 125 degC backstop keeps watching.
        """
        hot = [reason for fault_class, reason in faults if fault_class is FaultClass.SAFE_PARK]
        if hot and not self._hot_alerted:
            self._hot_alerted = True
            lines = "\n".join(f"- {reason}" for reason in hot)
            message = (
                f"a motor is hot while the arm holds q_rad {self._q_held.tolist()} with an "
                f"alert pending:\n{lines}\nAcknowledge to let the session park the arm "
                "once the first fault has cleared, or TorqueOff; at 125 degC the torque "
                "goes off"
            )
            self._log_state(f"HOLDING (alert pending): {message}")
            self._operator.alert(message)
        # A failed run log is a STOP_AND_ALERT among the others; asking the log itself
        # tells it apart without reading the reasons.
        if not self._log_alerted:
            try:
                self._run_log.check_healthy()
            except RunLogError as error:
                self._log_alerted = True
                message = (
                    f"the run log failed ({error}) while the arm holds q_rad "
                    f"{self._q_held.tolist()} with an alert pending: what happens now may "
                    "not be recorded, and no move can start. End if the arm is at the park "
                    "pose, else TorqueOff; at 125 degC the torque goes off"
                )
                self._log_state(f"HOLDING (alert pending): {message}")
                self._operator.alert(message)

    def _watch_hold(self) -> None:
        """Alert each time the hold has lasted another session_hold_alert_s (D8)."""
        held_s = self._clock() - self._hold_since_s
        # Inclusive: a hold of exactly session_hold_alert_s gives its first alert.
        due = math.floor(held_s / self._limits.session_hold_alert_s)
        if due <= self._hold_alerts:
            return
        self._hold_alerts = due
        message = f"holding for {held_s:.1f} s at q_rad {self._q_held.tolist()}; nothing moves"
        if self._alert_pending:
            message += "; an alert is pending"
        self._log_state(f"HOLDING: {message}")
        self._operator.alert(message)

    def _move(self, q_goal_rad: np.ndarray) -> None:
        """Move from the held target to the goal; a fault goes to D4."""
        self._set_state(SessionState.MOVING, f"MoveTo q_goal_rad {q_goal_rad.tolist()}")
        try:
            result = move_joints(
                self._arm,
                q_goal_rad,
                q_held_rad=self._q_held,
                history=self._history,
                limits=self._limits,
                run_log=self._run_log,
                clock=self._clock,
                wait_until=self._wait_until,
                stop_requested=self._stop_requested,
            )
        except MoveFault as fault:
            self._handle_fault(fault)
            return
        self._q_held = result.q_held_rad
        self._history = result.history
        self._enter_holding("the move settled")

    def _handle_fault(self, fault: MoveFault) -> None:
        """Act on a fault of a move or of a plain hold, by its class (D4)."""
        # Layer 1 has already acted: the motors hold fault.q_held_rad.
        self._q_held = fault.q_held_rad
        self._history = fault.history
        fault_class = fault.fault_class
        if fault_class is FaultClass.REFUSED:
            self._enter_holding("the move was refused; nothing was sent")
            self._operator.alert(f"MoveTo refused, nothing was sent; the arm holds. {fault}")
        elif fault_class is FaultClass.STOP_AND_ALERT:
            # The stop flag, if set, has been acted on: the arm holds and you are alerted.
            self._stop_flag = False
            self._enter_holding(f"stop and alert: {fault}", alert_pending=True)
            self._operator.alert(
                f"the arm holds q_rad {self._q_held.tolist()}. {fault}\n"
                "Acknowledge, then MoveTo; or TorqueOff"
            )
        elif fault_class is FaultClass.SAFE_PARK:
            self._safe_park(fault)
        elif fault_class is FaultClass.BACKSTOP:
            self._stop_flag = False
            self._latch(f"backstop. {fault}")
        else:
            raise ValueError(f"unknown fault class {fault_class!r}; the arm holds")

    def _safe_park(self, fault: MoveFault) -> None:
        """Move to the park pose with ``parking=True``, then torque off and LATCHED (D5)."""
        self._operator.alert(f"safe park: moving to the park pose, then torque off. {fault}")
        self._set_state(SessionState.MOVING, f"safe park. {fault}")
        try:
            result = move_joints(
                self._arm,
                self._limits.park_pose_rad,
                q_held_rad=self._q_held,
                history=self._history,
                limits=self._limits,
                run_log=self._run_log,
                clock=self._clock,
                wait_until=self._wait_until,
                stop_requested=self._stop_requested,
                parking=True,
            )
        except MoveFault as park_fault:
            self._q_held = park_fault.q_held_rad
            self._history = park_fault.history
            if park_fault.fault_class is FaultClass.BACKSTOP:
                self._stop_flag = False
                self._latch(f"the safe park ended in a backstop. {park_fault}")
                return
            # A refused path, or a STOP_AND_ALERT on the way (R3, option b): hold where
            # the motors stopped, and alert. The alerted hold does not park again before
            # your Acknowledge, and its backstop still cuts the torque at 125 degC.
            if park_fault.fault_class is FaultClass.STOP_AND_ALERT:
                self._stop_flag = False
            self._enter_holding(f"the safe park failed. {park_fault}", alert_pending=True)
            # A safe park starts from a motor at 90 degC, so this alert already says so.
            self._hot_alerted = True
            self._operator.alert(
                f"the safe park failed; the arm holds q_rad {self._q_held.tolist()}. "
                f"{park_fault}\nAcknowledge to try the park again, or TorqueOff"
            )
            return
        self._q_held = result.q_held_rad
        self._history = result.history
        self._latch("parked after a safe park")

    def _latch(self, why: str) -> None:
        """Torque off, then LATCHED, then an alert (D4, D5)."""
        self._torque_off()
        self._set_state(SessionState.LATCHED, why)
        resume_c = self._limits.motor_temperature_resume_c
        self._operator.alert(
            f"torque off, LATCHED: {why}\nClearLatch once every motor is at or below "
            f"motor_temperature_resume_c {float_text(resume_c)} degC"
        )

    def _torque_off(self) -> None:
        """Switch the motors off and log it; ArmBackendError if it cannot (use the E-stop)."""
        send_time_s = self._clock()
        self._arm.stop(StopBehaviour.TORQUE_OFF)
        self._run_log.log_command("stop_torque_off", send_time_s)
        self._q_held = None
        self._history = None

    def _report_lost_arm(self, detail: str) -> None:
        """Alert that the arm cannot be reached (use the E-stop), then log it as a fault."""
        # This wording is read by replay.py (09b).
        message = f"the session cannot reach the arm: use the E-stop. {detail}"
        self._operator.alert(message)
        self._run_log.log_event("fault", self._clock(), message)

    # --- Requests and states ------------------------------------------------------------

    def _take(self, request: object, history: FeedbackHistory | None) -> bool:
        """Accept or refuse a request by the D2 table, and a MoveTo by its goal; True if accepted.

        Every request is logged (D10).
        """
        reason = self._refusal(request, history)
        if isinstance(request, MoveTo):
            name = f"MoveTo q_goal_rad {request.q_goal_rad.tolist()}"
        elif isinstance(request, Request):
            name = type(request).__name__
        else:
            name = repr(request)
        if reason is not None:
            self._log_request(f"{name}: refused in {self._state_text()}: {reason}")
            self._operator.alert(f"{name} refused: {reason}")
            return False

        # A MoveTo's goal is checked here, inside the hold, as move_joints would check it:
        # a refused goal then never ends the hold, so its tracking timers and watchdog run
        # on (08b follow-up, your decision D3, option a). It is logged and alerted as
        # move_joints' REFUSED was. A goal that passes but whose path is refused still
        # leaves the hold (accepted for M1).
        if isinstance(request, MoveTo):
            try:
                check_target(request.q_goal_rad, self._limits)
            except SafetyViolation as refusal:
                # This wording is read by replay.py (09b).
                goal_reasons = [f"goal: {goal_reason}" for goal_reason in refusal.reasons]
                fault = SafetyViolation(goal_reasons, FaultClass.REFUSED)
                self._log_request(f"{name}: refused in {self._state_text()}: its goal is refused")
                self._run_log.log_event(
                    "fault", self._clock(), str(fault), fault_class=FaultClass.REFUSED
                )
                self._operator.alert(f"MoveTo refused, nothing was sent; the arm holds. {fault}")
                return False
        self._log_request(f"{name}: accepted in {self._state_text()}")
        return True

    def _refusal(self, request: object, history: FeedbackHistory | None) -> str | None:
        """Return why the request is refused in the current state, or None (D2)."""
        idle = self._state is SessionState.IDLE
        holding = self._state is SessionState.HOLDING
        latched = self._state is SessionState.LATCHED
        pending = holding and self._alert_pending
        if isinstance(request, Enable):
            if idle:
                return None
            if latched:
                return "the session is LATCHED: ClearLatch first"
            return "the motors are already enabled"
        if isinstance(request, MoveTo):
            if holding and not pending:
                return None
            if pending:
                return "an alert is pending: Acknowledge first"
            if latched:
                return "the session is LATCHED: ClearLatch, then Enable"
            return "the torque is off: Enable first"
        if isinstance(request, TorqueOff):
            return None if holding else "the torque is already off"
        if isinstance(request, Acknowledge):
            return None if pending else "no alert is pending"
        if isinstance(request, ClearLatch):
            return None if latched else "the session is not LATCHED"
        if isinstance(request, End):
            return self._not_at_park(history) if holding else None
        # A bug in the operator: refused and alerted, so the hold stays watched.
        return f"not a request: {request!r}"

    def _not_at_park(self, history: FeedbackHistory) -> str | None:
        """Return why End may not turn the torque off here, or None at the park pose.

        At park (pre-check note 3): the held target and every joint's last good angle
        within ``settle_joint_error_max_rad`` of ``park_pose_rad``, with no joint's
        latest frame bad. A move to park that timed out holds park as its target while
        a joint is elsewhere; End must not turn the torque off then.
        """
        park_rad = self._limits.park_pose_rad
        tolerance_rad = self._limits.settle_joint_error_max_rad
        held_off_rad = float(np.max(np.abs(self._q_held - park_rad)))
        measured_off_rad = float(np.max(np.abs(history.last_good_q_rad - park_rad)))
        bad_joints = [JOINT_NAMES[k] for k in range(N_JOINTS) if history.bad_in_a_row[k] != 0]
        # Written so that NaN is "not at park" too.
        if held_off_rad <= tolerance_rad and measured_off_rad <= tolerance_rad and not bad_joints:
            return None
        reason = (
            f"not at the park pose: held target up to {float_text(held_off_rad)} rad and last good "
            f"angles up to {float_text(measured_off_rad)} rad from park_pose_rad, "
            f"settle_joint_error_max_rad {float_text(tolerance_rad)}"
        )
        if bad_joints:
            reason += f"; latest frame bad on {', '.join(bad_joints)}"
        return f"{reason}: MoveTo the park pose, or TorqueOff"

    def _enter_holding(self, why: str, *, alert_pending: bool = False) -> None:
        """Go to HOLDING; restart the hold watchdog (D8) and the alerted hold's notices."""
        self._set_state(SessionState.HOLDING, why, alert_pending=alert_pending)
        self._hold_since_s = self._clock()
        self._hold_alerts = 0
        self._hot_alerted = False
        self._log_alerted = False

    def _set_state(self, state: SessionState, why: str, *, alert_pending: bool = False) -> None:
        """Change the state and log it, e.g. "HOLDING -> MOVING: ..." (D10).

        An alerted hold is logged as such, "HOLDING (alert pending)", so a replay knows
        which hold cycles raised only BACKSTOP (D11). The wording is read by replay.py (09b).
        """
        old_text = self._state_text()
        self._state = state
        self._alert_pending = alert_pending
        self._log_state(f"{old_text} -> {self._state_text()}: {why}")

    def _state_text(self) -> str:
        """Return the state's name, with "(alert pending)" for an alerted hold."""
        if self._state is SessionState.HOLDING and self._alert_pending:
            return "HOLDING (alert pending)"
        return self._state.name

    def _log_state(self, message: str) -> None:
        """Log a state event at the clock's time."""
        self._run_log.log_event("state", self._clock(), message)

    def _log_request(self, message: str) -> None:
        """Log a request event at the clock's time (D10)."""
        self._run_log.log_event("request", self._clock(), message)
