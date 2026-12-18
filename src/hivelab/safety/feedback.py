"""Safety gate, second half: judge every reading of the arm before anything uses it.

Every motion command passes through ``hivelab.safety`` (AGENTS.md). ``gate.py`` checks
what the controller is about to command; this module judges what the motors report
(sub-plan 05b). ``start_feedback`` builds the first trusted history from successive
readings, the startup consensus (D9). ``check_state`` judges each later reading against
the history and returns the next one, which the caller passes back in (D3). Inc 8a
(``move_joints``) and Inc 8b (the session) call them on every cycle.

Per motor, a status frame is judged once, when its sequence number advances (D4). Its
frame time (``read_time_s - age_s``) must be later than the last good frame's (sub-plan
05c, D4); a corrupt age (NaN, inf, 0 or negative) gives no frame time, so neither that
check nor the speed is made. It is bad if a value is NaN or infinite, if its angle is more than
``feedback_jump_max_rad`` from the last good angle, or if its measured speed, that change
over the time between the two frame times, is above ``feedback_speed_max_rad_s`` (05c,
D2, D3). A bad frame is counted and none of its values is used, because they all arrive
in the same CAN frame. One bad frame is a warning; more than ``feedback_bad_in_a_row_max``
in a row is a fault. The feedback age is checked on every call (D5), the temperature
ladder and the fault flags on each motor's latest good frame (D6).

Every limit comes from the ``RobotLimits`` passed in; no limit is written here. Bounds
are inclusive: an age, a jump or a speed exactly at its limit passes, and a temperature
exactly at a level has reached it.

Errors (D7):

- ``SafetyViolation``: one per call, listing every reason, with the most severe class:
  ``BACKSTOP`` (125 °C), then ``STOP_AND_ALERT`` (a stale or corrupt age, a sequence
  going backwards, a new frame not later than the last good one, too many bad frames in
  a row, fault flags), then ``SAFE_PARK`` (90 °C). The caller keeps its own history, so
  a fault that persists raises again on the next call. From ``check_state`` it is a
  ``FeedbackFault``, which also carries each reason's class and the next history, for a
  hold that has already alerted you (08b sci-review MAJOR).
- ``ValueError`` or ``TypeError``: the call itself is malformed, a bug in the caller.

Warnings (a single bad frame, 75 °C, 90 °C while parking) are returned, one line each.
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from hivelab.arm.backend import FaultClass, JointState, checked_joint_array
from hivelab.constants import JOINT_NAMES, N_JOINTS
from hivelab.safety.gate import SafetyViolation, float_text
from hivelab.safety.limits import RobotLimits

# Fault classes, most severe first (D7): an error carries the first one present.
SEVERITY_ORDER = (FaultClass.BACKSTOP, FaultClass.STOP_AND_ALERT, FaultClass.SAFE_PARK)

_HISTORY_FLOAT_FIELDS = ("last_good_q_rad", "last_good_frame_time_s")
_HISTORY_INT_FIELDS = ("last_seq", "bad_in_a_row", "bad_total")

_Fault = tuple[FaultClass, str]


@dataclass(frozen=True, eq=False)
class FeedbackHistory:
    """What ``check_state`` remembers per motor between readings; arrays (6,), read-only.

    Start one with ``start_feedback``; each ``check_state`` call returns the next. A
    direct construction (in tests) runs the same checks. The arrays are copied in and
    stored read-only.

    Attributes
    ----------
    last_good_q_rad : np.ndarray
        Angle of each motor's last good frame, float, finite, in rad.
    last_good_frame_time_s : np.ndarray
        Host time at which that frame arrived (``read_time_s - age_s``), float, finite,
        in s. The measured speed of the next new frame is taken over the time since then.
    last_seq : np.ndarray
        Sequence number of the last frame judged, good or bad, integer >= 0.
    bad_in_a_row : np.ndarray
        Bad frames since the last good one, integer >= 0.
    bad_total : np.ndarray
        Bad frames since the history started, integer, at least ``bad_in_a_row``.

    Raises
    ------
    TypeError
        If a float field holds bool or non-numeric values, or an integer field holds
        anything but integers.
    ValueError
        If an array does not have shape (6,), a float is NaN or infinite, an integer is
        negative, or ``bad_in_a_row`` exceeds ``bad_total`` on a motor.
    """

    last_good_q_rad: np.ndarray
    last_good_frame_time_s: np.ndarray
    last_seq: np.ndarray
    bad_in_a_row: np.ndarray
    bad_total: np.ndarray

    def __post_init__(self) -> None:
        """Check every field and store read-only copies of the arrays."""
        # The dataclass is frozen, so the checked copies are stored with object.__setattr__.
        for name in _HISTORY_FLOAT_FIELDS:
            array = checked_joint_array(name, getattr(self, name), finite=True)
            array.flags.writeable = False
            object.__setattr__(self, name, array)
        for name in _HISTORY_INT_FIELDS:
            array = checked_joint_array(name, getattr(self, name), integer=True)
            if np.any(array < 0):
                raise ValueError(f"{name} must be 0 or more, got {array}")
            array.flags.writeable = False
            object.__setattr__(self, name, array)

        # Each bad frame in a row is also one of the bad frames in total.
        if np.any(self.bad_in_a_row > self.bad_total):
            raise ValueError(f"bad_in_a_row {self.bad_in_a_row} exceeds bad_total {self.bad_total}")


def _age_problem(joint: str, age_s: float, limits: RobotLimits) -> str | None:
    """Return why one motor's feedback age fails (D5), or None if 0 < age <= the limit."""
    # NaN fails every comparison, so "not age_s > 0" catches NaN as well as 0 and below;
    # the contract never reports an age of 0. inf, a motor that never reported, is stale.
    if not age_s > 0:
        return f"{joint} feedback age {float_text(age_s)} s is not positive (corrupt)"
    if age_s > limits.feedback_age_max_s:
        return (
            f"{joint} feedback age {float_text(age_s)} s is above "
            f"feedback_age_max_s {float_text(limits.feedback_age_max_s)} (stale)"
        )
    return None


def _non_finite_values(state: JointState, k: int) -> list[str]:
    """List the values of motor k's frame that are NaN or infinite."""
    values = {
        "q_rad": (state.q_rad[k], "rad"),
        "torque_nm": (state.torque_nm[k], "N*m"),
        "temp_c": (state.temp_c[k], "degC"),
    }
    problems = []
    for name, (value, unit) in values.items():
        if not math.isfinite(value):
            problems.append(f"{name} {float_text(value)} {unit} is not finite")
    return problems


def _judge_levels(
    joint: str, temp_c: float, fault_flags: int, limits: RobotLimits, *, parking: bool
) -> tuple[list[_Fault], list[str]]:
    """Judge the temperature ladder and fault flags of one good frame (D6, D8)."""
    faults: list[_Fault] = []
    warnings: list[str] = []
    at_or_above = f"{joint} temperature {float_text(temp_c)} degC is at or above"

    # A good frame has a finite temperature when it is first judged, but a repeated
    # frame is judged again from the new reading: NaN would pass every level silently.
    if not math.isfinite(temp_c):
        reason = f"{joint} temp_c {float_text(temp_c)} degC is not finite"
        faults.append((FaultClass.STOP_AND_ALERT, reason))
    # A level is reached at its value: 90.0 degC is "at 90 degC" (section 6, H1).
    elif temp_c >= limits.motor_temperature_final_c:
        final_c = limits.motor_temperature_final_c
        reason = f"{at_or_above} motor_temperature_final_c {float_text(final_c)}"
        faults.append((FaultClass.BACKSTOP, reason))
    elif temp_c >= limits.motor_temperature_park_and_cool_c:
        park_c = limits.motor_temperature_park_and_cool_c
        reason = f"{at_or_above} motor_temperature_park_and_cool_c {float_text(park_c)}"
        # The safe-park move runs while a motor is this hot, so there it is a warning.
        if parking:
            warnings.append(f"{reason} (parking)")
        else:
            faults.append((FaultClass.SAFE_PARK, reason))
    elif temp_c >= limits.motor_temperature_warn_c:
        warnings.append(
            f"{at_or_above} motor_temperature_warn_c {float_text(limits.motor_temperature_warn_c)}"
        )

    if fault_flags != 0:
        reason = f"{joint} fault_flags {fault_flags} (0x{fault_flags:x}) is not 0"
        faults.append((FaultClass.STOP_AND_ALERT, reason))
    return faults, warnings


def _most_severe(faults: list[_Fault]) -> FaultClass:
    """Return the most severe class among the faults (D7)."""
    classes = {fault_class for fault_class, _ in faults}
    for fault_class in SEVERITY_ORDER:
        if fault_class in classes:
            return fault_class
    raise ValueError(f"no feedback fault class in {faults!r}")


class FeedbackFault(SafetyViolation):
    """A reading broke a feedback check (``check_state``).

    Attributes
    ----------
    reasons : tuple of str
        One line per broken check.
    fault_class : FaultClass
        The most severe class among them (D7).
    faults : tuple of (FaultClass, str)
        Each reason with its own class, in the order of ``reasons``.
    history : FeedbackHistory
        The next history as if the reading had passed: good frames taken in, bad ones
        counted. Only a hold that has already alerted you uses it, to keep judging the
        frames that follow against the latest good ones (08b sci-review MAJOR); a frozen
        history would make a slowly drifting joint's every frame bad, and hide its
        temperature. Every other caller keeps its own history, as before.
    warnings : tuple of str
        The warnings the same reading also had, which a raising call does not return
        (05b D7a). Only the replay (sub-plan 09b, D3) reads them.
    """

    def __init__(
        self, faults: list[_Fault], *, history: FeedbackHistory, warnings: tuple[str, ...]
    ) -> None:
        super().__init__([reason for _, reason in faults], _most_severe(faults))
        self.faults = tuple(faults)
        self.history = history
        self.warnings = tuple(warnings)


def _raise_if_faults(faults: list[_Fault]) -> None:
    """Raise one SafetyViolation listing every fault, with the most severe class (D7)."""
    if faults:
        raise SafetyViolation([reason for _, reason in faults], _most_severe(faults))


def _check_limits(limits: RobotLimits) -> None:
    """Raise TypeError unless limits is a RobotLimits."""
    if not isinstance(limits, RobotLimits):
        raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")


def check_state(
    state: JointState,
    history: FeedbackHistory,
    limits: RobotLimits,
    *,
    parking: bool = False,
) -> tuple[FeedbackHistory, tuple[str, ...]]:
    """Judge one reading of the arm; return the next history and the warnings.

    Per motor: the feedback age, on every call (D5); a new frame, once, for NaN or inf
    values, for a jump beyond ``feedback_jump_max_rad`` from the last good angle (D4),
    and for a measured speed above ``feedback_speed_max_rad_s``: the jump divided by the
    time between the two frame times (05c D2); the temperature ladder and the fault flags
    of the latest good frame (D6). A frame whose sequence number has not advanced is not
    judged or counted again; one whose number went backwards, or a new one whose frame
    time is not later than the last good frame's (05c D4), is a fault.

    Parameters
    ----------
    state : JointState
        The reading to judge, from ``ArmBackend.read_state``.
    history : FeedbackHistory
        From ``start_feedback`` or the previous call; never changed.
    limits : RobotLimits
        The limits to judge against, from ``load_limits``.
    parking : bool, default False
        True only during the safe-park move (D8): 90 °C is then a warning, while 125 °C
        and every feedback fault still raise.

    Returns
    -------
    history : FeedbackHistory
        The next history, to pass to the next call. Its ``last_good_q_rad`` is the
        measured pose to use: the values of a bad frame in ``state`` must not be used.
    warnings : tuple of str
        One line per warning: a single bad frame, 75 °C, or 90 °C while parking.

    Raises
    ------
    FeedbackFault
        A ``SafetyViolation`` listing every reason, with the most severe class (D7).
        Keep the history you passed in; the one the error carries is for a hold that has
        already alerted you (see ``FeedbackFault``).
    TypeError
        If ``state``, ``history``, ``limits`` or ``parking`` has the wrong type.
    """
    if not isinstance(state, JointState):
        raise TypeError(f"state must be a JointState, got {type(state).__name__}")
    if not isinstance(history, FeedbackHistory):
        raise TypeError(f"history must be a FeedbackHistory, got {type(history).__name__}")
    _check_limits(limits)
    if not isinstance(parking, bool):
        raise TypeError(f"parking must be a bool, got {parking!r}")

    # Writable copies: the history passed in is never changed.
    last_good_q = history.last_good_q_rad.copy()
    last_good_time = history.last_good_frame_time_s.copy()
    last_seq = history.last_seq.copy()
    bad_in_a_row = history.bad_in_a_row.copy()
    bad_total = history.bad_total.copy()
    faults: list[_Fault] = []
    warnings: list[str] = []

    for k in range(N_JOINTS):
        joint = JOINT_NAMES[k]
        age_s = float(state.age_s[k])
        age_problem = _age_problem(joint, age_s, limits)
        if age_problem is not None:
            faults.append((FaultClass.STOP_AND_ALERT, age_problem))

        seq = int(state.seq[k])
        temp_c, fault_flags = float(state.temp_c[k]), int(state.fault_flags[k])
        if seq < last_seq[k]:
            reason = f"{joint} sequence number {seq} went backwards from {int(last_seq[k])}"
            faults.append((FaultClass.STOP_AND_ALERT, reason))
            continue

        if seq == last_seq[k]:
            # No new frame: nothing is judged or counted again. If that frame was good,
            # its levels still count, so a hot motor raises on every call (D6).
            if bad_in_a_row[k] == 0:
                level_faults, level_warnings = _judge_levels(
                    joint, temp_c, fault_flags, limits, parking=parking
                )
                faults += level_faults
                warnings += level_warnings
            continue

        # A new frame must have arrived after the last good one: frames are numbered in
        # the order they arrive, so a newer frame with an earlier or equal frame time means
        # the backend or its clock is broken, as when the number goes backwards (05c D4).
        # It is not judged further, so the speed below never divides by a zero or negative
        # interval. The frame time is known only from a finite, positive age. Any other
        # age (NaN, inf, 0 or negative) is already a fault above, and its frame time would
        # be meaningless: an age of -0.5 s puts the frame in the future. Neither this check
        # nor the speed uses it, so a corrupt age adds no second reason built on it.
        frame_time = float(state.read_time_s) - age_s
        frame_time_known = math.isfinite(age_s) and age_s > 0
        good_time = float(last_good_time[k])
        if frame_time_known and not frame_time > good_time:
            reason = (
                f"{joint} frame {seq} has frame time {float_text(frame_time)} s, not later than "
                f"the last good frame's {float_text(good_time)} s"
            )
            faults.append((FaultClass.STOP_AND_ALERT, reason))
            continue

        # A new frame, judged once and as a whole. The jump is measured from the last
        # good angle, never from a bad one, and the threshold does not grow when frames
        # are skipped (foundation.md section 6).
        last_seq[k] = seq
        problems = _non_finite_values(state, k)
        # Python floats, so an extreme reading overflows to inf without a NumPy warning.
        q = float(state.q_rad[k])
        jump = abs(q - float(last_good_q[k]))
        if math.isfinite(q) and jump > limits.feedback_jump_max_rad:
            problems.append(
                f"q_rad {float_text(q)} rad is {float_text(jump)} rad from the last good "
                f"{float_text(last_good_q[k])} rad, above feedback_jump_max_rad "
                f"{float_text(limits.feedback_jump_max_rad)}"
            )
        # Measured speed over the true time since the last good frame (05c D2): a skipped
        # or bad frame widens the interval instead of inflating the speed. For example,
        # after one lost reply, the change over 40 ms is divided by 40 ms, not 20 ms.
        if math.isfinite(q) and frame_time_known:
            interval = frame_time - good_time
            speed = jump / interval
            if speed > limits.feedback_speed_max_rad_s:
                problems.append(
                    f"q_rad {float_text(q)} rad moved {float_text(jump)} rad "
                    f"in {float_text(interval)} s "
                    f"since the last good frame: {float_text(speed)} rad/s, above "
                    f"feedback_speed_max_rad_s {float_text(limits.feedback_speed_max_rad_s)}"
                )

        if problems:
            bad_in_a_row[k] += 1
            bad_total[k] += 1
            in_a_row, allowed = int(bad_in_a_row[k]), limits.feedback_bad_in_a_row_max
            why = "; ".join(problems)
            if in_a_row > allowed:
                reason = (
                    f"{joint} frame {seq} is bad ({why}): {in_a_row} bad frame(s) in a row, "
                    f"above feedback_bad_in_a_row_max {allowed}"
                )
                faults.append((FaultClass.STOP_AND_ALERT, reason))
            else:
                warnings.append(
                    f"{joint} frame {seq} is bad and not used ({why}): {in_a_row} in a row, "
                    f"feedback_bad_in_a_row_max {allowed}"
                )
            continue

        # Without a valid age the frame time is unknown, so the frame cannot become the
        # last good one. The age is then a fault above and this call raises anyway; only
        # the history a FeedbackFault carries to an alerted hold depends on it. The
        # frame's temperature is judged below either way.
        if frame_time_known:
            last_good_q[k] = q
            last_good_time[k] = frame_time
            bad_in_a_row[k] = 0
        level_faults, level_warnings = _judge_levels(
            joint, temp_c, fault_flags, limits, parking=parking
        )
        faults += level_faults
        warnings += level_warnings

    next_history = FeedbackHistory(
        last_good_q_rad=last_good_q,
        last_good_frame_time_s=last_good_time,
        last_seq=last_seq,
        bad_in_a_row=bad_in_a_row,
        bad_total=bad_total,
    )
    if faults:
        raise FeedbackFault(faults, history=next_history, warnings=tuple(warnings))
    return next_history, tuple(warnings)


def start_feedback(
    readings: Sequence[JointState], limits: RobotLimits
) -> tuple[FeedbackHistory, tuple[str, ...]]:
    """Build the first trusted history from successive readings: the startup consensus.

    The only way to start a history (D9), so a single bad reading cannot become the first
    target. Per motor, the readings must hold at least ``feedback_startup_readings_min``
    frames with distinct sequence numbers (a frame read twice counts once; a negative
    number, from a motor that has not reported, is no frame and a fault), in an order
    that never goes backwards. Every reading must pass the checks of ``check_state``:
    a fresh age, finite values, no temperature fault and no fault flags; no bad frame is
    allowed at all. The angles must span at most ``feedback_jump_max_rad`` (max − min,
    inclusive). The history starts from the latest reading, with no bad frames counted.

    Parameters
    ----------
    readings : sequence of JointState
        Successive ``ArmBackend.read_state`` results, oldest first, collected by the
        caller with torque off.
    limits : RobotLimits
        The limits to judge against, from ``load_limits``.

    Returns
    -------
    history : FeedbackHistory
        The first history, to pass to ``check_state``.
    warnings : tuple of str
        The latest reading's warnings (75 °C), once per motor.

    Raises
    ------
    SafetyViolation
        Listing every reason: ``BACKSTOP`` at 125 °C, then ``STOP_AND_ALERT``, then
        ``SAFE_PARK`` at 90 °C, as in ``check_state``.
    TypeError
        If ``readings`` is not a sequence of ``JointState`` (a str or bytes is refused),
        or ``limits`` is not a ``RobotLimits``.
    ValueError
        If ``readings`` is empty.
    """
    # A str is a Sequence too, of one-letter strings, so it is refused by name.
    if isinstance(readings, str | bytes) or not isinstance(readings, Sequence):
        raise TypeError(f"readings must be a sequence of JointState, got {type(readings).__name__}")
    for reading in readings:
        if not isinstance(reading, JointState):
            raise TypeError(f"each reading must be a JointState, got {type(reading).__name__}")
    _check_limits(limits)
    if len(readings) == 0:
        raise ValueError("readings must hold at least one reading")

    faults: list[_Fault] = []
    warnings: list[str] = []
    for k in range(N_JOINTS):
        joint = JOINT_NAMES[k]
        angles_rad = []
        n_distinct = 0
        previous_seq = None
        for n, reading in enumerate(readings, start=1):
            where = f"reading {n} of {len(readings)}"
            age_problem = _age_problem(joint, float(reading.age_s[k]), limits)
            if age_problem is not None:
                faults.append((FaultClass.STOP_AND_ALERT, f"{where}: {age_problem}"))

            # A negative number is no frame: -1 marks a motor that has not reported yet
            # (ArmBackend.read_state), so it must not count towards the consensus.
            seq = int(reading.seq[k])
            if seq < 0:
                reason = f"{where}: {joint} sequence number {seq} is negative: no frame received"
                faults.append((FaultClass.STOP_AND_ALERT, reason))
                continue

            # Sequence numbers may repeat (the same frame read twice) but never go down.
            if previous_seq is not None and seq < previous_seq:
                reason = (
                    f"{where}: {joint} sequence number {seq} went backwards from {previous_seq}"
                )
                faults.append((FaultClass.STOP_AND_ALERT, reason))
                continue
            if seq != previous_seq:
                n_distinct += 1
                previous_seq = seq

            # Every reading is judged, repeats included: under the contract a repeat
            # holds the same values, and if it does not, it must not slip through.
            problems = _non_finite_values(reading, k)
            if problems:
                why = "; ".join(problems)
                reason = f"{where}: {joint} frame {seq} is bad ({why}); none is allowed at startup"
                faults.append((FaultClass.STOP_AND_ALERT, reason))
                continue
            angles_rad.append(float(reading.q_rad[k]))
            level_faults, level_warnings = _judge_levels(
                joint, float(reading.temp_c[k]), int(reading.fault_flags[k]), limits, parking=False
            )
            faults += [(fault_class, f"{where}: {reason}") for fault_class, reason in level_faults]
            # Warnings describe the arm now, so only the latest reading's are kept.
            if n == len(readings):
                warnings += level_warnings

        needed = limits.feedback_startup_readings_min
        if n_distinct < needed:
            reason = (
                f"{joint} sent {n_distinct} distinct frame(s), fewer than "
                f"feedback_startup_readings_min {needed}"
            )
            faults.append((FaultClass.STOP_AND_ALERT, reason))
        if angles_rad:
            span = max(angles_rad) - min(angles_rad)
            jump_max = limits.feedback_jump_max_rad
            if span > jump_max:
                reason = (
                    f"{joint} startup angles span {float_text(span)} rad, above "
                    f"feedback_jump_max_rad {float_text(jump_max)}"
                )
                faults.append((FaultClass.STOP_AND_ALERT, reason))

    _raise_if_faults(faults)
    latest = readings[-1]
    history = FeedbackHistory(
        last_good_q_rad=latest.q_rad,
        last_good_frame_time_s=latest.read_time_s - latest.age_s,
        last_seq=latest.seq,
        bad_in_a_row=np.zeros(N_JOINTS, dtype=np.int64),
        bad_total=np.zeros(N_JOINTS, dtype=np.int64),
    )
    return history, tuple(warnings)
