"""Unit, boundary, invariant, and SimArm tests for ``hivelab.safety.feedback``."""

import dataclasses
import math
import warnings

import numpy as np
import pytest

from hivelab.arm.backend import FaultClass, JointState
from hivelab.arm.sim import ManualClock, SimArm
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import gravity_torque_nm
from hivelab.safety.feedback import FeedbackFault, FeedbackHistory, check_state, start_feedback
from hivelab.safety.gate import SafetyViolation
from hivelab.safety.limits import RobotLimits, load_limits

# Known-answer hardware incident stimulus from 2026-12-11 (foundation.md section 6,
# source of the feedback,jump_max row in robot_limits.csv).
_J5_INCIDENT_JUMP_RAD = 0.0425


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
    """Build a clean JointState with optional per-field overrides."""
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
        seq=np.full(N_JOINTS, 10, dtype=np.int64) if seq is None else np.asarray(seq, dtype=int),
        fault_flags=(
            np.zeros(N_JOINTS, dtype=np.int64)
            if fault_flags is None
            else np.asarray(fault_flags, dtype=int)
        ),
        read_time_s=read_time_s,
    )


def _make_history(
    *,
    last_good_q_rad: np.ndarray | list[float] | None = None,
    last_good_frame_time_s: np.ndarray | list[float] | None = None,
    last_seq: np.ndarray | list[int] | None = None,
    bad_in_a_row: np.ndarray | list[int] | None = None,
    bad_total: np.ndarray | list[int] | None = None,
) -> FeedbackHistory:
    """Build a clean FeedbackHistory at seq=10, q=0 rad unless overridden."""
    return FeedbackHistory(
        last_good_q_rad=(
            np.zeros(N_JOINTS, dtype=float)
            if last_good_q_rad is None
            else np.asarray(last_good_q_rad, dtype=float)
        ),
        last_good_frame_time_s=(
            np.full(N_JOINTS, 0.99, dtype=float)
            if last_good_frame_time_s is None
            else np.asarray(last_good_frame_time_s, dtype=float)
        ),
        last_seq=(
            np.full(N_JOINTS, 10, dtype=np.int64)
            if last_seq is None
            else np.asarray(last_seq, dtype=int)
        ),
        bad_in_a_row=(
            np.zeros(N_JOINTS, dtype=np.int64)
            if bad_in_a_row is None
            else np.asarray(bad_in_a_row, dtype=int)
        ),
        bad_total=(
            np.zeros(N_JOINTS, dtype=np.int64)
            if bad_total is None
            else np.asarray(bad_total, dtype=int)
        ),
    )


def _make_sim_arm() -> tuple[SimArm, ManualClock]:
    """Create SimArm and offset ManualClock half a frame period off the grid (step 07 MINOR 3)."""
    clock = ManualClock(0.0)
    arm = SimArm(clock=clock)
    clock.advance(0.5 * CONTROL_PERIOD_S)
    return arm, clock


def _startup_sim_arm(
    arm: SimArm, clock: ManualClock, limits: RobotLimits
) -> tuple[FeedbackHistory, tuple[str, ...]]:
    """Collect startup readings on SimArm and run start_feedback."""
    readings = [arm.read_state()]
    for _ in range(limits.feedback_startup_readings_min - 1):
        clock.advance(CONTROL_PERIOD_S)
        readings.append(arm.read_state())
    return start_feedback(readings, limits)


# --- 1. Jump and plausibility checks (D4) -------------------------------------


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_jump_exact_limit_passes_and_nextafter_above_is_bad(sign: float) -> None:
    """From 0.0 rad (exact subtraction), +-jump_max passes and one ULP above is bad."""
    limits = load_limits()
    # The new frame (frame time 1.01 s) comes 1/16 s after the last good one, so even
    # one ULP above jump_max is a speed below feedback_speed_max_rad_s: only the jump
    # check decides here (step 05c). Over 20 ms the speed watch would flag it.
    frame_interval_s = 1 / 16
    jump_above = math.nextafter(limits.feedback_jump_max_rad, math.inf)
    assert jump_above / frame_interval_s <= limits.feedback_speed_max_rad_s
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, 1.01 - frame_interval_s))
    exact_jump = sign * limits.feedback_jump_max_rad

    # Exact bound must pass with zero warnings and update last_good_q_rad.
    q_exact = np.zeros(N_JOINTS, dtype=float)
    q_exact[4] = exact_jump
    state_exact = _make_state(q_rad=q_exact, seq=np.full(N_JOINTS, 11), read_time_s=1.02)
    next_hist, warnings = check_state(state_exact, history, limits)
    assert warnings == ()
    assert next_hist.last_good_q_rad[4] == exact_jump
    assert next_hist.last_good_frame_time_s[4] == pytest.approx(1.01)
    assert next_hist.bad_in_a_row[4] == 0
    assert next_hist.bad_total[4] == 0

    # One representable float step above jump_max is counted as a bad frame.
    q_above = np.zeros(N_JOINTS, dtype=float)
    q_above[4] = sign * math.nextafter(limits.feedback_jump_max_rad, math.inf)
    state_above = _make_state(q_rad=q_above, seq=np.full(N_JOINTS, 11), read_time_s=1.02)
    bad_hist, bad_warnings = check_state(state_above, history, limits)
    assert len(bad_warnings) == 1
    assert "joint5" in bad_warnings[0]
    assert "feedback_jump_max_rad" in bad_warnings[0]
    assert bad_hist.last_good_q_rad[4] == 0.0
    assert bad_hist.bad_in_a_row[4] == 1
    assert bad_hist.bad_total[4] == 1


@pytest.mark.parametrize(
    ("start_q", "end_q"),
    [
        (0.0, _J5_INCIDENT_JUMP_RAD),
        (0.0, -_J5_INCIDENT_JUMP_RAD),
        (_J5_INCIDENT_JUMP_RAD, 1.7e-18),
    ],
)
def test_j5_incident_jump_is_bad_in_both_directions(start_q: float, end_q: float) -> None:
    """The 2026-12-11 J5 0.0425 rad incident is caught as a bad frame in either direction."""
    limits = load_limits()
    q0 = np.zeros(N_JOINTS, dtype=float)
    q0[4] = start_q
    history = _make_history(last_good_q_rad=q0)

    q1 = np.zeros(N_JOINTS, dtype=float)
    q1[4] = end_q
    state = _make_state(q_rad=q1, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    next_hist, warnings = check_state(state, history, limits)
    assert len(warnings) == 1
    assert "joint5" in warnings[0]
    assert "feedback_jump_max_rad" in warnings[0]
    assert next_hist.bad_in_a_row[4] == 1
    assert next_hist.bad_total[4] == 1
    assert next_hist.last_good_q_rad[4] == start_q


def test_skipped_frames_do_not_widen_jump_threshold() -> None:
    """Advancing seq by several frames still enforces the single-frame jump limit."""
    limits = load_limits()
    history = _make_history(last_seq=np.full(N_JOINTS, 10))
    q_above = np.zeros(N_JOINTS, dtype=float)
    q_above[1] = math.nextafter(limits.feedback_jump_max_rad, math.inf)
    state = _make_state(q_rad=q_above, seq=np.full(N_JOINTS, 15), read_time_s=1.08)

    next_hist, warnings = check_state(state, history, limits)
    assert len(warnings) == 1
    assert "joint2" in warnings[0]
    assert "feedback_jump_max_rad" in warnings[0]
    assert next_hist.bad_in_a_row[1] == 1
    assert next_hist.last_seq[1] == 15


@pytest.mark.parametrize("field_name", ["q_rad", "torque_nm", "temp_c"])
@pytest.mark.parametrize("bad_value", [math.nan, math.inf, -math.inf])
def test_non_finite_value_in_new_frame_is_bad(field_name: str, bad_value: float) -> None:
    """NaN or infinite angle, torque, or temperature marks a new frame bad."""
    limits = load_limits()
    history = _make_history()

    overrides: dict[str, np.ndarray] = {
        "q_rad": np.zeros(N_JOINTS, dtype=float),
        "torque_nm": np.zeros(N_JOINTS, dtype=float),
        "temp_c": np.full(N_JOINTS, 30.0, dtype=float),
    }
    overrides[field_name][2] = bad_value
    state = _make_state(**overrides, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    next_hist, warnings = check_state(state, history, limits)
    assert len(warnings) == 1
    assert "joint3" in warnings[0]
    assert field_name in warnings[0]
    assert next_hist.bad_in_a_row[2] == 1
    assert next_hist.bad_total[2] == 1


# --- 2. One bad frame, whole-frame discard, recovery, and two in a row (D4) ---


def test_single_bad_frame_discards_whole_frame_including_temp_and_flags() -> None:
    """A bad frame's 125 degC and nonzero fault flags are ignored, even if re-read."""
    limits = load_limits()
    history = _make_history()

    # Frame 11 has a bad J5 jump plus lethal temp and fault flags in the same CAN frame.
    q_bad = np.zeros(N_JOINTS, dtype=float)
    q_bad[4] = _J5_INCIDENT_JUMP_RAD
    temp_hot = np.full(N_JOINTS, 30.0, dtype=float)
    temp_hot[4] = limits.motor_temperature_final_c
    flags_bad = np.zeros(N_JOINTS, dtype=int)
    flags_bad[4] = 3

    bad_state = _make_state(
        q_rad=q_bad,
        temp_c=temp_hot,
        fault_flags=flags_bad,
        seq=np.full(N_JOINTS, 11),
        read_time_s=1.02,
    )
    hist1, warnings1 = check_state(bad_state, history, limits)
    assert len(warnings1) == 1
    assert "joint5" in warnings1[0]
    assert "feedback_jump_max_rad" in warnings1[0]
    assert hist1.bad_in_a_row[4] == 1
    assert hist1.bad_total[4] == 1
    assert hist1.last_good_q_rad[4] == 0.0
    assert hist1.last_good_frame_time_s[4] == history.last_good_frame_time_s[4]

    # Re-reading the exact same bad frame (seq unchanged) must still ignore its temp and flags.
    reread_bad = _make_state(
        q_rad=q_bad,
        temp_c=temp_hot,
        fault_flags=flags_bad,
        age_s=np.full(N_JOINTS, 0.02, dtype=float),
        seq=np.full(N_JOINTS, 11),
        read_time_s=1.03,
    )
    hist2, warnings2 = check_state(reread_bad, hist1, limits)
    assert warnings2 == ()
    assert hist2.bad_in_a_row[4] == 1
    assert hist2.bad_total[4] == 1

    # Once a good frame arrives carrying that same 125 degC and flags, BACKSTOP fires with both.
    good_but_lethal = _make_state(
        q_rad=np.zeros(N_JOINTS, dtype=float),
        temp_c=temp_hot,
        fault_flags=flags_bad,
        seq=np.full(N_JOINTS, 12),
        read_time_s=1.04,
    )
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(good_but_lethal, hist2, limits)
    assert exc_info.value.fault_class is FaultClass.BACKSTOP
    assert any("motor_temperature_final_c" in r for r in exc_info.value.reasons)
    assert any("fault_flags" in r for r in exc_info.value.reasons)


def test_next_good_frame_resets_bad_in_a_row_and_keeps_bad_total() -> None:
    """A clean frame after one bad frame resets bad_in_a_row to 0 while keeping bad_total."""
    limits = load_limits()
    history = _make_history()

    q_bad = np.zeros(N_JOINTS, dtype=float)
    q_bad[4] = _J5_INCIDENT_JUMP_RAD
    hist1, warnings1 = check_state(
        _make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 11), read_time_s=1.02),
        history,
        limits,
    )
    assert len(warnings1) == 1
    assert hist1.bad_in_a_row[4] == 1
    assert hist1.bad_total[4] == 1

    # Next frame returns near last_good_q_rad (0.0), resetting bad_in_a_row.
    q_clean = np.zeros(N_JOINTS, dtype=float)
    q_clean[4] = 0.005
    hist2, warnings2 = check_state(
        _make_state(q_rad=q_clean, seq=np.full(N_JOINTS, 12), read_time_s=1.04),
        hist1,
        limits,
    )
    assert warnings2 == ()
    assert hist2.bad_in_a_row[4] == 0
    assert hist2.bad_total[4] == 1
    assert hist2.last_good_q_rad[4] == 0.005


def test_two_bad_frames_in_a_row_on_one_motor_raises_stop_and_alert() -> None:
    """Two consecutive bad frames on one motor exceed bad_in_a_row_max=1 and raise."""
    limits = load_limits()
    history = _make_history()

    q_bad = np.zeros(N_JOINTS, dtype=float)
    q_bad[4] = _J5_INCIDENT_JUMP_RAD
    hist1, warnings1 = check_state(
        _make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 11), read_time_s=1.02),
        history,
        limits,
    )
    assert len(warnings1) == 1

    # Staying at the jumped angle is still > jump_max from last_good_q_rad (0.0).
    state2 = _make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 12), read_time_s=1.04)
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state2, hist1, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any(
        "joint5" in r and "feedback_bad_in_a_row_max" in r for r in exc_info.value.reasons
    ), exc_info.value.reasons


def test_one_bad_frame_each_on_two_different_motors_does_not_raise() -> None:
    """Bad-frame streaks are tracked per motor, not summed across joints."""
    limits = load_limits()
    history = _make_history()

    q_bad_j2 = np.zeros(N_JOINTS, dtype=float)
    q_bad_j2[1] = _J5_INCIDENT_JUMP_RAD
    hist1, warnings1 = check_state(
        _make_state(q_rad=q_bad_j2, seq=np.full(N_JOINTS, 11), read_time_s=1.02),
        history,
        limits,
    )
    assert len(warnings1) == 1
    assert hist1.bad_in_a_row[1] == 1

    q_bad_j5 = np.zeros(N_JOINTS, dtype=float)
    q_bad_j5[4] = _J5_INCIDENT_JUMP_RAD
    hist2, warnings2 = check_state(
        _make_state(q_rad=q_bad_j5, seq=np.full(N_JOINTS, 12), read_time_s=1.04),
        hist1,
        limits,
    )
    assert len(warnings2) == 1
    assert "joint5" in warnings2[0]
    assert hist2.bad_in_a_row[1] == 0
    assert hist2.bad_in_a_row[4] == 1
    assert hist2.bad_total[1] == 1
    assert hist2.bad_total[4] == 1


def test_bad_in_a_row_max_zero_raises_on_first_bad_frame() -> None:
    """With feedback_bad_in_a_row_max=0, the very first bad frame raises STOP_AND_ALERT."""
    strict_limits = dataclasses.replace(load_limits(), feedback_bad_in_a_row_max=0)
    history = _make_history()

    q_bad = np.zeros(N_JOINTS, dtype=float)
    q_bad[0] = _J5_INCIDENT_JUMP_RAD
    state = _make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, strict_limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint1" in r and "feedback_bad_in_a_row_max" in r for r in exc_info.value.reasons)


# --- 3. Sequence number checks (D4) -------------------------------------------


def test_repeated_seq_is_not_judged_or_counted_again() -> None:
    """An unchanged sequence number does not re-check jump or increment bad counts."""
    limits = load_limits()
    history = _make_history(last_seq=np.full(N_JOINTS, 10))
    # Even if q_rad differs synthetically beyond jump_max, seq == last_seq is not judged again.
    q_far = np.zeros(N_JOINTS, dtype=float)
    q_far[4] = _J5_INCIDENT_JUMP_RAD
    state = _make_state(
        q_rad=q_far,
        age_s=np.full(N_JOINTS, 0.02, dtype=float),
        seq=np.full(N_JOINTS, 10),
        read_time_s=1.01,
    )
    next_hist, state_warnings = check_state(state, history, limits)
    assert state_warnings == ()
    np.testing.assert_array_equal(next_hist.last_seq, history.last_seq)
    np.testing.assert_array_equal(next_hist.bad_in_a_row, history.bad_in_a_row)
    np.testing.assert_array_equal(next_hist.bad_total, history.bad_total)


def test_extreme_finite_jump_emits_no_numpy_warning() -> None:
    """Extreme finite angles (-1e308 to 1e308 rad) warn as a bad frame with zero Python warnings."""
    limits = load_limits()
    history = _make_history(last_good_q_rad=np.full(N_JOINTS, -1e308, dtype=float))
    state = _make_state(
        q_rad=np.full(N_JOINTS, 1e308, dtype=float),
        seq=np.full(N_JOINTS, 11),
        read_time_s=1.02,
    )
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        next_hist, state_warnings = check_state(state, history, limits)

    assert len(state_warnings) == N_JOINTS
    assert all("feedback_jump_max_rad" in w for w in state_warnings)
    np.testing.assert_array_equal(next_hist.bad_in_a_row, np.ones(N_JOINTS, dtype=int))
    np.testing.assert_array_equal(next_hist.bad_total, np.ones(N_JOINTS, dtype=int))


# --- 3b. Measured-speed watch (sub-plan 05c, D2-D5) ---------------------------


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_speed_exact_limit_passes_and_nextafter_above_is_bad(sign: float) -> None:
    """At exact 1/32 s frame-time interval, +-speed_max*dt passes and one ULP above warns."""
    limits = load_limits()
    dt = 1.0 / 32.0
    max_step = limits.feedback_speed_max_rad_s * dt
    # Ensure only the speed watch decides here, not the jump check.
    assert math.nextafter(max_step, math.inf) <= limits.feedback_jump_max_rad

    t_prev = 1.0
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, t_prev))

    q_exact = np.zeros(N_JOINTS, dtype=float)
    q_exact[4] = sign * max_step
    exact_state = _make_state(
        q_rad=q_exact,
        age_s=np.full(N_JOINTS, 0.01),
        seq=np.full(N_JOINTS, 11),
        read_time_s=t_prev + dt + 0.01,
    )
    next_hist, state_warnings = check_state(exact_state, history, limits)
    assert state_warnings == ()
    assert next_hist.last_good_q_rad[4] == sign * max_step
    assert next_hist.last_good_frame_time_s[4] == pytest.approx(t_prev + dt)
    assert next_hist.bad_total[4] == 0

    q_above = np.zeros(N_JOINTS, dtype=float)
    q_above[4] = sign * math.nextafter(max_step, math.inf)
    above_state = _make_state(
        q_rad=q_above,
        age_s=np.full(N_JOINTS, 0.01),
        seq=np.full(N_JOINTS, 11),
        read_time_s=t_prev + dt + 0.01,
    )
    bad_hist, bad_warnings = check_state(above_state, history, limits)
    assert len(bad_warnings) == 1
    assert "joint5" in bad_warnings[0]
    assert "feedback_speed_max_rad_s" in bad_warnings[0]
    assert "since the last good frame" in bad_warnings[0]
    assert "feedback_jump_max_rad" not in bad_warnings[0]
    assert bad_hist.bad_in_a_row[4] == 1
    assert bad_hist.bad_total[4] == 1
    assert bad_hist.last_good_q_rad[4] == 0.0
    assert bad_hist.last_good_frame_time_s[4] == t_prev


def test_two_overspeed_frames_in_a_row_raise_and_clean_recovery_warns_only() -> None:
    """Two consecutive overspeed frames raise STOP_AND_ALERT; recovery within speed_max resets."""
    limits = load_limits()
    dt = 1.0 / 32.0
    t_prev = 1.0
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, t_prev))
    step_over = math.nextafter(limits.feedback_speed_max_rad_s * dt, math.inf)
    assert step_over <= limits.feedback_jump_max_rad

    # Frame 11: first overspeed -> warning only.
    q1 = np.zeros(N_JOINTS, dtype=float)
    q1[2] = step_over
    hist1, w1 = check_state(
        _make_state(
            q_rad=q1,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 11),
            read_time_s=t_prev + dt + 0.01,
        ),
        history,
        limits,
    )
    assert len(w1) == 1
    assert "feedback_speed_max_rad_s" in w1[0]

    # Frame 12 continuing fast (3 * dt * speed_max from 0.0 over 2 * dt = 1.5x limit) raises.
    q2_fast = np.zeros(N_JOINTS, dtype=float)
    q2_fast[2] = 3.0 * limits.feedback_speed_max_rad_s * dt
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(
            _make_state(
                q_rad=q2_fast,
                age_s=np.full(N_JOINTS, 0.01),
                seq=np.full(N_JOINTS, 12),
                read_time_s=t_prev + 2.0 * dt + 0.01,
            ),
            hist1,
            limits,
        )
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any(
        "joint3" in r and "feedback_bad_in_a_row_max" in r for r in exc_info.value.reasons
    ), exc_info.value.reasons

    # Instead, a clean frame within speed_max * (2 * dt) of the last good angle resets streak.
    q2_recover = np.zeros(N_JOINTS, dtype=float)
    q2_recover[2] = 0.5 * limits.feedback_speed_max_rad_s * dt
    hist_ok, w_ok = check_state(
        _make_state(
            q_rad=q2_recover,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 12),
            read_time_s=t_prev + 2.0 * dt + 0.01,
        ),
        hist1,
        limits,
    )
    assert w_ok == ()
    assert hist_ok.bad_in_a_row[2] == 0
    assert hist_ok.bad_total[2] == 1
    assert hist_ok.last_good_q_rad[2] == q2_recover[2]


def test_speed_uses_true_interval_across_skipped_and_bad_frames() -> None:
    """Skipped or bad frames widen the denominator to the last good frame time (05c D2)."""
    limits = load_limits()
    dt = 1.0 / 32.0
    t_prev = 1.0
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, t_prev))

    # 1.5 * speed_max * dt is within jump_max (0.0234375 <= 0.025) and within speed over 2*dt,
    # but exceeds speed_max over dt alone.
    step_1p5 = 1.5 * limits.feedback_speed_max_rad_s * dt
    assert step_1p5 <= limits.feedback_jump_max_rad
    q_step = np.zeros(N_JOINTS, dtype=float)
    q_step[1] = step_1p5

    _, w_single = check_state(
        _make_state(
            q_rad=q_step,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 11),
            read_time_s=t_prev + dt + 0.01,
        ),
        history,
        limits,
    )
    assert len(w_single) == 1
    assert "feedback_speed_max_rad_s" in w_single[0]

    hist_skip, w_skip = check_state(
        _make_state(
            q_rad=q_step,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 12),
            read_time_s=t_prev + 2.0 * dt + 0.01,
        ),
        history,
        limits,
    )
    assert w_skip == ()
    assert hist_skip.last_good_q_rad[1] == step_1p5
    assert hist_skip.last_good_frame_time_s[1] == pytest.approx(t_prev + 2.0 * dt)

    # After a jump-bad frame at seq 11, frame 12 is still measured from seq 10 (2 * dt ago).
    q_jump = np.zeros(N_JOINTS, dtype=float)
    q_jump[1] = math.nextafter(limits.feedback_jump_max_rad, math.inf)
    hist_after_jump, w_jump = check_state(
        _make_state(
            q_rad=q_jump,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 11),
            read_time_s=t_prev + dt + 0.01,
        ),
        history,
        limits,
    )
    assert len(w_jump) == 1
    hist_recovered, w_recovered = check_state(
        _make_state(
            q_rad=q_step,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 12),
            read_time_s=t_prev + 2.0 * dt + 0.01,
        ),
        hist_after_jump,
        limits,
    )
    assert w_recovered == ()
    assert hist_recovered.bad_in_a_row[1] == 0
    assert hist_recovered.bad_total[1] == 1


def test_speed_uses_frame_time_not_read_time() -> None:
    """Read times dt apart with ages differing so frame times are 2*dt apart use 2*dt."""
    limits = load_limits()
    dt = 1.0 / 32.0
    # Reading at read_time_s=1.05 with age_s = dt + 0.01 had frame_time = 1.04 - dt.
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, 1.04 - dt))
    q_step = np.zeros(N_JOINTS, dtype=float)
    q_step[0] = 1.5 * limits.feedback_speed_max_rad_s * dt
    assert q_step[0] <= limits.feedback_jump_max_rad

    # Next read is only dt later (read_time_s = 1.05 + dt), but its packet is fresh (age 0.01),
    # so true frame_time = 1.04 + dt, giving 2 * dt between frames -> speed 0.75 * speed_max.
    next_hist, state_warnings = check_state(
        _make_state(
            q_rad=q_step,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 11),
            read_time_s=1.05 + dt,
        ),
        history,
        limits,
    )
    assert state_warnings == ()
    assert next_hist.last_good_frame_time_s[0] == pytest.approx(1.04 + dt)


@pytest.mark.parametrize("delta_s", [0.0, -0.005])
def test_higher_seq_with_non_advancing_frame_time_raises_stop_and_alert(delta_s: float) -> None:
    """A higher seq whose frame_time <= last_good_frame_time_s raises STOP_AND_ALERT (05c D4)."""
    limits = load_limits()
    t_prev = 1.0
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, t_prev))
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    read_time_s = t_prev + 0.05
    # Put joint 4's frame_time at t_prev + delta_s while other joints advance cleanly.
    ages[3] = read_time_s - (t_prev + delta_s)
    state = _make_state(age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=read_time_s)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint4" in r and "not later than" in r for r in exc_info.value.reasons), (
        exc_info.value.reasons
    )


@pytest.mark.parametrize("bad_age", [math.inf, math.nan])
def test_non_finite_age_skips_frame_time_order_and_speed_checks(bad_age: float) -> None:
    """Non-finite age raises stale/corrupt without spurious not-later or NaN speed (pre-check 1)."""
    limits = load_limits()
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, 1.0))
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    ages[1] = bad_age
    state = _make_state(age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=1.03)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    assert len(reasons) == 1
    assert "joint2" in reasons[0]
    assert "not later than" not in reasons[0]
    assert "feedback_speed_max_rad_s" not in reasons[0]


def test_step_between_speed_limit_and_jump_max_warns_and_jump_plus_speed_lists_both() -> None:
    """Step in (speed_max*dt, jump_max] warns on speed only; > jump_max lists both (pre-check 2)."""
    limits = load_limits()
    t_prev = 1.0
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, t_prev))
    speed_step_20ms = limits.feedback_speed_max_rad_s * CONTROL_PERIOD_S
    assert speed_step_20ms < limits.feedback_jump_max_rad

    # Midpoint (0.0175 rad for default limits): passes 5b jump check, flagged by 5c speed watch.
    q_mid = np.zeros(N_JOINTS, dtype=float)
    q_mid[4] = 0.5 * (speed_step_20ms + limits.feedback_jump_max_rad)
    hist_mid, w_mid = check_state(
        _make_state(
            q_rad=q_mid,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 11),
            read_time_s=t_prev + CONTROL_PERIOD_S + 0.01,
        ),
        history,
        limits,
    )
    assert len(w_mid) == 1
    assert "joint5" in w_mid[0]
    assert "feedback_speed_max_rad_s" in w_mid[0]
    assert "feedback_jump_max_rad" not in w_mid[0]
    assert hist_mid.bad_total[4] == 1

    # Above jump_max over 20 ms: fails both jump and speed in 1 warning, counting once.
    q_both = np.zeros(N_JOINTS, dtype=float)
    q_both[4] = math.nextafter(limits.feedback_jump_max_rad, math.inf)
    hist_both, w_both = check_state(
        _make_state(
            q_rad=q_both,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 11),
            read_time_s=t_prev + CONTROL_PERIOD_S + 0.01,
        ),
        history,
        limits,
    )
    assert len(w_both) == 1
    assert "feedback_jump_max_rad" in w_both[0]
    assert "feedback_speed_max_rad_s" in w_both[0]
    assert hist_both.bad_in_a_row[4] == 1
    assert hist_both.bad_total[4] == 1


def test_speed_watch_measures_from_start_feedback_and_stays_active_when_parking() -> None:
    """First check_state uses start_feedback frame time; parking=True keeps speed watch active."""
    limits = load_limits()
    dt = 1.0 / 32.0
    readings = [
        _make_state(seq=np.full(N_JOINTS, 1), age_s=np.full(N_JOINTS, 0.01), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), age_s=np.full(N_JOINTS, 0.01), read_time_s=1.02),
        _make_state(seq=np.full(N_JOINTS, 3), age_s=np.full(N_JOINTS, 0.01), read_time_s=1.04),
    ]
    history, _ = start_feedback(readings, limits)
    # Latest startup frame arrived at 1.04 - 0.01 = 1.03 s.
    np.testing.assert_allclose(history.last_good_frame_time_s, np.full(N_JOINTS, 1.03))

    # Over dt from 1.03 s, 1.5 * speed_max * dt fails speed even with parking=True.
    q_fast = np.zeros(N_JOINTS, dtype=float)
    q_fast[0] = 1.5 * limits.feedback_speed_max_rad_s * dt
    assert q_fast[0] <= limits.feedback_jump_max_rad
    park_temps = np.full(N_JOINTS, 30.0, dtype=float)
    park_temps[2] = limits.motor_temperature_park_and_cool_c

    hist1, w1 = check_state(
        _make_state(
            q_rad=q_fast,
            temp_c=park_temps,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 4),
            read_time_s=1.04 + dt,
        ),
        history,
        limits,
        parking=True,
    )
    assert any("joint1" in w and "feedback_speed_max_rad_s" in w for w in w1)
    assert any("joint3" in w and "motor_temperature_park_and_cool_c" in w for w in w1)
    assert hist1.bad_in_a_row[0] == 1

    # Over 2 * dt from 1.03 s, the same q_fast clears and resets bad_in_a_row while parking=True.
    hist2, w2 = check_state(
        _make_state(
            q_rad=q_fast,
            temp_c=park_temps,
            age_s=np.full(N_JOINTS, 0.01),
            seq=np.full(N_JOINTS, 5),
            read_time_s=1.04 + 2.0 * dt,
        ),
        hist1,
        limits,
        parking=True,
    )
    assert hist2.bad_in_a_row[0] == 0
    assert not any("feedback_speed_max_rad_s" in w for w in w2)

    # Non-advancing frame time still raises STOP_AND_ALERT when parking=True.
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(
            _make_state(
                temp_c=park_temps,
                age_s=np.full(N_JOINTS, 0.01),
                seq=np.full(N_JOINTS, 6),
                read_time_s=1.04 + 2.0 * dt,
            ),
            hist2,
            limits,
            parking=True,
        )
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("not later than" in r for r in exc_info.value.reasons)


# --- 3c. Follow-up 05c sci-review MINOR 1: corrupt age skips frame-time & speed -


@pytest.mark.parametrize("corrupt_age", [0.0, -0.5])
def test_corrupt_non_positive_age_skips_frame_time_not_later_check(corrupt_age: float) -> None:
    """Ages <= 0 give only the corrupt-age reason even if read_time_s - age_s <= good_time."""
    limits = load_limits()
    good_times = np.full(N_JOINTS, 1.0)
    good_times[1] = 2.0
    history = _make_history(last_good_frame_time_s=good_times)
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    ages[1] = corrupt_age
    # With read_time_s=1.4 and age=-0.5 -> naive frame_time=1.9 <= 2.0 (others: 1.39 > 1.0).
    # With read_time_s=1.5 and age=0.0 -> naive frame_time=1.5 <= 2.0 (others: 1.49 > 1.0).
    read_time_s = 1.4 if corrupt_age == -0.5 else 1.5
    state = _make_state(age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=read_time_s)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    assert len(reasons) == 1
    assert "joint2" in reasons[0]
    assert "corrupt" in reasons[0]
    assert "not later than" not in reasons[0]


@pytest.mark.parametrize("corrupt_age", [0.0, -0.001])
def test_corrupt_non_positive_age_skips_speed_check(corrupt_age: float) -> None:
    """Ages <= 0 with bad_in_a_row at max do not emit a bogus feedback_speed_max_rad_s fault."""
    limits = load_limits()
    bad_streak = np.zeros(N_JOINTS, dtype=int)
    bad_streak[2] = limits.feedback_bad_in_a_row_max
    history = _make_history(
        last_good_frame_time_s=np.full(N_JOINTS, 1.0),
        bad_in_a_row=bad_streak,
        bad_total=bad_streak.copy(),
    )
    # 0.02 rad <= jump_max (0.025) would be overspeed over 0.02 s or 0.021 s if speed ran.
    q = np.zeros(N_JOINTS, dtype=float)
    q[2] = 0.02
    assert q[2] <= limits.feedback_jump_max_rad
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    ages[2] = corrupt_age
    state = _make_state(q_rad=q, age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    assert len(reasons) == 1
    assert "joint3" in reasons[0]
    assert "corrupt" in reasons[0]
    assert not any("feedback_speed_max_rad_s" in r for r in reasons)


@pytest.mark.parametrize("corrupt_age", [0.0, -0.001])
def test_corrupt_non_positive_age_still_reports_jump_beyond_jump_max(corrupt_age: float) -> None:
    """A corrupt age does not skip the jump check when |Δq| > feedback_jump_max_rad."""
    limits = load_limits()
    bad_streak = np.zeros(N_JOINTS, dtype=int)
    bad_streak[4] = limits.feedback_bad_in_a_row_max
    history = _make_history(
        last_good_frame_time_s=np.full(N_JOINTS, 1.0),
        bad_in_a_row=bad_streak,
        bad_total=bad_streak.copy(),
    )
    q = np.zeros(N_JOINTS, dtype=float)
    q[4] = _J5_INCIDENT_JUMP_RAD
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    ages[4] = corrupt_age
    state = _make_state(q_rad=q, age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    assert any("joint5" in r and "corrupt" in r for r in reasons)
    assert any("joint5" in r and "feedback_jump_max_rad" in r for r in reasons)
    assert not any("feedback_speed_max_rad_s" in r for r in reasons)


def test_repeated_good_frame_with_non_finite_temp_raises() -> None:
    """A synthetic repeated good frame with NaN temp_c must not pass silently (pre-check note 2)."""
    limits = load_limits()
    history = _make_history(last_seq=np.full(N_JOINTS, 10))
    temp_nan = np.full(N_JOINTS, 30.0, dtype=float)
    temp_nan[2] = math.nan
    state = _make_state(temp_c=temp_nan, seq=np.full(N_JOINTS, 10), read_time_s=1.01)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint3" in r and "temp_c" in r for r in exc_info.value.reasons)


def test_backwards_sequence_number_raises_stop_and_alert() -> None:
    """A sequence number below last_seq raises STOP_AND_ALERT."""
    limits = load_limits()
    history = _make_history(last_seq=np.full(N_JOINTS, 10))
    seq_back = np.full(N_JOINTS, 11, dtype=int)
    seq_back[3] = 9
    state = _make_state(seq=seq_back, read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint4" in r and "went backwards" in r for r in exc_info.value.reasons)


def test_motor_never_reported_lists_stale_and_backwards() -> None:
    """A motor with age=inf, seq=-1, and NaN values reports both stale and backwards."""
    limits = load_limits()
    history = _make_history(last_seq=np.full(N_JOINTS, 10))

    q = np.zeros(N_JOINTS, dtype=float)
    torque = np.zeros(N_JOINTS, dtype=float)
    temp = np.full(N_JOINTS, 30.0, dtype=float)
    age = np.full(N_JOINTS, 0.01, dtype=float)
    seq = np.full(N_JOINTS, 11, dtype=int)

    q[5] = math.nan
    torque[5] = math.nan
    temp[5] = math.nan
    age[5] = math.inf
    seq[5] = -1

    state = _make_state(q_rad=q, torque_nm=torque, temp_c=temp, age_s=age, seq=seq)
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    assert any("joint6" in r and "stale" in r and "feedback_age_max_s" in r for r in reasons)
    assert any("joint6" in r and "went backwards" in r for r in reasons)
    assert not any("bad frame" in r for r in reasons)


# --- 4. Feedback age checks (D5) ----------------------------------------------


def test_age_exact_limit_passes_and_above_or_inf_is_stale() -> None:
    """age_s == feedback_age_max_s passes; nextafter above and inf raise stale."""
    limits = load_limits()
    history = _make_history()

    # Inclusive upper bound passes.
    age_exact = np.full(N_JOINTS, 0.01, dtype=float)
    age_exact[1] = limits.feedback_age_max_s
    _, warnings = check_state(
        _make_state(age_s=age_exact, seq=np.full(N_JOINTS, 11), read_time_s=1.10),
        history,
        limits,
    )
    assert warnings == ()

    for stale_age in (math.nextafter(limits.feedback_age_max_s, math.inf), math.inf):
        age_bad = np.full(N_JOINTS, 0.01, dtype=float)
        age_bad[1] = stale_age
        state = _make_state(age_s=age_bad, seq=np.full(N_JOINTS, 10), read_time_s=1.15)
        with pytest.raises(SafetyViolation) as exc_info:
            check_state(state, history, limits)
        assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
        assert any(
            "joint2" in r and "stale" in r and "feedback_age_max_s" in r
            for r in exc_info.value.reasons
        )


@pytest.mark.parametrize("corrupt_age", [math.nan, 0.0, -0.001, -math.inf])
def test_corrupt_age_raises_stop_and_alert(corrupt_age: float) -> None:
    """NaN, zero, or negative feedback age is corrupt and raises STOP_AND_ALERT."""
    limits = load_limits()
    history = _make_history()
    age = np.full(N_JOINTS, 0.01, dtype=float)
    age[0] = corrupt_age
    state = _make_state(age_s=age, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint1" in r and "corrupt" in r for r in exc_info.value.reasons)


# --- 5. Temperature ladder, parking=True, and fault_flags (D6, D8) ------------


def test_temperature_ladder_boundaries_and_parking_flag() -> None:
    """Each thermal threshold triggers at its exact value, never 0.1 degC below."""
    limits = load_limits()
    history = _make_history()

    def state_with_j3_temp(temp_c: float) -> JointState:
        temps = np.full(N_JOINTS, 30.0, dtype=float)
        temps[2] = temp_c
        return _make_state(temp_c=temps, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    # Just below warn: silent pass.
    _, w = check_state(state_with_j3_temp(limits.motor_temperature_warn_c - 0.1), history, limits)
    assert w == ()

    # At warn and just below park_and_cool: warning only.
    for warn_temp in (
        limits.motor_temperature_warn_c,
        limits.motor_temperature_park_and_cool_c - 0.1,
    ):
        _, w = check_state(state_with_j3_temp(warn_temp), history, limits)
        assert len(w) == 1
        assert "joint3" in w[0]
        assert "motor_temperature_warn_c" in w[0]

    # At park_and_cool and just below final: SAFE_PARK by default, warning when parking=True.
    for park_temp in (
        limits.motor_temperature_park_and_cool_c,
        limits.motor_temperature_final_c - 0.1,
    ):
        with pytest.raises(SafetyViolation) as exc_info:
            check_state(state_with_j3_temp(park_temp), history, limits)
        assert exc_info.value.fault_class is FaultClass.SAFE_PARK
        assert any(
            "joint3" in r and "motor_temperature_park_and_cool_c" in r
            for r in exc_info.value.reasons
        )

        next_hist, park_warnings = check_state(
            state_with_j3_temp(park_temp), history, limits, parking=True
        )
        assert len(park_warnings) == 1
        assert "joint3" in park_warnings[0]
        assert "motor_temperature_park_and_cool_c" in park_warnings[0]
        assert next_hist.last_seq[2] == 11

    # At final: BACKSTOP regardless of parking flag.
    for parking in (False, True):
        with pytest.raises(SafetyViolation) as exc_info:
            check_state(
                state_with_j3_temp(limits.motor_temperature_final_c),
                history,
                limits,
                parking=parking,
            )
        assert exc_info.value.fault_class is FaultClass.BACKSTOP
        assert any(
            "joint3" in r and "motor_temperature_final_c" in r for r in exc_info.value.reasons
        )


@pytest.mark.parametrize("parking", [False, True])
def test_nonzero_fault_flags_raises_stop_and_alert(parking: bool) -> None:
    """Any nonzero motor fault_flags raises STOP_AND_ALERT even when parking=True."""
    limits = load_limits()
    history = _make_history()
    flags = np.zeros(N_JOINTS, dtype=int)
    flags[3] = 1
    state = _make_state(fault_flags=flags, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits, parking=parking)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint4" in r and "fault_flags" in r for r in exc_info.value.reasons)


def test_persisting_hot_frame_raises_again_on_unchanged_seq() -> None:
    """When a hot frame repeats (seq == last_seq), D6 still raises on every call."""
    limits = load_limits()
    history = _make_history(last_seq=np.full(N_JOINTS, 10))
    temps = np.full(N_JOINTS, 30.0, dtype=float)
    temps[0] = limits.motor_temperature_park_and_cool_c
    state = _make_state(temp_c=temps, seq=np.full(N_JOINTS, 10), read_time_s=1.01)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.SAFE_PARK
    assert any(
        "joint1" in r and "motor_temperature_park_and_cool_c" in r for r in exc_info.value.reasons
    )


# --- 6. Fault class precedence and full reason listing (D7) -------------------


def test_precedence_backstop_over_stale_lists_both_reasons() -> None:
    """125 degC (BACKSTOP) + stale motor (STOP_AND_ALERT) raises BACKSTOP with both reasons."""
    limits = load_limits()
    # The stale frame arrived at 1.02 - 0.15 = 0.87 s; a new frame is always later than
    # the last good one (step 05c, D4), so that one is set earlier, at 0.85 s.
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, 0.85))
    temps = np.full(N_JOINTS, 30.0, dtype=float)
    temps[2] = limits.motor_temperature_final_c
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    ages[0] = limits.feedback_age_max_s + 0.05
    state = _make_state(temp_c=temps, age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.BACKSTOP
    reasons = exc_info.value.reasons
    assert len(reasons) == 2
    assert any("joint1" in r and "stale" in r for r in reasons)
    assert any("joint3" in r and "motor_temperature_final_c" in r for r in reasons)


def test_precedence_stale_over_safe_park_lists_both_reasons() -> None:
    """90 degC (SAFE_PARK) + stale motor (STOP_AND_ALERT) raises STOP_AND_ALERT with both."""
    limits = load_limits()
    # As above: the stale frame (0.87 s) must be later than the last good one (05c D4).
    history = _make_history(last_good_frame_time_s=np.full(N_JOINTS, 0.85))
    temps = np.full(N_JOINTS, 30.0, dtype=float)
    temps[2] = limits.motor_temperature_park_and_cool_c
    ages = np.full(N_JOINTS, 0.01, dtype=float)
    ages[1] = limits.feedback_age_max_s + 0.05
    state = _make_state(temp_c=temps, age_s=ages, seq=np.full(N_JOINTS, 11), read_time_s=1.02)

    with pytest.raises(SafetyViolation) as exc_info:
        check_state(state, history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    assert len(reasons) == 2
    assert any("joint2" in r and "stale" in r for r in reasons)
    assert any("joint3" in r and "motor_temperature_park_and_cool_c" in r for r in reasons)


# --- 7. Startup consensus: start_feedback (D9) --------------------------------


def test_start_feedback_three_agreeing_frames_passes_from_latest() -> None:
    """Three distinct agreeing frames build a history initialized from the latest frame."""
    limits = load_limits()
    q_final = np.array([0.01, 0.005, -0.005, 0.0, 0.002, -0.002])
    readings = [
        _make_state(
            q_rad=np.zeros(N_JOINTS),
            age_s=np.full(N_JOINTS, 0.008),
            seq=np.full(N_JOINTS, 1),
            read_time_s=1.00,
        ),
        _make_state(
            q_rad=q_final / 2.0,
            age_s=np.full(N_JOINTS, 0.009),
            seq=np.full(N_JOINTS, 2),
            read_time_s=1.02,
        ),
        _make_state(
            q_rad=q_final,
            age_s=np.full(N_JOINTS, 0.007),
            seq=np.full(N_JOINTS, 3),
            read_time_s=1.04,
        ),
    ]

    history, warnings = start_feedback(readings, limits)
    assert warnings == ()
    np.testing.assert_array_equal(history.last_good_q_rad, q_final)
    np.testing.assert_allclose(history.last_good_frame_time_s, np.full(N_JOINTS, 1.04 - 0.007))
    np.testing.assert_array_equal(history.last_seq, np.full(N_JOINTS, 3))
    np.testing.assert_array_equal(history.bad_in_a_row, np.zeros(N_JOINTS, dtype=int))
    np.testing.assert_array_equal(history.bad_total, np.zeros(N_JOINTS, dtype=int))


def test_start_feedback_repeated_frame_counts_once_and_too_few_raises() -> None:
    """Two distinct frames with one read twice still count as 2 distinct frames and raise."""
    limits = load_limits()
    readings = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.01),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("feedback_startup_readings_min" in r for r in exc_info.value.reasons)


def test_start_feedback_span_exact_limit_passes_and_nextafter_above_raises() -> None:
    """Startup angle span (max - min) == jump_max passes; one ULP above raises."""
    limits = load_limits()
    q_zero = np.zeros(N_JOINTS)
    q_exact = np.zeros(N_JOINTS)
    q_exact[2] = limits.feedback_jump_max_rad

    readings_pass = [
        _make_state(q_rad=q_zero, seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(q_rad=q_exact, seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(q_rad=q_zero, seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    history, warnings = start_feedback(readings_pass, limits)
    assert warnings == ()
    assert history.last_good_q_rad[2] == 0.0

    q_above = np.zeros(N_JOINTS)
    q_above[2] = math.nextafter(limits.feedback_jump_max_rad, math.inf)
    readings_fail = [
        _make_state(q_rad=q_zero, seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(q_rad=q_above, seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(q_rad=q_zero, seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_fail, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint3" in r and "feedback_jump_max_rad" in r for r in exc_info.value.reasons), (
        exc_info.value.reasons
    )

    # Small per-reading steps (0.6x each) whose total span (1.2x) exceeds jump_max must raise.
    q_mid = np.zeros(N_JOINTS)
    q_mid[2] = 0.6 * limits.feedback_jump_max_rad
    q_end = np.zeros(N_JOINTS)
    q_end[2] = 1.2 * limits.feedback_jump_max_rad
    readings_drift = [
        _make_state(q_rad=q_zero, seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(q_rad=q_mid, seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(q_rad=q_end, seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_drift, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint3" in r and "feedback_jump_max_rad" in r for r in exc_info.value.reasons), (
        exc_info.value.reasons
    )


def test_start_feedback_rejects_any_bad_frame_backwards_seq_or_unreported_motor() -> None:
    """No bad frame, backwards sequence number, or silent motor is allowed at startup."""
    limits = load_limits()

    # One NaN torque frame in reading 2 of 3.
    bad_torque = np.zeros(N_JOINTS)
    bad_torque[1] = math.nan
    readings_nan = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(torque_nm=bad_torque, seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_nan, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("reading 2 of 3" in r and "joint2" in r for r in exc_info.value.reasons)

    # Sequence number goes backwards on reading 3 of 3.
    seq_back = np.full(N_JOINTS, 3, dtype=int)
    seq_back[0] = 1
    readings_back = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(seq=seq_back, read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_back, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint1" in r and "went backwards" in r for r in exc_info.value.reasons)

    # Motor 6 never reported across all 3 readings (age=inf, seq=-1, NaN values).
    def silent_j6(seq_num: int, t: float) -> JointState:
        q = np.zeros(N_JOINTS)
        age = np.full(N_JOINTS, 0.01)
        seq = np.full(N_JOINTS, seq_num, dtype=int)
        q[5] = math.nan
        age[5] = math.inf
        seq[5] = -1
        return _make_state(q_rad=q, age_s=age, seq=seq, read_time_s=t)

    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback([silent_j6(1, 1.00), silent_j6(2, 1.02), silent_j6(3, 1.04)], limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint6" in r and "stale" in r for r in exc_info.value.reasons)
    assert any(
        "joint6" in r and "sent 0 distinct frame(s)" in r and "feedback_startup_readings_min" in r
        for r in exc_info.value.reasons
    )


def test_start_feedback_negative_sequence_numbers_are_not_counted() -> None:
    """Negative seq is treated as no frame received: SafetyViolation, never counted (step 6)."""
    limits = load_limits()

    # Joint 6 reports -3, -2, -1 with fresh ages and finite values -> STOP_AND_ALERT, 0 frames.
    def finite_neg_j6(seq_num: int, t: float) -> JointState:
        seq = np.full(N_JOINTS, 10 + seq_num, dtype=int)
        seq[5] = seq_num
        return _make_state(seq=seq, read_time_s=t)

    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(
            [finite_neg_j6(-3, 1.00), finite_neg_j6(-2, 1.02), finite_neg_j6(-1, 1.04)],
            limits,
        )
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons = exc_info.value.reasons
    for reading_idx in range(1, 4):
        assert any(
            f"reading {reading_idx} of 3" in r and "joint6" in r and "is negative" in r
            for r in reasons
        ), reasons
    assert any(
        "joint6" in r and "sent 0 distinct frame(s)" in r and "feedback_startup_readings_min" in r
        for r in reasons
    ), reasons

    # First reading never reported (-1, inf age, NaN values), then clean seq 0, 1 -> 2 frames.
    q0 = np.zeros(N_JOINTS)
    age0 = np.full(N_JOINTS, 0.01)
    seq0 = np.full(N_JOINTS, 1, dtype=int)
    q0[5] = math.nan
    age0[5] = math.inf
    seq0[5] = -1
    r1 = _make_state(q_rad=q0, age_s=age0, seq=seq0, read_time_s=1.00)

    seq1 = np.full(N_JOINTS, 2, dtype=int)
    seq1[5] = 0
    r2 = _make_state(seq=seq1, read_time_s=1.02)

    seq2 = np.full(N_JOINTS, 3, dtype=int)
    seq2[5] = 1
    r3 = _make_state(seq=seq2, read_time_s=1.04)

    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback([r1, r2, r3], limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    reasons_mix = exc_info.value.reasons
    assert any(
        "reading 1 of 3" in r and "joint6" in r and "is negative" in r for r in reasons_mix
    ), reasons_mix
    assert any(
        "joint6" in r and "sent 2 distinct frame(s)" in r and "feedback_startup_readings_min" in r
        for r in reasons_mix
    ), reasons_mix


def test_start_feedback_judges_repeated_frames_every_reading() -> None:
    """A repeated sequence number inside start_feedback is still checked for NaN and temp."""
    limits = load_limits()

    # Second copy of seq=2 carries a NaN torque -> STOP_AND_ALERT.
    bad_torque = np.zeros(N_JOINTS)
    bad_torque[3] = math.nan
    readings_nan_repeat = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(torque_nm=bad_torque, seq=np.full(N_JOINTS, 2), read_time_s=1.03),
        _make_state(seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_nan_repeat, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("reading 3 of 4" in r and "joint4" in r for r in exc_info.value.reasons)

    # Second copy of seq=2 carries 125 degC -> BACKSTOP.
    lethal = np.full(N_JOINTS, 30.0)
    lethal[3] = limits.motor_temperature_final_c
    readings_lethal_repeat = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(temp_c=lethal, seq=np.full(N_JOINTS, 2), read_time_s=1.03),
        _make_state(seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_lethal_repeat, limits)
    assert exc_info.value.fault_class is FaultClass.BACKSTOP
    assert any(
        "reading 3 of 4" in r and "joint4" in r and "motor_temperature_final_c" in r
        for r in exc_info.value.reasons
    )


def test_start_feedback_temperature_warnings_and_fault_classes() -> None:
    """75 degC across 3 readings emits 1 warning per motor; 90/125 degC raise SAFE_PARK/BACKSTOP."""
    limits = load_limits()

    # 75 degC on joint 3 across all 3 readings -> exactly 1 warning (from latest reading).
    warm = np.full(N_JOINTS, 30.0)
    warm[2] = limits.motor_temperature_warn_c
    readings_warm = [
        _make_state(temp_c=warm, seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(temp_c=warm, seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(temp_c=warm, seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    _, warnings = start_feedback(readings_warm, limits)
    assert len(warnings) == 1
    assert "joint3" in warnings[0]
    assert "motor_temperature_warn_c" in warnings[0]

    # 75 degC on reading 1 only -> no warning; on reading 3 only -> one warning.
    readings_warm_first = [
        _make_state(temp_c=warm, seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    _, warnings_first = start_feedback(readings_warm_first, limits)
    assert warnings_first == ()

    readings_warm_last = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(temp_c=warm, seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    _, warnings_last = start_feedback(readings_warm_last, limits)
    assert len(warnings_last) == 1
    assert "joint3" in warnings_last[0]
    assert "motor_temperature_warn_c" in warnings_last[0]

    # 90 degC on latest reading -> SAFE_PARK.
    hot = np.full(N_JOINTS, 30.0)
    hot[2] = limits.motor_temperature_park_and_cool_c
    readings_hot = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(temp_c=hot, seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_hot, limits)
    assert exc_info.value.fault_class is FaultClass.SAFE_PARK
    assert any("motor_temperature_park_and_cool_c" in r for r in exc_info.value.reasons)

    # 125 degC on one reading -> BACKSTOP.
    lethal = np.full(N_JOINTS, 30.0)
    lethal[2] = limits.motor_temperature_final_c
    readings_lethal = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=1.00),
        _make_state(temp_c=lethal, seq=np.full(N_JOINTS, 2), read_time_s=1.02),
        _make_state(seq=np.full(N_JOINTS, 3), read_time_s=1.04),
    ]
    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings_lethal, limits)
    assert exc_info.value.fault_class is FaultClass.BACKSTOP
    assert any("motor_temperature_final_c" in r for r in exc_info.value.reasons)


# --- 8. Types, immutability, and direct FeedbackHistory checks ----------------


def test_check_state_and_start_feedback_reject_malformed_calls() -> None:
    """Wrong argument types raise TypeError; empty startup readings raises ValueError."""
    limits = load_limits()
    history = _make_history()
    state = _make_state(seq=np.full(N_JOINTS, 11))

    with pytest.raises(TypeError):
        check_state("not a state", history, limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        check_state(state, "not a history", limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        check_state(state, history, "not limits")  # type: ignore[arg-type]
    for bad_parking in (1, 0, "true", None):
        with pytest.raises(TypeError):
            check_state(state, history, limits, parking=bad_parking)  # type: ignore[arg-type]

    for bad_readings in ("", b"", "abc", b"abc", 123, None, [state, "not a state"]):
        with pytest.raises(TypeError):
            start_feedback(bad_readings, limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        start_feedback([state], "not limits")  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        start_feedback([], limits)


def test_history_immutability_and_direct_construction_checks() -> None:
    """Inputs stay unchanged, returned arrays are read-only, and direct init validates."""
    limits = load_limits()

    # Caller arrays are copied and made read-only inside FeedbackHistory.
    caller_q = np.zeros(N_JOINTS, dtype=float)
    caller_seq = np.full(N_JOINTS, 10, dtype=int)
    history = FeedbackHistory(
        last_good_q_rad=caller_q,
        last_good_frame_time_s=np.full(N_JOINTS, 0.99),
        last_seq=caller_seq,
        bad_in_a_row=np.zeros(N_JOINTS, dtype=int),
        bad_total=np.zeros(N_JOINTS, dtype=int),
    )
    caller_q[0] = 9.9
    caller_seq[0] = 99
    assert history.last_good_q_rad[0] == 0.0
    assert history.last_seq[0] == 10

    # check_state does not mutate input history and returns read-only arrays.
    q_next = np.full(N_JOINTS, 0.005, dtype=float)
    next_hist, _ = check_state(
        _make_state(q_rad=q_next, seq=np.full(N_JOINTS, 11), read_time_s=1.02),
        history,
        limits,
    )
    assert history.last_good_q_rad[0] == 0.0
    assert history.last_seq[0] == 10

    for field in dataclasses.fields(FeedbackHistory):
        arr = getattr(next_hist, field.name)
        assert arr.flags.writeable is False
        with pytest.raises(ValueError):
            arr[0] = 0
        with pytest.raises(dataclasses.FrozenInstanceError):
            setattr(next_hist, field.name, arr)

    # Direct construction rejects wrong shapes, non-finite floats, negatives, bad types,
    # and bad_in_a_row > bad_total (pre-check note 4).
    with pytest.raises(ValueError, match="last_good_q_rad"):
        _make_history(last_good_q_rad=np.zeros(5))
    with pytest.raises(ValueError, match="last_good_q_rad"):
        _make_history(last_good_q_rad=[math.nan, 0.0, 0.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError, match="last_good_frame_time_s"):
        _make_history(last_good_frame_time_s=[math.inf, 0.0, 0.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError, match="last_seq"):
        _make_history(last_seq=[-1, 0, 0, 0, 0, 0])
    with pytest.raises(ValueError, match="bad_in_a_row"):
        _make_history(bad_in_a_row=[-1, 0, 0, 0, 0, 0])
    with pytest.raises(ValueError, match="bad_in_a_row.*bad_total"):
        _make_history(bad_in_a_row=[2, 0, 0, 0, 0, 0], bad_total=[1, 0, 0, 0, 0, 0])
    with pytest.raises(TypeError):
        FeedbackHistory(
            last_good_q_rad=np.zeros(N_JOINTS),
            last_good_frame_time_s=np.zeros(N_JOINTS),
            last_seq=np.zeros(N_JOINTS, dtype=float),
            bad_in_a_row=np.zeros(N_JOINTS, dtype=int),
            bad_total=np.zeros(N_JOINTS, dtype=int),
        )


# --- 9. Integration drills with SimArm and ManualClock ------------------------


def test_sim_arm_streamed_planned_move_never_raises_with_zero_bad_frames() -> None:
    """Streaming a planned move on SimArm (half-period clock offset) passes with bad_total=0."""
    limits = load_limits()
    arm, clock = _make_sim_arm()

    history, startup_warnings = _startup_sim_arm(arm, clock, limits)
    assert startup_warnings == ()

    q_start = history.last_good_q_rad.copy()
    q_goal = np.array([1.0, 0.5, 0.5, 0.25, -0.25, 0.75], dtype=float)
    q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, limits)

    arm.enable(gravity_torque_nm(q_start))
    for q_wp, dq_wp in zip(q_traj, dq_traj, strict=True):
        arm.command_position(q_wp, dq_wp, gravity_torque_nm(q_wp))
        clock.advance(CONTROL_PERIOD_S)
        history, warnings = check_state(arm.read_state(), history, limits)
        assert warnings == ()

    # Hold at the goal for 10 more cycles to verify settled feedback stays clean.
    tau_goal = gravity_torque_nm(q_goal)
    zeros = np.zeros(N_JOINTS, dtype=float)
    for _ in range(10):
        arm.command_position(q_goal, zeros, tau_goal)
        clock.advance(CONTROL_PERIOD_S)
        history, warnings = check_state(arm.read_state(), history, limits)
        assert warnings == ()

    np.testing.assert_array_equal(history.bad_total, np.zeros(N_JOINTS, dtype=int))
    np.testing.assert_array_equal(history.bad_in_a_row, np.zeros(N_JOINTS, dtype=int))


def test_sim_arm_inject_implausible_one_warns_and_two_raises() -> None:
    """SimArm inject_implausible count=1 gives one warning; count=2 raises STOP_AND_ALERT."""
    limits = load_limits()
    arm, clock = _make_sim_arm()
    history, _ = _startup_sim_arm(arm, clock, limits)

    # Single bad frame: warns, increments bad_total, then recovers on next clean frame.
    arm.inject_implausible(5, -_J5_INCIDENT_JUMP_RAD, count=1)
    clock.advance(CONTROL_PERIOD_S)
    history, warnings = check_state(arm.read_state(), history, limits)
    assert len(warnings) == 1
    assert "joint5" in warnings[0]
    assert history.bad_in_a_row[4] == 1
    assert history.bad_total[4] == 1

    clock.advance(CONTROL_PERIOD_S)
    history, warnings = check_state(arm.read_state(), history, limits)
    assert warnings == ()
    assert history.bad_in_a_row[4] == 0
    assert history.bad_total[4] == 1

    # Two consecutive bad frames: first warns, second raises STOP_AND_ALERT.
    arm.inject_implausible(5, -_J5_INCIDENT_JUMP_RAD, count=2)
    clock.advance(CONTROL_PERIOD_S)
    history, warnings = check_state(arm.read_state(), history, limits)
    assert len(warnings) == 1
    assert history.bad_in_a_row[4] == 1

    clock.advance(CONTROL_PERIOD_S)
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(arm.read_state(), history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint5" in r and "feedback_bad_in_a_row_max" in r for r in exc_info.value.reasons)


def test_sim_arm_paused_feedback_goes_stale_past_age_max() -> None:
    """Pausing one SimArm motor raises STOP_AND_ALERT once its frame age exceeds age_max."""
    limits = load_limits()
    arm, clock = _make_sim_arm()
    history, _ = _startup_sim_arm(arm, clock, limits)

    arm.set_feedback_paused(2, True)
    raised = False
    for _ in range(10):
        clock.advance(CONTROL_PERIOD_S)
        state = arm.read_state()
        if state.age_s[1] <= limits.feedback_age_max_s:
            history, warnings = check_state(state, history, limits)
            assert warnings == ()
        else:
            with pytest.raises(SafetyViolation) as exc_info:
                check_state(state, history, limits)
            assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
            assert any(
                "joint2" in r and "stale" in r and "feedback_age_max_s" in r
                for r in exc_info.value.reasons
            )
            raised = True
            break
    assert raised is True


def test_sim_arm_temperature_and_fault_flag_injectors() -> None:
    """SimArm temperature and fault_flags injectors trigger SAFE_PARK, BACKSTOP, STOP_AND_ALERT."""
    limits = load_limits()
    arm, clock = _make_sim_arm()
    history, _ = _startup_sim_arm(arm, clock, limits)

    # 90 degC -> SAFE_PARK by default, warning with parking=True.
    arm.set_temperature_c(3, limits.motor_temperature_park_and_cool_c)
    clock.advance(CONTROL_PERIOD_S)
    hot_state = arm.read_state()
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(hot_state, history, limits)
    assert exc_info.value.fault_class is FaultClass.SAFE_PARK
    history, park_warnings = check_state(hot_state, history, limits, parking=True)
    assert len(park_warnings) == 1

    # 125 degC -> BACKSTOP even with parking=True.
    arm.set_temperature_c(3, limits.motor_temperature_final_c)
    clock.advance(CONTROL_PERIOD_S)
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(arm.read_state(), history, limits, parking=True)
    assert exc_info.value.fault_class is FaultClass.BACKSTOP

    # Cool joint 3 back down and inject fault_flags on joint 4 -> STOP_AND_ALERT.
    arm.set_temperature_c(3, 30.0)
    arm.set_fault_flags(4, 1)
    clock.advance(CONTROL_PERIOD_S)
    with pytest.raises(SafetyViolation) as exc_info:
        check_state(arm.read_state(), history, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint4" in r and "fault_flags" in r for r in exc_info.value.reasons)


def test_sim_arm_paused_from_start_fails_startup_consensus() -> None:
    """A motor that never sends frames on SimArm fails start_feedback with STOP_AND_ALERT."""
    limits = load_limits()
    clock = ManualClock(0.0)
    arm = SimArm(clock=clock)
    arm.set_feedback_paused(1, True)
    clock.advance(0.5 * CONTROL_PERIOD_S)

    readings = [arm.read_state()]
    for _ in range(limits.feedback_startup_readings_min - 1):
        clock.advance(CONTROL_PERIOD_S)
        readings.append(arm.read_state())

    with pytest.raises(SafetyViolation) as exc_info:
        start_feedback(readings, limits)
    assert exc_info.value.fault_class is FaultClass.STOP_AND_ALERT
    assert any("joint1" in r and "stale" in r for r in exc_info.value.reasons)


def test_sim_arm_inject_implausible_between_speed_and_jump_triggers_speed_watch() -> None:
    """SimArm offset in (speed_max*dt, jump_max] triggers speed_max only (step 05c)."""
    limits = load_limits()
    arm, clock = _make_sim_arm()
    history, _ = _startup_sim_arm(arm, clock, limits)

    speed_step = limits.feedback_speed_max_rad_s * CONTROL_PERIOD_S
    assert speed_step < limits.feedback_jump_max_rad
    midpoint_offset = 0.5 * (speed_step + limits.feedback_jump_max_rad)

    arm.inject_implausible(5, midpoint_offset, count=1)
    clock.advance(CONTROL_PERIOD_S)
    history, state_warnings = check_state(arm.read_state(), history, limits)
    assert len(state_warnings) == 1
    assert "joint5" in state_warnings[0]
    assert "feedback_speed_max_rad_s" in state_warnings[0]
    assert "feedback_jump_max_rad" not in state_warnings[0]
    assert history.bad_in_a_row[4] == 1
    assert history.bad_total[4] == 1

    clock.advance(CONTROL_PERIOD_S)
    history, clean_warnings = check_state(arm.read_state(), history, limits)
    assert clean_warnings == ()
    assert history.bad_in_a_row[4] == 0
    assert history.bad_total[4] == 1


def test_check_state_raises_feedback_fault_with_per_reason_classes_and_next_history() -> None:
    """FeedbackFault keeps per-reason classes, advances good frames, and guards corrupt age."""
    limits = load_limits()
    history = _make_history(
        last_good_q_rad=np.zeros(N_JOINTS),
        last_good_frame_time_s=np.full(N_JOINTS, 1.0),
        last_seq=np.full(N_JOINTS, 10),
    )

    # 1. Joint 1 stale (STOP_AND_ALERT) + joint 4 at 95 C (SAFE_PARK) drifting +0.005 rad.
    q = np.zeros(N_JOINTS, dtype=float)
    q[3] = 0.005
    temps = np.full(N_JOINTS, 30.0, dtype=float)
    temps[3] = 95.0
    ages = np.full(N_JOINTS, 0.002, dtype=float)
    ages[0] = limits.feedback_age_max_s + 0.05
    seqs = np.full(N_JOINTS, 11, dtype=int)
    seqs[0] = 10
    state = _make_state(q_rad=q, temp_c=temps, age_s=ages, seq=seqs, read_time_s=1.02)

    with pytest.raises(FeedbackFault) as exc_info:
        check_state(state, history, limits)
    err = exc_info.value
    assert isinstance(err, SafetyViolation)
    assert err.fault_class is FaultClass.STOP_AND_ALERT
    assert [r for _, r in err.faults] == list(err.reasons)
    assert any(fc is FaultClass.STOP_AND_ALERT and "joint1" in r for fc, r in err.faults)
    assert any(fc is FaultClass.SAFE_PARK and "joint4" in r for fc, r in err.faults)

    # Carried history took in joint 4's good frame; caller's original history is untouched.
    assert err.history.last_good_q_rad[3] == pytest.approx(0.005)
    assert err.history.last_seq[3] == 11
    assert err.history.last_good_frame_time_s[3] == pytest.approx(1.018)
    assert history.last_good_q_rad[3] == 0.0
    assert history.last_seq[3] == 10

    # 2. Corrupt age (NaN, 0.0, -0.01) never poisons last_good_frame_time_s, yet judges 125 C.
    for corrupt_age in (math.nan, 0.0, -0.01):
        ages_bad = np.full(N_JOINTS, 0.002, dtype=float)
        ages_bad[3] = corrupt_age
        temps_125 = np.full(N_JOINTS, 30.0, dtype=float)
        temps_125[3] = limits.motor_temperature_final_c
        st_bad = _make_state(
            q_rad=q, temp_c=temps_125, age_s=ages_bad, seq=np.full(N_JOINTS, 11), read_time_s=1.02
        )
        with pytest.raises(FeedbackFault) as exc_corrupt:
            check_state(st_bad, history, limits)
        assert exc_corrupt.value.fault_class is FaultClass.BACKSTOP
        assert np.all(np.isfinite(exc_corrupt.value.history.last_good_frame_time_s))
        assert exc_corrupt.value.history.last_good_frame_time_s[3] == pytest.approx(1.0)
        assert exc_corrupt.value.history.last_good_q_rad[3] == 0.0
