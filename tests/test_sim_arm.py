"""Tests for ``hivelab.arm.sim`` (sub-plan 07): clock, frame grid, tracking lag, rules, faults.

Times are set exactly with ``_SetClock`` instead of being accumulated, so the boundaries of
the status-frame grid are exact. Frame k of every motor is sampled at ``t0 + k * period`` and
arrives ``latency`` later. The reference arithmetic here is written independently of
``sim.py``; the expected numbers come from the sub-plan (D1-D7), the first-order lag formula
q(t) = q_cmd + (q0 - q_cmd) * exp(-t / tau), and the motorbridge 0.6.1 ranges of section 2.
The rules for ``enable`` (it holds the latest delivered reading, so it needs a frame from every
motor) and ``DAMP`` (only ``TORQUE_OFF`` leaves it) are the follow-up decisions of 2026-12-17
recorded in ``docs/plans/foundation/progress.md``. Most tests therefore enable at ``_T_ENABLE_S``,
just after frame 0 has arrived.
"""

import dataclasses
import math
import time
from collections.abc import Callable

import numpy as np
import pytest

from hivelab.arm.backend import ArmBackend, ArmBackendError, JointState, StopBehaviour
from hivelab.arm.sim import ManualClock, SimArm, SimCommand
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.safety.limits import load_limits

_PERIOD_S = 0.02  # default frame period (50 Hz status frames)
_LATENCY_S = 0.002  # default feedback latency
_TAU_S = 0.05  # default first-order time constant
_START_TEMP_C = 25.0  # default reported temperature
_EPS_S = 1e-6  # a read just after a frame has arrived

# Motorbridge 0.6.1 ranges (sub-plan section 2): RS06 on joints 1-3, RS00 on joints 4-6.
_Q_MAX_RAD = 4.0 * math.pi
_DQ_MAX_RAD_S = (50.0, 50.0, 50.0, 33.0, 33.0, 33.0)
_TAU_MAX_NM = (36.0, 36.0, 36.0, 14.0, 14.0, 14.0)
_PROTOCOL_MAX = {
    "q_rad": (_Q_MAX_RAD,) * N_JOINTS,
    "dq_rad_s": _DQ_MAX_RAD_S,
    "tau_ff_nm": _TAU_MAX_NM,
}

_Q_START = np.array([0.1, -0.2, 0.3, 0.0, 0.5, -0.4])
_Q_TARGET = np.array([1.0, 0.5, -0.7, 0.2, 0.9, 0.0])

_BAD_ARRAYS = [
    pytest.param(np.full(N_JOINTS, np.nan), ValueError, id="nan"),
    pytest.param(np.full(N_JOINTS, np.inf), ValueError, id="inf"),
    pytest.param(np.full(N_JOINTS, -np.inf), ValueError, id="minus-inf"),
    pytest.param(np.zeros(5), ValueError, id="five-values"),
    pytest.param(np.zeros(7), ValueError, id="seven-values"),
    pytest.param(np.zeros((N_JOINTS, 1)), ValueError, id="column"),
    pytest.param(np.zeros(N_JOINTS, dtype=bool), TypeError, id="bool"),
    pytest.param(np.array(["0.0"] * N_JOINTS), TypeError, id="string"),
    pytest.param(np.zeros(N_JOINTS, dtype=complex), TypeError, id="complex"),
]


class _SetClock:
    """A clock that a test sets to an exact time."""

    def __init__(self, start_s: float = 0.0) -> None:
        self.t_s = start_s

    def __call__(self) -> float:
        return self.t_s


def _zeros() -> np.ndarray:
    return np.zeros(N_JOINTS)


def _make_sim(*, t0_s: float = 0.0, **kwargs: object) -> tuple[SimArm, _SetClock]:
    """Build a SimArm on a settable clock that starts at ``t0_s``."""
    clock = _SetClock(t0_s)
    return SimArm(clock=clock, **kwargs), clock


def _sample_time(k: int, t0_s: float = 0.0, period_s: float = _PERIOD_S) -> float:
    return t0_s + k * period_s


def _arrival_time(
    k: int, t0_s: float = 0.0, period_s: float = _PERIOD_S, latency_s: float = _LATENCY_S
) -> float:
    return _sample_time(k, t0_s, period_s) + latency_s


def _read_frame(sim: SimArm, clock: _SetClock, k: int, t0_s: float = 0.0) -> JointState:
    """Read just after frame k has arrived, so frame k is the newest one."""
    clock.t_s = _arrival_time(k, t0_s) + _EPS_S
    return sim.read_state()


def _between_frames(clock: _SetClock, k: int, t0_s: float = 0.0) -> None:
    """Move to just after frame k arrived and before frame k + 1 is sampled."""
    clock.t_s = _sample_time(k, t0_s) + 0.005


# Frame 0 has just arrived from every motor, so enable() has a measured pose to hold.
_T_ENABLE_S = _arrival_time(0) + _EPS_S


def _ready_sim(**kwargs: object) -> tuple[SimArm, _SetClock]:
    """Build a SimArm (default grid, t0 = 0) and move to just after frame 0 arrived."""
    sim, clock = _make_sim(**kwargs)
    clock.t_s = _T_ENABLE_S
    return sim, clock


def _enabled_sim(tau_ff_nm: np.ndarray | None = None, **kwargs: object) -> tuple[SimArm, _SetClock]:
    """Build a SimArm and enable it at ``_T_ENABLE_S``, holding its start pose."""
    sim, clock = _ready_sim(**kwargs)
    sim.enable(_zeros() if tau_ff_nm is None else tau_ff_nm)
    return sim, clock


def _lagged_q(
    t_s: float, q_start: np.ndarray, commands: list[tuple[float, np.ndarray]], tau_s: float
) -> np.ndarray:
    """Closed-form angle at ``t_s`` for piecewise-constant targets, holding ``q_start`` first."""
    q = np.array(q_start, dtype=float)
    target = np.array(q_start, dtype=float)
    t_segment_s = 0.0
    for t_command_s, q_command in commands:
        if t_command_s >= t_s:
            break
        q = target + (q - target) * math.exp(-(t_command_s - t_segment_s) / tau_s)
        t_segment_s = t_command_s
        target = np.array(q_command, dtype=float)
    return target + (q - target) * math.exp(-(t_s - t_segment_s) / tau_s)


# --- ManualClock ---------------------------------------------------------------


def test_manual_clock_starts_at_zero_and_only_moves_when_advanced() -> None:
    clock = ManualClock()
    assert clock() == 0.0
    assert clock() == 0.0
    clock.advance(0.5)
    clock.advance(0.25)
    assert clock() == 0.75
    clock.advance(0.0)
    assert clock() == 0.75


def test_manual_clock_start_time_is_stored_as_float() -> None:
    clock = ManualClock(100)
    assert clock() == 100.0
    assert isinstance(clock(), float)


@pytest.mark.parametrize("bad_start", [True, False, "1.0", None, [1.0]])
def test_manual_clock_rejects_non_real_start(bad_start: object) -> None:
    with pytest.raises(TypeError):
        ManualClock(bad_start)


@pytest.mark.parametrize("bad_start", [math.nan, math.inf, -math.inf])
def test_manual_clock_rejects_non_finite_start(bad_start: float) -> None:
    with pytest.raises(ValueError):
        ManualClock(bad_start)


@pytest.mark.parametrize("bad_step", [True, "0.1", None])
def test_manual_clock_advance_rejects_non_real_steps(bad_step: object) -> None:
    clock = ManualClock(1.0)
    with pytest.raises(TypeError):
        clock.advance(bad_step)
    assert clock() == 1.0


@pytest.mark.parametrize("bad_step", [-0.001, -1.0, math.nan, math.inf, -math.inf])
def test_manual_clock_advance_rejects_negative_and_non_finite_steps(bad_step: float) -> None:
    clock = ManualClock(1.0)
    with pytest.raises(ValueError):
        clock.advance(bad_step)
    assert clock() == 1.0


def test_manual_clock_refuses_an_advance_that_overflows() -> None:
    clock = ManualClock(1e308)
    with pytest.raises(ValueError):
        clock.advance(1e308)
    assert clock() == 1e308


# --- Contract basics, frame grid, ages and sequence numbers ---------------------


def test_sim_arm_keeps_the_arm_backend_protocol() -> None:
    sim, _ = _make_sim()
    assert isinstance(sim, ArmBackend)


def test_default_clock_is_time_monotonic() -> None:
    before_s = time.monotonic()
    state = SimArm().read_state()
    after_s = time.monotonic()
    assert before_s <= state.read_time_s <= after_s


def test_read_time_is_the_clock_time() -> None:
    sim, clock = _make_sim(t0_s=12.5)
    for t_s in (12.5, 12.6, 40.0):
        clock.t_s = t_s
        assert sim.read_state().read_time_s == t_s


def test_before_the_first_frame_arrives_every_motor_reads_unseen() -> None:
    sim, clock = _make_sim()

    # At t0, and exactly when frame 0 arrives ("strictly before" the read): nothing seen yet.
    for t_s in (0.0, _LATENCY_S):
        clock.t_s = t_s
        state = sim.read_state()
        assert np.all(np.isinf(state.age_s))
        assert np.all(np.isnan(state.q_rad))
        assert np.all(np.isnan(state.torque_nm))
        assert np.all(np.isnan(state.temp_c))
        assert np.all(state.seq == -1)
        assert np.all(state.fault_flags == 0)

    # One rounding step later, frame 0 has arrived: a tiny positive age, never 0.
    clock.t_s = float(np.nextafter(_LATENCY_S, 1.0))
    state = sim.read_state()
    assert np.all(state.seq == 0)
    assert np.all(state.age_s > 0.0)
    assert np.all(state.age_s < 1e-12)
    assert np.all(np.isfinite(state.q_rad))


def test_first_frame_shows_the_start_pose_and_start_temperature() -> None:
    sim, clock = _make_sim(q_rad=_Q_START, temp_c=31.5)
    state = _read_frame(sim, clock, 0)
    np.testing.assert_array_equal(state.q_rad, _Q_START)
    np.testing.assert_array_equal(state.temp_c, np.full(N_JOINTS, 31.5))
    np.testing.assert_array_equal(state.torque_nm, np.zeros(N_JOINTS))
    assert np.all(state.fault_flags == 0)


def test_default_start_is_the_folded_zero_pose_at_25_celsius() -> None:
    sim, clock = _make_sim()
    state = _read_frame(sim, clock, 0)
    np.testing.assert_array_equal(state.q_rad, np.zeros(N_JOINTS))
    np.testing.assert_array_equal(state.temp_c, np.full(N_JOINTS, _START_TEMP_C))


def _newest_arrived_frame(
    now_s: float, t0_s: float, period_s: float, latency_s: float
) -> int | None:
    """Index of the newest frame that arrived strictly before ``now_s``, found by counting."""
    newest = None
    k = 0
    while _arrival_time(k, t0_s, period_s, latency_s) < now_s:
        newest = k
        k += 1
    return newest


@pytest.mark.parametrize(
    ("period_s", "latency_s", "t0_s"),
    [
        (0.02, 0.002, 0.0),
        (0.02, 0.002, 1234.5678),
        (0.05, 0.0, 10.0),
        (0.01, 0.035, 0.0),  # latency longer than the period: several frames in flight
        (0.02, 0.02, 3.0),  # latency equal to the period
    ],
)
def test_frame_numbers_and_ages_match_the_grid_for_any_read_pattern(
    period_s: float, latency_s: float, t0_s: float
) -> None:
    sim, clock = _make_sim(t0_s=t0_s, frame_period_s=period_s, latency_s=latency_s)

    # Reads exactly at, and one rounding step after, each early arrival; then seeded random
    # reads with gaps from 0.1 ms to 7 s, which makes the sim skip frames nobody reads.
    read_times = []
    for k in range(8):
        arrival_s = _arrival_time(k, t0_s, period_s, latency_s)
        read_times += [arrival_s, float(np.nextafter(arrival_s, np.inf))]
    rng = np.random.default_rng(0)
    gaps = rng.choice([1e-4, 0.0049, period_s, 1.01 * period_s, 0.3, 7.0], size=120)
    read_times += list(t0_s + np.cumsum(gaps))
    read_times = sorted(set(read_times))

    for now_s in read_times:
        clock.t_s = now_s
        state = sim.read_state()
        newest = _newest_arrived_frame(now_s, t0_s, period_s, latency_s)
        if newest is None:
            assert np.all(state.seq == -1)
            assert np.all(np.isinf(state.age_s))
        else:
            assert np.all(state.seq == newest)
            expected_age_s = now_s - _arrival_time(newest, t0_s, period_s, latency_s)
            np.testing.assert_allclose(state.age_s, expected_age_s, rtol=0, atol=1e-9)
            assert np.all(state.age_s > 0.0)
            assert np.all(state.age_s <= period_s + 1e-9)


def test_two_reads_in_one_period_see_the_same_frame_and_one_period_later_the_next() -> None:
    sim, clock = _make_sim()
    clock.t_s = 0.1 + _LATENCY_S + 0.003
    first = sim.read_state()
    clock.t_s += 0.004
    second = sim.read_state()
    np.testing.assert_array_equal(first.seq, second.seq)
    np.testing.assert_allclose(second.age_s - first.age_s, 0.004, rtol=0, atol=1e-12)

    clock.t_s += _PERIOD_S
    third = sim.read_state()
    np.testing.assert_array_equal(third.seq, first.seq + 1)


def test_sequence_numbers_never_go_backwards_and_start_at_zero() -> None:
    sim, clock = _make_sim()
    last = np.full(N_JOINTS, -1)
    for k in range(40):
        state = _read_frame(sim, clock, k)
        assert np.all(state.seq == k)
        assert np.all(state.seq >= last)
        last = state.seq


def test_status_frames_flow_while_the_motors_are_off() -> None:
    sim, clock = _make_sim()
    assert not sim.is_enabled
    first = _read_frame(sim, clock, 1)
    second = _read_frame(sim, clock, 2)
    assert np.all(first.seq == 1)
    assert np.all(second.seq == 2)


def test_a_sixty_second_jump_gives_the_exact_sequence_number() -> None:
    sim, clock = _make_sim()
    clock.t_s = 60.0
    state = sim.read_state()
    expected = _newest_arrived_frame(60.0, 0.0, _PERIOD_S, _LATENCY_S)
    assert expected == 2999
    assert np.all(state.seq == expected)


def test_read_state_returns_read_only_arrays_and_fresh_objects() -> None:
    sim, clock = _make_sim()
    first = _read_frame(sim, clock, 3)
    for name in ("q_rad", "torque_nm", "temp_c", "age_s", "seq", "fault_flags"):
        assert not getattr(first, name).flags.writeable
    second = sim.read_state()
    assert second is not first
    assert second.q_rad is not first.q_rad


def test_reading_more_often_does_not_change_the_simulation() -> None:
    # Two runs with the same events; one also reads every 20 ms. Reading must be free of
    # side effects, so the final state must be identical (the sim fast-forwards the other).
    q_target = np.array([1.0, -0.6, 0.4, 0.8, -0.2, 0.3])

    def run(read_often: bool) -> tuple[SimArm, JointState]:
        sim, clock = _make_sim(q_rad=_Q_START)
        events = [
            (0.107, lambda: sim.enable(np.arange(1.0, 7.0))),
            (1.313, lambda: sim.command_position(q_target, _zeros(), np.arange(1.0, 7.0))),
            (2.211, lambda: sim.set_temperature_c(3, 80.0)),
            (4.017, lambda: sim.set_jammed(5, True)),
            (6.019, lambda: sim.set_feedback_paused(2, True)),
            (10.011, lambda: sim.inject_implausible(1, 0.3, count=3)),
            (20.003, lambda: sim.set_fault_flags(4, 7)),
            (40.007, lambda: sim.set_feedback_paused(2, False)),
            (41.003, lambda: sim.command_position(-q_target, _zeros(), np.arange(6.0, 0.0, -1.0))),
            (50.011, lambda: sim.stop(StopBehaviour.DAMP)),
        ]
        timeline = list(events)
        if read_often:
            timeline += [(0.013 + j * 0.02, sim.read_state) for j in range(3000)]
        for t_s, action in sorted(timeline, key=lambda item: item[0]):
            clock.t_s = t_s
            action()
        clock.t_s = 60.0049
        return sim, sim.read_state()

    sim_jump, state_jump = run(read_often=False)
    sim_step, state_step = run(read_often=True)

    for name in ("q_rad", "torque_nm", "temp_c", "age_s"):
        np.testing.assert_allclose(
            getattr(state_jump, name), getattr(state_step, name), rtol=0, atol=1e-9
        )
    np.testing.assert_array_equal(state_jump.seq, state_step.seq)
    np.testing.assert_array_equal(state_jump.fault_flags, state_step.fault_flags)
    np.testing.assert_allclose(sim_jump.true_q_rad, sim_step.true_q_rad, rtol=0, atol=1e-12)
    assert [(c.time_s, c.kind) for c in sim_jump.command_log] == [
        (c.time_s, c.kind) for c in sim_step.command_log
    ]
    # The paused motor 2 missed about 34 s of frames; the others did not.
    assert state_jump.seq[1] < state_jump.seq[0] - 1500


def test_a_clock_that_goes_backwards_raises_and_the_sim_recovers() -> None:
    sim, clock = _enabled_sim()
    clock.t_s = 1.0
    sim.read_state()

    clock.t_s = 0.5
    with pytest.raises(RuntimeError):
        sim.read_state()
    with pytest.raises(RuntimeError):
        sim.command_position(_zeros(), _zeros(), _zeros())
    with pytest.raises(RuntimeError):
        sim.stop(StopBehaviour.HOLD)
    with pytest.raises(RuntimeError):
        sim.set_temperature_c(1, 30.0)
    with pytest.raises(RuntimeError):
        _ = sim.true_q_rad

    clock.t_s = 1.5
    assert np.all(sim.read_state().seq >= 0)


def test_a_non_finite_clock_reading_raises() -> None:
    sim, clock = _make_sim()
    clock.t_s = math.nan
    with pytest.raises(ValueError):
        sim.read_state()


@pytest.mark.parametrize(
    ("bad_time_s", "error"), [(math.nan, ValueError), (0.5, RuntimeError)], ids=["nan", "backwards"]
)
def test_torque_off_cuts_torque_even_when_the_clock_fails(
    bad_time_s: float, error: type[Exception]
) -> None:
    # Follow-up MINOR 5: a bad clock must never leave the motors on. The clock error is still
    # raised, so the caller learns that the clock is broken.
    sim, clock = _enabled_sim(tau_ff_nm=np.arange(1.0, 7.0))
    sim.command_position(_Q_TARGET, _zeros(), np.arange(1.0, 7.0))
    clock.t_s = 1.0
    sim.read_state()

    clock.t_s = bad_time_s
    with pytest.raises(error):
        sim.stop(StopBehaviour.TORQUE_OFF)
    assert not sim.is_enabled

    # Once the clock is good again: the arm does not move, reports no torque, and is off.
    clock.t_s = 2.0
    frozen = sim.true_q_rad
    clock.t_s = 5.0
    np.testing.assert_array_equal(sim.true_q_rad, frozen)
    assert np.all(sim.read_state().torque_nm == 0.0)
    with pytest.raises(RuntimeError):
        sim.command_position(**_command_args())


def test_torque_off_with_a_failing_clock_and_a_lost_bus_leaves_the_motors_as_they_were() -> None:
    # With the bus lost, nothing can reach the motors, so the sim must not pretend it cut torque.
    sim, clock = _enabled_sim()
    sim.lose_bus()
    clock.t_s = math.nan
    with pytest.raises(ValueError):
        sim.stop(StopBehaviour.TORQUE_OFF)
    assert sim.is_enabled


# --- Constructor checks ----------------------------------------------------------


def test_constructor_rejects_a_clock_that_is_not_callable() -> None:
    with pytest.raises(TypeError):
        SimArm(clock=1.0)


@pytest.mark.parametrize("name", ["time_constant_s", "frame_period_s"])
@pytest.mark.parametrize("bad_value", [0.0, -0.01, math.nan, math.inf])
def test_constructor_rejects_non_positive_or_non_finite_durations(
    name: str, bad_value: float
) -> None:
    with pytest.raises(ValueError):
        SimArm(clock=_SetClock(), **{name: bad_value})


@pytest.mark.parametrize("bad_value", [-0.001, math.nan, math.inf])
def test_constructor_rejects_a_bad_latency(bad_value: float) -> None:
    with pytest.raises(ValueError):
        SimArm(clock=_SetClock(), latency_s=bad_value)


def test_constructor_accepts_zero_latency() -> None:
    sim, clock = _make_sim(latency_s=0.0)
    clock.t_s = float(np.nextafter(0.0, 1.0))
    assert np.all(sim.read_state().seq == 0)


@pytest.mark.parametrize("name", ["time_constant_s", "frame_period_s", "latency_s", "temp_c"])
@pytest.mark.parametrize("bad_value", [True, "0.05", None])
def test_constructor_rejects_non_real_settings(name: str, bad_value: object) -> None:
    with pytest.raises(TypeError):
        SimArm(clock=_SetClock(), **{name: bad_value})


@pytest.mark.parametrize("bad_value", [math.nan, math.inf])
def test_constructor_rejects_a_non_finite_start_temperature(bad_value: float) -> None:
    with pytest.raises(ValueError):
        SimArm(clock=_SetClock(), temp_c=bad_value)


@pytest.mark.parametrize(
    ("bad_pose", "error"),
    [
        (np.zeros(5), ValueError),
        (np.full(N_JOINTS, np.nan), ValueError),
        (np.full(N_JOINTS, np.inf), ValueError),
        (np.full(N_JOINTS, np.nextafter(_Q_MAX_RAD, np.inf)), ValueError),
        (np.zeros(N_JOINTS, dtype=bool), TypeError),
        (np.array(["0"] * N_JOINTS), TypeError),
    ],
)
def test_constructor_checks_the_start_pose(bad_pose: np.ndarray, error: type[Exception]) -> None:
    with pytest.raises(error):
        SimArm(q_rad=bad_pose, clock=_SetClock())


def test_constructor_accepts_the_protocol_range_for_the_start_pose() -> None:
    sim, _ = _make_sim(q_rad=np.full(N_JOINTS, _Q_MAX_RAD))
    np.testing.assert_array_equal(sim.true_q_rad, np.full(N_JOINTS, _Q_MAX_RAD))


def test_constructor_copies_the_start_pose() -> None:
    pose = _Q_START.copy()
    sim, _ = _make_sim(q_rad=pose)
    pose[:] = 9.0
    np.testing.assert_array_equal(sim.true_q_rad, _Q_START)


# --- Tracking lag ----------------------------------------------------------------


def test_reported_angle_follows_the_lag_formula_at_the_frame_sample_time() -> None:
    q_second = np.array([-0.5, 0.0, 0.7, -0.3, 0.1, 0.4])
    commands = [(0.011, _Q_TARGET), (0.153, q_second)]
    sim, clock = _enabled_sim(q_rad=_Q_START)  # holds _Q_START until the first command

    # Read once per frame, 0.5 ms after it arrived, and send each command at its own time.
    timeline = [(_arrival_time(k) + 0.0005, k) for k in range(100)]
    timeline += [(t_s, None) for t_s, _ in commands]
    command_by_time = dict(commands)
    for t_s, k in sorted(timeline, key=lambda item: item[0]):
        clock.t_s = t_s
        if k is None:
            sim.command_position(command_by_time[t_s], _zeros(), _zeros())
            continue
        state = sim.read_state()
        assert np.all(state.seq == k)
        # The frame holds the angle at its SAMPLE time, not the angle at the read time.
        expected = _lagged_q(_sample_time(k), _Q_START, commands, _TAU_S)
        np.testing.assert_allclose(state.q_rad, expected, rtol=0, atol=1e-12)


def test_true_angle_matches_the_formula_between_frames() -> None:
    sim, clock = _enabled_sim(q_rad=_Q_START)
    clock.t_s = 0.2
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    for t_s in (0.2013, 0.25, 0.3777, 0.9, 2.0):
        clock.t_s = t_s
        expected = _lagged_q(t_s, _Q_START, [(0.2, _Q_TARGET)], _TAU_S)
        np.testing.assert_allclose(sim.true_q_rad, expected, rtol=0, atol=1e-12)


def test_after_one_time_constant_the_error_is_one_over_e_of_the_step() -> None:
    sim, clock = _enabled_sim(time_constant_s=0.2)
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    clock.t_s = _T_ENABLE_S + 0.2
    np.testing.assert_allclose(
        sim.true_q_rad, _Q_TARGET * (1.0 - math.exp(-1.0)), rtol=0, atol=1e-12
    )


def test_the_sim_converges_to_the_commanded_target_without_overshoot() -> None:
    sim, clock = _enabled_sim(q_rad=_Q_START)
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    previous_error = np.abs(_Q_TARGET - _Q_START)
    for k in range(60):
        state = _read_frame(sim, clock, k)
        error = np.abs(_Q_TARGET - state.q_rad)
        assert np.all(error <= previous_error + 1e-15)
        previous_error = error
    clock.t_s = 3.0  # 60 time constants
    np.testing.assert_allclose(sim.true_q_rad, _Q_TARGET, rtol=0, atol=1e-12)
    np.testing.assert_allclose(sim.read_state().q_rad, _Q_TARGET, rtol=0, atol=1e-9)


def test_the_commanded_speed_and_torque_do_not_drive_the_motion() -> None:
    # D2: dq and the feed-forward are logged but do not move the simulated joints.
    results = []
    for dq_rad_s, tau_nm in ((0.0, 0.0), (10.0, 5.0)):
        sim, clock = _enabled_sim()
        sim.command_position(_Q_TARGET, np.full(N_JOINTS, dq_rad_s), np.full(N_JOINTS, tau_nm))
        clock.t_s = 0.123
        results.append(sim.true_q_rad)
    np.testing.assert_array_equal(results[0], results[1])


def test_motors_that_are_off_do_not_move() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    clock.t_s = 100.0
    np.testing.assert_array_equal(sim.true_q_rad, _Q_START)


@pytest.mark.parametrize("delta_rad", [0.2, 1.0], ids=["acceleration-bound", "velocity-bound"])
def test_a_streamed_min_jerk_move_stays_inside_the_tracking_limit_and_settles(
    delta_rad: float,
) -> None:
    limits = load_limits()
    q_start = np.zeros(N_JOINTS)
    # Joint 2 moves up: its range starts at position_min -0.02 rad, so every goal is in range.
    q_goal = delta_rad * np.array([1.0, 0.5, 0.5, 0.25, -0.25, 0.75])
    assert np.all(q_goal >= limits.joint_position_min_rad)
    assert np.all(q_goal <= limits.joint_position_max_rad)
    q_waypoints, dq_waypoints = min_jerk_trajectory(q_start, q_goal, limits)

    clock = ManualClock()
    sim = SimArm(clock=clock)
    clock.advance(_T_ENABLE_S)  # frame 0 has arrived, so enable() has a measured pose
    sim.enable(_zeros())

    # The loop of Inc 8a: every cycle, read the state, compare it with the last command,
    # then send the next waypoint. The error is the largest |command - reported angle|.
    worst_error_rad = 0.0
    for i in range(len(q_waypoints)):
        clock.advance(CONTROL_PERIOD_S)
        state = sim.read_state()
        if i > 0:
            worst_error_rad = max(
                worst_error_rad, float(np.max(np.abs(q_waypoints[i - 1] - state.q_rad)))
            )
        sim.command_position(q_waypoints[i], dq_waypoints[i], _zeros())

    # A small, nonzero lag: the lag is visible, and well inside the 0.10 rad tracking limit.
    assert 1e-4 < worst_error_rad < limits.tracking_joint_error_max_rad

    # Half a second after the last waypoint (10 time constants) the arm has settled.
    clock.advance(0.5)
    settled = sim.read_state()
    assert np.max(np.abs(q_goal - settled.q_rad)) < limits.settle_joint_error_max_rad


# --- enable ------------------------------------------------------------------------


def test_enable_holds_the_measured_pose_once_every_motor_has_reported() -> None:
    sim, clock = _ready_sim(q_rad=_Q_START)
    sim.enable(np.arange(1.0, 7.0))
    assert sim.is_enabled
    clock.t_s = 5.0
    np.testing.assert_allclose(sim.true_q_rad, _Q_START, rtol=0, atol=1e-15)

    log = sim.command_log
    assert len(log) == 1
    assert log[0].kind == "enable"
    assert log[0].time_s == _T_ENABLE_S
    np.testing.assert_array_equal(log[0].q_rad, _Q_START)
    np.testing.assert_array_equal(log[0].tau_ff_nm, np.arange(1.0, 7.0))
    assert log[0].dq_rad_s is None
    assert log[0].behaviour is None


@pytest.mark.parametrize("t_s", [0.0, _LATENCY_S], ids=["t0", "exactly-at-arrival"])
def test_enable_before_frame_zero_arrives_raises_and_leaves_the_motors_off(t_s: float) -> None:
    # Follow-up MINOR 1: with no reading there is no pose to hold, as on the real arm.
    sim, clock = _make_sim(q_rad=_Q_START)
    clock.t_s = t_s
    with pytest.raises(ArmBackendError):
        sim.enable(_zeros())
    assert not sim.is_enabled
    assert sim.command_log == ()
    clock.t_s = 3.0
    np.testing.assert_array_equal(sim.true_q_rad, _Q_START)


def test_enable_holds_the_delivered_reading_not_the_true_pose() -> None:
    # Torque off mid-move: the true pose freezes at 0.031 s, but the newest delivered frame
    # (frame 1) was sampled at 0.020 s. enable() must hold what it measured.
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    clock.t_s = 0.031
    sim.stop(StopBehaviour.TORQUE_OFF)
    true_at_off = sim.true_q_rad
    measured = _lagged_q(0.02, _zeros(), [(_T_ENABLE_S, _Q_TARGET)], _TAU_S)
    moving = _Q_TARGET != 0.0  # joint 6 has target 0, so it never moves
    assert np.all(np.abs(true_at_off - measured)[moving] > 1e-3)  # the two really differ

    sim.enable(_zeros())
    np.testing.assert_allclose(sim.command_log[-1].q_rad, measured, rtol=0, atol=1e-12)
    clock.t_s = 3.0  # the arm settles on the measured pose
    np.testing.assert_allclose(sim.true_q_rad, measured, rtol=0, atol=1e-12)


def test_enable_holds_a_finite_glitch_as_measured() -> None:
    # The backend does not judge readings: a finite bad reading is held as measured. Catching it
    # is the caller's job (the 3-sample startup consensus of Inc 8b), which this documents.
    sim, clock = _make_sim(q_rad=_Q_START)
    sim.inject_implausible(1, 0.5, count=5)
    glitch = _read_frame(sim, clock, 0)
    assert glitch.q_rad[0] == pytest.approx(_Q_START[0] + 0.5)

    sim.enable(_zeros())
    np.testing.assert_allclose(sim.command_log[-1].q_rad, glitch.q_rad, rtol=0, atol=0)


@pytest.mark.parametrize(
    "setup",
    [
        pytest.param(lambda sim: sim.inject_implausible(3, math.nan), id="nan-reading"),
        pytest.param(lambda sim: sim.inject_implausible(3, math.inf), id="inf-reading"),
        pytest.param(lambda sim: sim.inject_implausible(3, -math.inf), id="minus-inf-reading"),
        pytest.param(
            lambda sim: sim.inject_implausible(3, float(np.nextafter(_Q_MAX_RAD, np.inf))),
            id="reading-beyond-4-pi",
        ),
        pytest.param(lambda sim: sim.set_feedback_paused(3, True), id="motor-never-reported"),
    ],
)
def test_enable_refuses_without_a_valid_reading_from_every_motor(
    setup: Callable[[SimArm], None],
) -> None:
    sim, clock = _make_sim()
    setup(sim)  # at t0, so it reaches frame 0 of motor 3
    sim.refuse_next_enable()  # armed, and must still be armed after this refusal
    clock.t_s = _T_ENABLE_S
    with pytest.raises(ArmBackendError, match="joint3"):
        sim.enable(_zeros())
    assert not sim.is_enabled
    assert sim.command_log == ()

    # Once motor 3 sends a valid frame, the pending refusal fires once, then enable works.
    sim.set_feedback_paused(3, False)
    clock.t_s = _arrival_time(1) + _EPS_S
    with pytest.raises(ArmBackendError, match="refused"):
        sim.enable(_zeros())
    sim.enable(_zeros())
    assert sim.is_enabled


def test_enable_accepts_a_reading_exactly_at_the_protocol_bound() -> None:
    sim, _ = _ready_sim(q_rad=np.full(N_JOINTS, -_Q_MAX_RAD))
    sim.enable(_zeros())
    np.testing.assert_array_equal(sim.command_log[-1].q_rad, np.full(N_JOINTS, -_Q_MAX_RAD))


def test_enable_twice_raises_runtime_error_and_logs_nothing_more() -> None:
    sim, _ = _enabled_sim()
    with pytest.raises(RuntimeError):
        sim.enable(_zeros())
    assert len(sim.command_log) == 1
    assert sim.is_enabled


@pytest.mark.parametrize(("bad_tau", "error"), _BAD_ARRAYS)
def test_enable_refuses_bad_arguments_and_leaves_the_motors_off(
    bad_tau: np.ndarray, error: type[Exception]
) -> None:
    sim, _ = _ready_sim()
    with pytest.raises(error):
        sim.enable(bad_tau)
    assert not sim.is_enabled
    assert sim.command_log == ()
    sim.enable(_zeros())  # the refusal left nothing behind
    assert sim.is_enabled


@pytest.mark.parametrize("sign", [1.0, -1.0])
@pytest.mark.parametrize("joint_index", range(N_JOINTS))
def test_enable_accepts_the_torque_bound_and_refuses_just_beyond(
    joint_index: int, sign: float
) -> None:
    bound = _TAU_MAX_NM[joint_index]
    sim, _ = _ready_sim()

    beyond = _zeros()
    beyond[joint_index] = sign * float(np.nextafter(bound, np.inf))
    with pytest.raises(ValueError):
        sim.enable(beyond)
    assert not sim.is_enabled
    assert sim.command_log == ()

    at_bound = _zeros()
    at_bound[joint_index] = sign * bound
    sim.enable(at_bound)  # inclusive bound, never clamped
    assert sim.command_log[0].tau_ff_nm[joint_index] == sign * bound


def test_enable_torque_bound_differs_between_the_two_motor_types() -> None:
    # 20 N*m is inside the RS06 range (joints 1-3) and outside the RS00 range (joints 4-6).
    for joint_index in range(N_JOINTS):
        sim, _ = _ready_sim()
        tau = _zeros()
        tau[joint_index] = 20.0
        if joint_index < 3:
            sim.enable(tau)
            assert sim.is_enabled
        else:
            with pytest.raises(ValueError):
                sim.enable(tau)


def test_enable_copies_the_torque_argument() -> None:
    sim, _ = _ready_sim()
    tau = np.arange(1.0, 7.0)
    sim.enable(tau)
    tau[:] = 0.0
    np.testing.assert_array_equal(sim.command_log[0].tau_ff_nm, np.arange(1.0, 7.0))


# --- command_position ----------------------------------------------------------------


def _command_args() -> dict[str, np.ndarray]:
    return {"q_rad": _zeros(), "dq_rad_s": _zeros(), "tau_ff_nm": _zeros()}


def test_command_position_before_enable_raises_runtime_error() -> None:
    sim, _ = _make_sim()
    with pytest.raises(RuntimeError):
        sim.command_position(**_command_args())
    assert sim.command_log == ()
    assert not sim.is_enabled  # the call never enables the motors


@pytest.mark.parametrize("name", ["q_rad", "dq_rad_s", "tau_ff_nm"])
@pytest.mark.parametrize(("bad_array", "error"), _BAD_ARRAYS)
def test_command_position_refuses_bad_arguments(
    name: str, bad_array: np.ndarray, error: type[Exception]
) -> None:
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), _zeros())

    args = _command_args()
    args[name] = bad_array
    with pytest.raises(error):
        sim.command_position(**args)
    assert len(sim.command_log) == 2  # the enable and the good command only

    # The refused command did not change the target: the arm still goes to _Q_TARGET.
    clock.t_s = 3.0
    np.testing.assert_allclose(sim.true_q_rad, _Q_TARGET, rtol=0, atol=1e-9)


@pytest.mark.parametrize("name", ["q_rad", "dq_rad_s", "tau_ff_nm"])
@pytest.mark.parametrize("sign", [1.0, -1.0])
@pytest.mark.parametrize("joint_index", range(N_JOINTS))
def test_command_position_accepts_the_protocol_bound_and_refuses_just_beyond(
    name: str, joint_index: int, sign: float
) -> None:
    bound = _PROTOCOL_MAX[name][joint_index]
    sim, _ = _enabled_sim()

    args = _command_args()
    args[name][joint_index] = sign * bound
    sim.command_position(**args)  # inclusive bound
    assert getattr(sim.command_log[-1], name)[joint_index] == sign * bound  # never clamped

    beyond = _command_args()
    beyond[name][joint_index] = sign * float(np.nextafter(bound, np.inf))
    with pytest.raises(ValueError):
        sim.command_position(**beyond)
    assert len(sim.command_log) == 2


def test_command_speed_and_torque_bounds_differ_between_the_two_motor_types() -> None:
    sim, _ = _enabled_sim()

    # 50 rad/s and 36 N*m: the RS06 bound on joint 1, too much for the RS00 on joint 4.
    for name, value in (("dq_rad_s", 50.0), ("tau_ff_nm", 36.0)):
        ok = _command_args()
        ok[name][0] = value
        sim.command_position(**ok)
        too_much = _command_args()
        too_much[name][3] = value
        with pytest.raises(ValueError):
            sim.command_position(**too_much)

    # 33 rad/s and 14 N*m are the RS00 bounds on joint 4.
    ok = _command_args()
    ok["dq_rad_s"][3] = 33.0
    ok["tau_ff_nm"][3] = 14.0
    sim.command_position(**ok)


def test_command_position_checks_arguments_before_the_enabled_state() -> None:
    sim, _ = _make_sim()
    bad = _command_args()
    bad["q_rad"] = np.full(N_JOINTS, np.nan)
    with pytest.raises(ValueError):  # not RuntimeError, although the motors are off
        sim.command_position(**bad)


def test_command_position_logs_a_read_only_copy_with_the_clock_time() -> None:
    sim, clock = _enabled_sim()
    clock.t_s = 0.337
    q, dq, tau = _Q_TARGET.copy(), np.full(N_JOINTS, 0.1), np.arange(1.0, 7.0)
    sim.command_position(q, dq, tau)
    q[:] = 0.0
    dq[:] = 0.0
    tau[:] = 0.0

    entry = sim.command_log[-1]
    assert entry.kind == "command"
    assert entry.time_s == 0.337
    assert entry.behaviour is None
    np.testing.assert_array_equal(entry.q_rad, _Q_TARGET)
    np.testing.assert_array_equal(entry.dq_rad_s, np.full(N_JOINTS, 0.1))
    np.testing.assert_array_equal(entry.tau_ff_nm, np.arange(1.0, 7.0))
    for array in (entry.q_rad, entry.dq_rad_s, entry.tau_ff_nm):
        assert not array.flags.writeable

    # The caller's later edit of its arrays did not move the target either.
    clock.t_s = 3.0
    np.testing.assert_allclose(sim.true_q_rad, _Q_TARGET, rtol=0, atol=1e-9)


# --- stop -------------------------------------------------------------------------------


@pytest.mark.parametrize("bad", ["hold", "HOLD", None, 1, StopBehaviour])
def test_stop_rejects_anything_but_a_stop_behaviour(bad: object) -> None:
    sim, _ = _make_sim()
    with pytest.raises(TypeError):  # TypeError first, although the motors are off
        sim.stop(bad)
    assert sim.command_log == ()


@pytest.mark.parametrize("behaviour", [StopBehaviour.HOLD, StopBehaviour.DAMP])
def test_hold_and_damp_raise_runtime_error_when_the_motors_are_off(
    behaviour: StopBehaviour,
) -> None:
    sim, _ = _make_sim()
    with pytest.raises(RuntimeError):
        sim.stop(behaviour)
    assert sim.command_log == ()
    assert not sim.is_enabled  # neither ever enables the arm


def test_hold_right_after_enable_holds_the_enable_pose_and_feed_forward() -> None:
    sim, clock = _ready_sim(q_rad=_Q_START)
    tau = np.arange(1.0, 7.0)
    sim.enable(tau)
    clock.t_s = 0.3
    sim.stop(StopBehaviour.HOLD)

    entry = sim.command_log[-1]
    assert entry.kind == "stop"
    assert entry.behaviour is StopBehaviour.HOLD
    assert entry.time_s == 0.3
    np.testing.assert_array_equal(entry.q_rad, _Q_START)
    np.testing.assert_array_equal(entry.dq_rad_s, np.zeros(N_JOINTS))
    np.testing.assert_array_equal(entry.tau_ff_nm, tau)
    assert sim.is_enabled


def test_hold_keeps_the_last_commanded_target_and_feed_forward() -> None:
    sim, clock = _enabled_sim()
    tau = np.array([5.0, 4.0, 3.0, 2.0, 1.0, 0.5])
    sim.command_position(_Q_TARGET, np.full(N_JOINTS, 0.3), tau)
    clock.t_s = 0.1  # still moving
    sim.stop(StopBehaviour.HOLD)

    entry = sim.command_log[-1]
    np.testing.assert_array_equal(entry.q_rad, _Q_TARGET)
    np.testing.assert_array_equal(entry.dq_rad_s, np.zeros(N_JOINTS))
    np.testing.assert_array_equal(entry.tau_ff_nm, tau)

    # Holding the last commanded position means the arm keeps going to it, not stopping here.
    clock.t_s = 3.0
    np.testing.assert_allclose(sim.true_q_rad, _Q_TARGET, rtol=0, atol=1e-9)
    assert sim.is_enabled


def test_damp_keeps_the_motors_enabled_clears_the_torque_and_freezes_the_pose() -> None:
    sim, clock = _enabled_sim(tau_ff_nm=np.arange(1.0, 7.0))
    sim.command_position(_Q_TARGET, _zeros(), np.arange(1.0, 7.0))
    clock.t_s = 0.1
    sim.stop(StopBehaviour.DAMP)
    frozen = sim.true_q_rad
    assert sim.is_enabled  # only TORQUE_OFF switches the motors off

    entry = sim.command_log[-1]
    assert entry.kind == "stop"
    assert entry.behaviour is StopBehaviour.DAMP
    assert entry.q_rad is None
    assert entry.dq_rad_s is None
    assert entry.tau_ff_nm is None

    clock.t_s = 5.0  # D7: no gravity model, so the joints do not sink
    np.testing.assert_array_equal(sim.true_q_rad, frozen)
    assert np.all(sim.read_state().torque_nm == 0.0)


def _damped_sim() -> tuple[SimArm, _SetClock, np.ndarray]:
    """An arm sent toward _Q_TARGET, put in DAMP at 0.1 s; returns the frozen true pose too."""
    sim, clock = _enabled_sim(tau_ff_nm=np.arange(1.0, 7.0))
    sim.command_position(_Q_TARGET, _zeros(), np.arange(1.0, 7.0))
    clock.t_s = 0.1
    sim.stop(StopBehaviour.DAMP)
    return sim, clock, sim.true_q_rad


@pytest.mark.parametrize(
    "leave_damp",
    [
        pytest.param(lambda sim: sim.stop(StopBehaviour.HOLD), id="hold"),
        pytest.param(lambda sim: sim.command_position(**_command_args()), id="command"),
        pytest.param(lambda sim: sim.enable(_zeros()), id="enable"),
    ],
)
def test_only_torque_off_leaves_damp(leave_damp: Callable[[SimArm], None]) -> None:
    # Follow-up MAJOR: neither snapping back to the old target nor holding a pose built from
    # live feedback is allowed, so HOLD, a command and enable are all refused while damped.
    sim, clock, frozen = _damped_sim()
    n_logged = len(sim.command_log)
    clock.t_s = 0.4
    with pytest.raises(RuntimeError):
        leave_damp(sim)
    assert len(sim.command_log) == n_logged
    assert sim.is_enabled

    # Still damped: it does not move toward any target and reports no torque.
    clock.t_s = 5.0
    np.testing.assert_array_equal(sim.true_q_rad, frozen)
    assert np.all(sim.read_state().torque_nm == 0.0)


def test_damp_again_while_damped_changes_nothing() -> None:
    sim, clock, frozen = _damped_sim()
    clock.t_s = 0.4
    sim.stop(StopBehaviour.DAMP)  # accepted, so logged like every accepted call
    assert [c.behaviour for c in sim.command_log[-2:]] == [StopBehaviour.DAMP] * 2
    assert sim.is_enabled
    clock.t_s = 5.0
    np.testing.assert_array_equal(sim.true_q_rad, frozen)
    with pytest.raises(RuntimeError):  # still damped
        sim.stop(StopBehaviour.HOLD)


def test_torque_off_leaves_damp_and_the_arm_can_be_enabled_again() -> None:
    sim, clock, frozen = _damped_sim()
    clock.t_s = 0.4
    sim.stop(StopBehaviour.TORQUE_OFF)
    assert not sim.is_enabled

    # The new enable holds the measured (frozen) pose, not the target from before DAMP.
    clock.t_s = 0.5
    sim.enable(_zeros())
    np.testing.assert_array_equal(sim.command_log[-1].q_rad, frozen)
    clock.t_s = 3.0
    np.testing.assert_allclose(sim.true_q_rad, frozen, rtol=0, atol=1e-15)

    # And it is no longer damped: HOLD and commands work again.
    sim.stop(StopBehaviour.HOLD)
    sim.command_position(_Q_START, _zeros(), _zeros())
    clock.t_s = 6.0
    np.testing.assert_allclose(sim.true_q_rad, _Q_START, rtol=0, atol=1e-9)


def test_torque_off_switches_the_motors_off_and_freezes_the_pose() -> None:
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), np.arange(1.0, 7.0))
    clock.t_s = 0.1
    sim.stop(StopBehaviour.TORQUE_OFF)
    assert not sim.is_enabled
    frozen = sim.true_q_rad

    entry = sim.command_log[-1]
    assert entry.behaviour is StopBehaviour.TORQUE_OFF
    assert entry.q_rad is None
    assert entry.dq_rad_s is None
    assert entry.tau_ff_nm is None

    clock.t_s = 5.0
    np.testing.assert_array_equal(sim.true_q_rad, frozen)
    with pytest.raises(RuntimeError):
        sim.command_position(**_command_args())
    for behaviour in (StopBehaviour.HOLD, StopBehaviour.DAMP):
        with pytest.raises(RuntimeError):
            sim.stop(behaviour)


def test_torque_off_is_allowed_when_the_motors_are_already_off_and_twice_in_a_row() -> None:
    sim, _ = _make_sim()
    sim.stop(StopBehaviour.TORQUE_OFF)
    sim.stop(StopBehaviour.TORQUE_OFF)
    assert not sim.is_enabled
    assert [c.behaviour for c in sim.command_log] == [StopBehaviour.TORQUE_OFF] * 2


def test_the_motors_can_be_enabled_again_after_torque_off_without_a_jump() -> None:
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    clock.t_s = 0.1
    sim.stop(StopBehaviour.TORQUE_OFF)
    frozen = sim.true_q_rad

    clock.t_s = 0.2
    sim.enable(_zeros())
    np.testing.assert_array_equal(sim.command_log[-1].q_rad, frozen)  # holds the measured pose
    clock.t_s = 3.0
    np.testing.assert_allclose(sim.true_q_rad, frozen, rtol=0, atol=1e-15)


def test_reported_torque_follows_the_feed_forward_and_the_motor_state() -> None:
    sim, clock = _make_sim()
    tau_enable = np.arange(1.0, 7.0)
    tau_command = np.array([6.0, 5.0, 4.0, 3.0, 2.0, 1.0])

    assert np.all(_read_frame(sim, clock, 0).torque_nm == 0.0)  # motors off

    _between_frames(clock, 0)
    sim.enable(tau_enable)
    np.testing.assert_array_equal(_read_frame(sim, clock, 1).torque_nm, tau_enable)

    _between_frames(clock, 1)
    sim.command_position(_zeros(), _zeros(), tau_command)
    np.testing.assert_array_equal(_read_frame(sim, clock, 2).torque_nm, tau_command)

    _between_frames(clock, 2)
    sim.stop(StopBehaviour.DAMP)
    assert np.all(_read_frame(sim, clock, 3).torque_nm == 0.0)

    _between_frames(clock, 3)
    sim.stop(StopBehaviour.TORQUE_OFF)  # the only way out of DAMP
    assert np.all(_read_frame(sim, clock, 4).torque_nm == 0.0)

    _between_frames(clock, 4)
    sim.enable(tau_enable)
    np.testing.assert_array_equal(_read_frame(sim, clock, 5).torque_nm, tau_enable)

    _between_frames(clock, 5)
    sim.command_position(_zeros(), _zeros(), tau_command)
    np.testing.assert_array_equal(_read_frame(sim, clock, 6).torque_nm, tau_command)

    _between_frames(clock, 6)
    sim.stop(StopBehaviour.TORQUE_OFF)
    assert np.all(_read_frame(sim, clock, 7).torque_nm == 0.0)


def test_command_log_is_an_immutable_record_of_accepted_calls() -> None:
    sim, clock = _make_sim()
    clock.t_s = 0.1
    sim.enable(_zeros())
    clock.t_s = 0.2
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    clock.t_s = 0.3
    sim.stop(StopBehaviour.HOLD)

    log = sim.command_log
    assert isinstance(log, tuple)
    assert [(c.kind, c.time_s) for c in log] == [("enable", 0.1), ("command", 0.2), ("stop", 0.3)]
    assert all(isinstance(c, SimCommand) for c in log)
    with pytest.raises(dataclasses.FrozenInstanceError):
        log[0].time_s = 9.0  # type: ignore[misc]
    sim.stop(StopBehaviour.DAMP)
    assert len(log) == 3  # an earlier snapshot is not changed by later calls
    assert len(sim.command_log) == 4


def test_true_q_rad_is_a_read_only_copy() -> None:
    sim, _ = _make_sim(q_rad=_Q_START)
    first = sim.true_q_rad
    assert not first.flags.writeable
    with pytest.raises(ValueError):
        first[0] = 1.0
    writeable = first.copy()
    writeable[:] = 9.0
    np.testing.assert_array_equal(sim.true_q_rad, _Q_START)


# --- refused enable and lost bus -----------------------------------------------------------


def test_refuse_next_enable_raises_once_and_leaves_no_motor_enabled() -> None:
    sim, clock = _ready_sim()
    sim.refuse_next_enable()
    with pytest.raises(ArmBackendError):
        sim.enable(_zeros())
    assert not sim.is_enabled
    assert sim.command_log == ()
    with pytest.raises(RuntimeError):
        sim.command_position(**_command_args())  # still off

    sim.enable(_zeros())  # the one after works
    assert sim.is_enabled
    assert len(sim.command_log) == 1
    clock.t_s = 1.0
    assert np.all(sim.read_state().seq >= 0)  # the sim still reads


def test_refuse_next_enable_does_not_hide_caller_errors() -> None:
    sim, _ = _enabled_sim()
    sim.refuse_next_enable()
    with pytest.raises(RuntimeError):  # already enabled: a caller error comes first
        sim.enable(_zeros())

    sim2, _ = _make_sim()
    sim2.refuse_next_enable()
    with pytest.raises(ValueError):  # bad arguments come first
        sim2.enable(np.full(N_JOINTS, np.nan))


def test_lose_bus_on_an_enabled_arm_fails_every_call_but_the_arm_keeps_its_last_command() -> None:
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    n_logged = len(sim.command_log)
    sim.lose_bus()

    with pytest.raises(ArmBackendError):
        sim.read_state()
    with pytest.raises(ArmBackendError):
        sim.command_position(**_command_args())
    for behaviour in StopBehaviour:
        with pytest.raises(ArmBackendError):
            sim.stop(behaviour)
    assert len(sim.command_log) == n_logged  # nothing was sent
    assert sim.is_enabled

    # The arm keeps doing what it was last told: it still goes to the last target.
    clock.t_s = 3.0
    np.testing.assert_allclose(sim.true_q_rad, _Q_TARGET, rtol=0, atol=1e-9)
    assert sim.is_enabled


def test_lose_bus_on_a_disabled_arm_fails_enable_read_and_torque_off() -> None:
    sim, _ = _make_sim()
    sim.lose_bus()
    with pytest.raises(ArmBackendError):
        sim.read_state()
    with pytest.raises(ArmBackendError):
        sim.enable(_zeros())
    with pytest.raises(ArmBackendError):  # TORQUE_OFF is allowed in every state, so it must try
        sim.stop(StopBehaviour.TORQUE_OFF)
    assert sim.command_log == ()
    assert not sim.is_enabled


def test_lose_bus_keeps_the_order_of_checks() -> None:
    sim, _ = _make_sim()
    sim.lose_bus()
    # Caller errors are reported before the bus failure.
    with pytest.raises(RuntimeError):
        sim.command_position(**_command_args())
    for behaviour in (StopBehaviour.HOLD, StopBehaviour.DAMP):
        with pytest.raises(RuntimeError):
            sim.stop(behaviour)
    with pytest.raises(TypeError):
        sim.stop("hold")  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        sim.enable(np.full(N_JOINTS, np.nan))

    sim2, _ = _enabled_sim()
    sim2.lose_bus()
    bad = _command_args()
    bad["tau_ff_nm"] = np.full(N_JOINTS, np.inf)
    with pytest.raises(ValueError):
        sim2.command_position(**bad)
    with pytest.raises(RuntimeError):
        sim2.enable(_zeros())  # already enabled

    # Damped, then the bus is lost: leaving DAMP the wrong way is still a caller error.
    sim3, _, _ = _damped_sim()
    sim3.lose_bus()
    with pytest.raises(ValueError):
        sim3.command_position(**bad)
    with pytest.raises(RuntimeError):
        sim3.command_position(**_command_args())
    with pytest.raises(RuntimeError):
        sim3.stop(StopBehaviour.HOLD)
    with pytest.raises(ArmBackendError):
        sim3.stop(StopBehaviour.DAMP)
    with pytest.raises(ArmBackendError):
        sim3.stop(StopBehaviour.TORQUE_OFF)


# --- Injected faults ---------------------------------------------------------------------------


@pytest.mark.parametrize("temp_c", [75.0, 90.0, 125.0])
@pytest.mark.parametrize("joint", range(1, N_JOINTS + 1))
def test_a_temperature_shows_on_that_motor_only(joint: int, temp_c: float) -> None:
    sim, clock = _make_sim()
    _read_frame(sim, clock, 0)
    _between_frames(clock, 0)
    sim.set_temperature_c(joint, temp_c)
    state = _read_frame(sim, clock, 1)

    expected = np.full(N_JOINTS, _START_TEMP_C)
    expected[joint - 1] = temp_c
    np.testing.assert_array_equal(state.temp_c, expected)
    assert np.all(state.fault_flags == 0)  # a temperature is not a fault flag


def test_a_temperature_can_be_set_back_down() -> None:
    sim, clock = _make_sim()
    sim.set_temperature_c(2, 90.0)
    assert _read_frame(sim, clock, 0).temp_c[1] == 90.0
    _between_frames(clock, 0)
    sim.set_temperature_c(2, 55.0)
    assert _read_frame(sim, clock, 1).temp_c[1] == 55.0


def test_faults_set_at_t0_appear_in_frame_zero() -> None:
    sim, clock = _make_sim()  # the clock still reads t0
    sim.set_temperature_c(1, 90.0)
    sim.set_fault_flags(3, 5)
    sim.inject_implausible(5, 0.25)
    state = _read_frame(sim, clock, 0)
    assert np.all(state.seq == 0)
    assert state.temp_c[0] == 90.0
    assert state.fault_flags[2] == 5
    assert state.q_rad[4] == pytest.approx(0.25)


def test_a_fault_set_while_a_frame_is_in_flight_shows_in_the_next_frame_only() -> None:
    sim, clock = _make_sim()
    _read_frame(sim, clock, 0)

    # Frame 1 is sampled at 0.020 and arrives at 0.022; the fault is set at 0.021, in between.
    clock.t_s = 0.021
    sim.set_temperature_c(1, 90.0)
    sim.set_fault_flags(2, 1)
    clock.t_s = 0.0225
    in_flight = sim.read_state()
    assert np.all(in_flight.seq == 1)
    assert in_flight.temp_c[0] == _START_TEMP_C
    assert in_flight.fault_flags[1] == 0

    state = _read_frame(sim, clock, 2)
    assert state.temp_c[0] == 90.0
    assert state.fault_flags[1] == 1


def test_a_command_sent_while_a_frame_is_in_flight_does_not_change_that_frame() -> None:
    sim, clock = _make_sim()
    clock.t_s = 0.005
    sim.enable(_zeros())
    sim.command_position(_Q_TARGET, _zeros(), _zeros())

    clock.t_s = 0.021  # frame 1 was sampled at 0.020 and is on its way
    sim.command_position(_zeros(), _zeros(), _zeros())
    clock.t_s = 0.0225
    state = sim.read_state()
    assert np.all(state.seq == 1)
    expected = _lagged_q(0.02, _zeros(), [(0.005, _Q_TARGET)], _TAU_S)
    np.testing.assert_allclose(state.q_rad, expected, rtol=0, atol=1e-12)


def _read_glitch_sequence(sim: SimArm, clock: _SetClock, offset: float, count: int) -> list[float]:
    """Read frames 0..9, inject after frame 4, and return joint 5's error in each frame."""
    errors = []
    for k in range(10):
        state = _read_frame(sim, clock, k)
        assert np.all(state.seq == k)
        # Only joint 5 is ever affected.
        others = np.delete(state.q_rad - _Q_START, 4)
        np.testing.assert_allclose(others, 0.0, atol=1e-15)
        errors.append(float(state.q_rad[4] - _Q_START[4]))
        if k == 4:
            sim.inject_implausible(5, offset, count=count)  # lands in frame 5 onwards
    return errors


def test_one_implausible_reading_is_a_single_frame() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    errors = _read_glitch_sequence(sim, clock, 0.0425, count=1)  # the 2026-12-11 glitch size
    expected = [0.0] * 5 + [0.0425] + [0.0] * 4
    np.testing.assert_allclose(errors, expected, rtol=0, atol=1e-15)


def test_two_consecutive_implausible_readings_are_two_frames_then_clean_again() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    errors = _read_glitch_sequence(sim, clock, -0.3, count=2)
    expected = [0.0] * 5 + [-0.3, -0.3] + [0.0] * 3
    np.testing.assert_allclose(errors, expected, rtol=0, atol=1e-15)


def test_an_implausible_nan_or_inf_reading_is_non_finite_for_one_frame() -> None:
    for offset in (math.nan, math.inf, -math.inf):
        sim, clock = _make_sim(q_rad=_Q_START)
        _between_frames(clock, 0)
        sim.inject_implausible(2, offset)
        bad = _read_frame(sim, clock, 1)
        assert not math.isfinite(bad.q_rad[1])
        assert np.all(np.isfinite(np.delete(bad.q_rad, 1)))
        clean = _read_frame(sim, clock, 2)
        assert np.all(np.isfinite(clean.q_rad))


def test_the_default_count_is_one_frame() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    _between_frames(clock, 0)
    sim.inject_implausible(1, 0.1)
    assert _read_frame(sim, clock, 1).q_rad[0] == pytest.approx(_Q_START[0] + 0.1)
    assert _read_frame(sim, clock, 2).q_rad[0] == pytest.approx(_Q_START[0])


def test_a_reader_that_skips_a_frame_can_miss_an_implausible_reading() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    _read_frame(sim, clock, 4)
    _between_frames(clock, 4)
    sim.inject_implausible(5, 0.0425)  # lands in frame 5
    state = _read_frame(sim, clock, 7)  # frames 5 and 6 are never read
    assert np.all(state.seq == 7)  # the sequence still counts them
    np.testing.assert_allclose(state.q_rad, _Q_START, rtol=0, atol=1e-15)
    assert _read_frame(sim, clock, 8).q_rad[4] == pytest.approx(_Q_START[4])  # and it is gone


def test_a_reader_that_skips_part_of_a_glitch_sees_only_its_remaining_frames() -> None:
    # Follow-up MINOR 3: five bad frames (1-5); frames 1 and 2 are never read, so a reader
    # that starts at frame 3 sees three bad frames, then frame 6 is clean.
    sim, clock = _make_sim(q_rad=_Q_START)
    _read_frame(sim, clock, 0)
    _between_frames(clock, 0)
    sim.inject_implausible(5, 0.1, count=5)
    errors = []
    for k in (3, 4, 5, 6):
        state = _read_frame(sim, clock, k)
        assert np.all(state.seq == k)
        errors.append(float(state.q_rad[4] - _Q_START[4]))
    np.testing.assert_allclose(errors, [0.1, 0.1, 0.1, 0.0], rtol=0, atol=1e-15)


def test_a_second_injection_queues_after_the_first() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    _between_frames(clock, 0)
    sim.inject_implausible(1, 0.1, count=1)
    sim.inject_implausible(1, 0.2, count=1)
    errors = [_read_frame(sim, clock, k).q_rad[0] - _Q_START[0] for k in (1, 2, 3)]
    np.testing.assert_allclose(errors, [0.1, 0.2, 0.0], rtol=0, atol=1e-15)


def test_a_fault_flag_shows_on_that_motor_until_it_is_cleared() -> None:
    sim, clock = _make_sim()
    _between_frames(clock, 0)
    sim.set_fault_flags(4, 0b101)
    expected = np.zeros(N_JOINTS, dtype=np.int64)
    expected[3] = 0b101
    for k in (1, 2):
        np.testing.assert_array_equal(_read_frame(sim, clock, k).fault_flags, expected)
    _between_frames(clock, 2)
    sim.set_fault_flags(4, 0)
    assert np.all(_read_frame(sim, clock, 3).fault_flags == 0)


def test_a_fault_flag_may_use_every_bit_of_an_int64() -> None:
    sim, clock = _make_sim()
    sim.set_fault_flags(6, 2**63 - 1)
    assert _read_frame(sim, clock, 0).fault_flags[5] == 2**63 - 1


@pytest.mark.parametrize(
    ("flags", "error"),
    [(-1, ValueError), (2**63, ValueError), (True, TypeError), (1.0, TypeError), ("1", TypeError)],
)
def test_set_fault_flags_refuses_bad_flags(flags: object, error: type[Exception]) -> None:
    sim, clock = _make_sim()
    with pytest.raises(error):
        sim.set_fault_flags(1, flags)
    assert np.all(_read_frame(sim, clock, 0).fault_flags == 0)


def test_a_jammed_joint_stays_still_while_the_others_move() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    sim.set_jammed(2, True)
    clock.t_s = _T_ENABLE_S
    sim.enable(_zeros())
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    clock.t_s = 3.0

    expected = _Q_TARGET.copy()
    expected[1] = _Q_START[1]
    np.testing.assert_allclose(sim.true_q_rad, expected, rtol=0, atol=1e-9)
    np.testing.assert_allclose(sim.read_state().q_rad, expected, rtol=0, atol=1e-9)
    assert sim.true_q_rad[1] == _Q_START[1]  # exactly still


def test_a_joint_jammed_during_a_move_stops_at_once_and_resumes_when_released() -> None:
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    clock.t_s = _T_ENABLE_S + 0.07
    sim.set_jammed(1, True)
    stuck = sim.true_q_rad[0]
    assert stuck == pytest.approx(_Q_TARGET[0] * (1.0 - math.exp(-0.07 / _TAU_S)), abs=1e-12)

    clock.t_s = 2.0
    assert sim.true_q_rad[0] == stuck
    assert sim.true_q_rad[1] == pytest.approx(_Q_TARGET[1], abs=1e-9)  # the others went on

    sim.set_jammed(1, False)
    clock.t_s = 4.0
    assert sim.true_q_rad[0] == pytest.approx(_Q_TARGET[0], abs=1e-9)


def test_a_paused_motor_has_a_stalled_sequence_and_a_growing_age() -> None:
    limits = load_limits()
    sim, clock = _make_sim()
    _read_frame(sim, clock, 3)
    _between_frames(clock, 3)
    sim.set_feedback_paused(4, True)

    clock.t_s = 0.3
    state = sim.read_state()
    others = np.delete(np.arange(N_JOINTS), 3)
    assert state.seq[3] == 3  # stopped at the last frame it sent
    assert state.age_s[3] == pytest.approx(0.3 - _arrival_time(3), abs=1e-12)
    assert state.age_s[3] > limits.feedback_age_max_s
    assert np.all(state.seq[others] == 14)  # the newest frame before 0.3 s is frame 14
    assert np.all(state.age_s[others] <= _PERIOD_S + 1e-9)

    clock.t_s = 0.6
    later = sim.read_state()
    assert later.seq[3] == 3
    assert later.age_s[3] > state.age_s[3]


def test_a_paused_motor_keeps_reporting_its_stale_angle() -> None:
    sim, clock = _enabled_sim()
    sim.command_position(_Q_TARGET, _zeros(), _zeros())
    state = _read_frame(sim, clock, 3)
    stale_q = state.q_rad[0]
    _between_frames(clock, 3)
    sim.set_feedback_paused(1, True)

    clock.t_s = 2.0
    later = sim.read_state()
    assert later.q_rad[0] == stale_q  # old data, with a large age, for the gate to judge
    assert sim.true_q_rad[0] == pytest.approx(_Q_TARGET[0], abs=1e-9)
    assert later.q_rad[1] == pytest.approx(_Q_TARGET[1], abs=1e-9)


def test_a_resumed_motor_continues_its_sequence_numbers() -> None:
    sim, clock = _make_sim()
    _read_frame(sim, clock, 3)
    _between_frames(clock, 3)
    sim.set_feedback_paused(4, True)
    clock.t_s = 0.505  # frames up to 25 were sampled; motor 4 sent none of 4..25
    sim.set_feedback_paused(4, False)

    state = _read_frame(sim, clock, 26)
    assert state.seq[3] == 4  # last + 1, not 26
    assert np.all(np.delete(state.seq, 3) == 26)
    assert state.age_s[3] == pytest.approx(_EPS_S, abs=1e-9)  # a fresh frame again


def test_a_motor_paused_from_the_start_never_sends_a_frame() -> None:
    sim, clock = _make_sim()
    sim.set_feedback_paused(2, True)
    state = _read_frame(sim, clock, 5)
    assert np.isinf(state.age_s[1])
    assert np.isnan(state.q_rad[1])
    assert np.isnan(state.torque_nm[1])
    assert np.isnan(state.temp_c[1])
    assert state.seq[1] == -1
    assert state.fault_flags[1] == 0
    others = np.delete(np.arange(N_JOINTS), 1)
    assert np.all(state.seq[others] == 5)
    assert np.all(np.isfinite(state.age_s[others]))


def test_a_paused_motor_does_not_use_up_a_pending_implausible_reading() -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    sim.set_feedback_paused(1, True)
    sim.inject_implausible(1, 0.4)
    clock.t_s = 0.31  # many frames pass, none from motor 1
    sim.read_state()
    sim.set_feedback_paused(1, False)
    # Frames sampled at 0.32 s (frame 16) and later are the first motor 1 sends.
    state = _read_frame(sim, clock, 16)
    assert state.q_rad[0] == pytest.approx(_Q_START[0] + 0.4)
    assert state.seq[0] == 0
    assert _read_frame(sim, clock, 17).q_rad[0] == pytest.approx(_Q_START[0])


# --- Injector argument checks -------------------------------------------------------------------

_INJECTORS = {
    "set_temperature_c": lambda sim, joint: sim.set_temperature_c(joint, 80.0),
    "inject_implausible": lambda sim, joint: sim.inject_implausible(joint, 0.1),
    "set_fault_flags": lambda sim, joint: sim.set_fault_flags(joint, 1),
    "set_jammed": lambda sim, joint: sim.set_jammed(joint, True),
    "set_feedback_paused": lambda sim, joint: sim.set_feedback_paused(joint, True),
}


@pytest.mark.parametrize("injector", _INJECTORS)
@pytest.mark.parametrize("joint", [0, 7, -1, 100])
def test_injectors_refuse_a_joint_outside_one_to_six(injector: str, joint: int) -> None:
    sim, clock = _make_sim()
    with pytest.raises(ValueError):
        _INJECTORS[injector](sim, joint)
    state = _read_frame(sim, clock, 0)  # nothing changed
    assert np.all(state.temp_c == _START_TEMP_C)
    assert np.all(state.fault_flags == 0)


@pytest.mark.parametrize("injector", _INJECTORS)
@pytest.mark.parametrize("joint", [True, 2.0, "2", None])
def test_injectors_refuse_a_joint_that_is_not_an_integer(injector: str, joint: object) -> None:
    sim, _ = _make_sim()
    with pytest.raises(TypeError):
        _INJECTORS[injector](sim, joint)


@pytest.mark.parametrize("injector", _INJECTORS)
def test_injectors_accept_numpy_integers_as_joint_numbers(injector: str) -> None:
    sim, _ = _make_sim()
    _INJECTORS[injector](sim, np.int64(3))


@pytest.mark.parametrize("bad_value", [math.nan, math.inf, -math.inf])
def test_set_temperature_refuses_non_finite_values(bad_value: float) -> None:
    sim, clock = _make_sim()
    with pytest.raises(ValueError):
        sim.set_temperature_c(1, bad_value)
    assert _read_frame(sim, clock, 0).temp_c[0] == _START_TEMP_C


@pytest.mark.parametrize("bad_value", [True, "80", None])
def test_set_temperature_refuses_non_real_values(bad_value: object) -> None:
    sim, _ = _make_sim()
    with pytest.raises(TypeError):
        sim.set_temperature_c(1, bad_value)


@pytest.mark.parametrize("bad_offset", [True, "0.1", None])
def test_inject_implausible_refuses_non_real_offsets(bad_offset: object) -> None:
    sim, _ = _make_sim()
    with pytest.raises(TypeError):
        sim.inject_implausible(1, bad_offset)


@pytest.mark.parametrize(
    ("count", "error"),
    [(0, ValueError), (-1, ValueError), (True, TypeError), (1.5, TypeError), ("2", TypeError)],
)
def test_inject_implausible_refuses_a_bad_count(count: object, error: type[Exception]) -> None:
    sim, clock = _make_sim(q_rad=_Q_START)
    with pytest.raises(error):
        sim.inject_implausible(1, 0.1, count=count)
    np.testing.assert_array_equal(_read_frame(sim, clock, 0).q_rad, _Q_START)


@pytest.mark.parametrize("injector", ["set_jammed", "set_feedback_paused"])
@pytest.mark.parametrize("bad_flag", [1, 0, "yes", None])
def test_jam_and_pause_need_a_real_bool(injector: str, bad_flag: object) -> None:
    sim, _ = _make_sim()
    with pytest.raises(TypeError):
        getattr(sim, injector)(1, bad_flag)
