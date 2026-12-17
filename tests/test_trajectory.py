"""Unit, invariant, and boundary tests for ``hivelab.motion.trajectory``."""

import dataclasses
import math

import numpy as np
import pytest

from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.safety.gate import SafetyViolation, check_target, check_waypoint, tool_speed_m_s
from hivelab.safety.limits import RobotLimits, load_limits

_C_VEL = 15.0 / 8.0
_C_ACC = 10.0 / math.sqrt(3.0)
_JOINT_CAP_GUARD = 1e-9


def _zero_q() -> np.ndarray:
    return np.zeros(N_JOINTS, dtype=float)


def _assert_all_waypoints_pass_gate(
    q_start: np.ndarray,
    q_traj: np.ndarray,
    dq_traj: np.ndarray,
    limits: RobotLimits,
) -> None:
    """Verify every consecutive transition from (q_start, 0) passes check_waypoint."""
    q_prev = q_start
    dq_prev = _zero_q()
    for q_next, dq_next in zip(q_traj, dq_traj, strict=True):
        check_waypoint(q_prev, dq_prev, q_next, dq_next, CONTROL_PERIOD_S, limits)
        q_prev = q_next
        dq_prev = dq_next


def _max_sampled_tool_speed_m_s(
    q_start: np.ndarray,
    q_goal: np.ndarray,
    n_cycles: int,
) -> float:
    """Compute peak 20 ms tool_speed_m_s along the D5 min-jerk waypoints for n_cycles."""
    delta_q = q_goal - q_start
    tau = np.arange(1, n_cycles + 1) / n_cycles
    s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    q = q_start + np.outer(s, delta_q)
    q[-1] = q_goal

    peak = 0.0
    prev = q_start
    for row in q:
        peak = max(peak, tool_speed_m_s(prev, row, CONTROL_PERIOD_S))
        prev = row
    return peak


def test_control_period_constant() -> None:
    assert CONTROL_PERIOD_S == 0.02


def test_outputs_shapes_read_only_exact_end_and_inputs_unchanged() -> None:
    limits = load_limits()
    # Pick start and goal whose straight joint path leaves q_start + (q_goal - q_start)
    # potentially differing by 1 ULP on non-zero offsets.
    q_start = np.array([0.1, 0.3, 0.4, -0.2, 0.15, -0.35], dtype=float)
    q_goal = np.array([-0.3, 0.9, 1.1, 0.4, -0.5, 0.25], dtype=float)
    start_orig = q_start.copy()
    goal_orig = q_goal.copy()

    q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, limits)

    assert q_traj.ndim == 2 and q_traj.shape[1] == N_JOINTS and q_traj.shape[0] > 1
    assert dq_traj.shape == q_traj.shape
    assert q_traj.dtype == np.float64
    assert dq_traj.dtype == np.float64
    assert not q_traj.flags.writeable
    assert not dq_traj.flags.writeable

    # Exact landing on q_goal and exact +0.0 velocity (no -0.0 on negative deltas).
    assert np.array_equal(q_traj[-1], q_goal)
    assert np.array_equal(dq_traj[-1], np.zeros(N_JOINTS, dtype=float))
    assert not np.any(np.signbit(dq_traj[-1]))

    # Inputs remain untouched.
    np.testing.assert_array_equal(q_start, start_orig)
    np.testing.assert_array_equal(q_goal, goal_orig)


def test_integer_list_inputs_match_float_arrays() -> None:
    limits = load_limits()
    q_start_list = [0, 0, 0, 0, 0, 0]
    q_goal_list = [1, 0, 0, 0, 0, 0]

    q_a, dq_a = min_jerk_trajectory(q_start_list, q_goal_list, limits)  # type: ignore[arg-type]
    q_b, dq_b = min_jerk_trajectory(_zero_q(), np.array(q_goal_list, dtype=float), limits)

    np.testing.assert_array_equal(q_a, q_b)
    np.testing.assert_array_equal(dq_a, dq_b)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_profile_matches_min_jerk_formula_and_even_midpoint(sign: float) -> None:
    limits = load_limits()
    # Make J1 set N = 200 (even) while all six joints move, so we check both the full
    # multi-joint polynomial and the exact midpoint identity at index N // 2 - 1.
    v_j1 = float(limits.joint_velocity_max_rad_s[0])
    dq_j1 = sign * 0.997 * v_j1 * (200 * CONTROL_PERIOD_S) / _C_VEL
    q_start = np.array([-0.15 * sign, 0.2, 0.5, -0.1, 0.25, -0.2], dtype=float)
    q_goal = q_start + np.array([dq_j1, 0.3, 0.4, -0.2, 0.15, -0.25], dtype=float)

    q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, limits)
    n_cycles = q_traj.shape[0]
    assert n_cycles == 200
    duration_s = n_cycles * CONTROL_PERIOD_S
    delta_q = q_goal - q_start

    tau = np.arange(1, n_cycles + 1, dtype=float) / n_cycles
    expected_q = q_start + np.outer(10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5, delta_q)
    expected_q[-1] = q_goal
    expected_dq = np.outer(30.0 * tau**2 * (1.0 - tau) ** 2, delta_q) / duration_s
    expected_dq[-1] = 0.0

    np.testing.assert_allclose(q_traj, expected_q, atol=1e-12, rtol=0.0)
    np.testing.assert_allclose(dq_traj, expected_dq, atol=1e-12, rtol=0.0)

    mid_idx = n_cycles // 2 - 1  # waypoint i = N / 2 is at index N / 2 - 1
    np.testing.assert_allclose(q_traj[mid_idx], 0.5 * (q_start + q_goal), atol=1e-12, rtol=0.0)
    np.testing.assert_allclose(
        dq_traj[mid_idx], (_C_VEL * delta_q) / duration_s, atol=1e-12, rtol=0.0
    )


def test_negative_displacement_mirrors_positive_move() -> None:
    limits = load_limits()
    q_a = np.array([0.4, 0.3, 0.6, -0.2, 0.3, -0.4], dtype=float)
    q_b = np.array([-0.5, 0.8, 1.2, 0.3, -0.2, 0.1], dtype=float)

    q_fwd, dq_fwd = min_jerk_trajectory(q_a, q_b, limits)
    q_rev, dq_rev = min_jerk_trajectory(q_b, q_a, limits)

    assert q_fwd.shape == q_rev.shape
    np.testing.assert_allclose(q_rev[:-1], q_fwd[-2::-1], atol=1e-12, rtol=0.0)
    np.testing.assert_allclose(dq_rev[:-1], -dq_fwd[-2::-1], atol=1e-12, rtol=0.0)
    assert np.array_equal(q_rev[-1], q_a)
    assert np.array_equal(dq_rev[-1], _zero_q()) and not np.any(np.signbit(dq_rev[-1]))


def test_seeded_moves_all_pass_check_waypoint() -> None:
    limits = load_limits()
    rng = np.random.default_rng(3)

    # Collect seeded moves whose straight joint path stays inside check_target:
    # at least one velocity-bound, one acceleration-bound, and one tool-bound move.
    vel_moves = 0
    acc_moves = 0
    tool_moves = 0
    v_cap = limits.joint_velocity_max_rad_s * (1.0 - _JOINT_CAP_GUARD)
    a_cap = limits.joint_acceleration_max_rad_s2 * (1.0 - _JOINT_CAP_GUARD)

    attempts = 0
    while (vel_moves < 3 or acc_moves < 3) and attempts < 400:
        attempts += 1
        # Mix local moves (often accel-bound) and larger moves (often velocity-bound).
        if attempts % 2 == 0:
            q_start = rng.uniform(limits.joint_position_min_rad, limits.joint_position_max_rad)
            q_goal = np.clip(
                q_start + rng.uniform(-0.25, 0.25, size=N_JOINTS),
                limits.joint_position_min_rad,
                limits.joint_position_max_rad,
            )
        else:
            q_start = rng.uniform(limits.joint_position_min_rad, limits.joint_position_max_rad)
            q_goal = rng.uniform(limits.joint_position_min_rad, limits.joint_position_max_rad)

        if np.array_equal(q_start, q_goal):
            continue

        try:
            check_target(q_start, limits)
            check_target(q_goal, limits)
        except SafetyViolation:
            continue

        q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, limits)
        try:
            for row in q_traj:
                check_target(row, limits)
        except SafetyViolation:
            # Straight joint paths may cross workspace boundaries (D4); skip those here.
            continue

        _assert_all_waypoints_pass_gate(q_start, q_traj, dq_traj, limits)

        # Classify which cap set N.
        dist = np.abs(q_goal - q_start)
        n_v = max(1, math.ceil(float(np.max(_C_VEL * dist / v_cap)) / CONTROL_PERIOD_S))
        n_a = max(1, math.ceil(float(np.max(np.sqrt(_C_ACC * dist / a_cap))) / CONTROL_PERIOD_S))
        n_cycles = q_traj.shape[0]
        if n_cycles > max(n_v, n_a):
            tool_moves += 1
        elif n_a > n_v:
            acc_moves += 1
        else:
            vel_moves += 1

    assert vel_moves >= 3 and acc_moves >= 3

    # Force a clean tool-bound move inside task-space bounds by lowering
    # task_space_tcp_speed_max_m_s via dataclasses.replace if random sampling missed one.
    if tool_moves == 0:
        q_start = np.array([-0.3, 0.2, 0.6, 0.0, 0.2, 0.0], dtype=float)
        q_goal = np.array([0.3, 0.5, 1.0, 0.0, -0.2, 0.0], dtype=float)
        tight_limits = dataclasses.replace(limits, task_space_tcp_speed_max_m_s=0.05)
        q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, tight_limits)
        _assert_all_waypoints_pass_gate(q_start, q_traj, dq_traj, tight_limits)
        tool_moves = 1

    assert tool_moves >= 1


def test_minimal_n_for_velocity_acceleration_and_tool_caps() -> None:
    limits = load_limits()
    v_cap = limits.joint_velocity_max_rad_s * (1.0 - _JOINT_CAP_GUARD)
    a_cap = limits.joint_acceleration_max_rad_s2 * (1.0 - _JOINT_CAP_GUARD)

    # 1. Velocity-bound move (|dq| > 0.402 rad on J1, safe inside task-space bounds).
    q_start = np.array([-0.4, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_goal_vel = np.array([0.4, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_vel, dq_vel = min_jerk_trajectory(q_start, q_goal_vel, limits)
    _assert_all_waypoints_pass_gate(q_start, q_vel, dq_vel, limits)
    n_vel = q_vel.shape[0]
    assert n_vel > 1
    t_shorter_vel = (n_vel - 1) * CONTROL_PERIOD_S
    assert float(_C_VEL * abs(q_goal_vel[0] - q_start[0]) / t_shorter_vel) > float(v_cap[0])

    # 2. Acceleration-bound move (|dq| < 0.402 rad on J1).
    q_zero = _zero_q()
    q_goal_acc = np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_acc, dq_acc = min_jerk_trajectory(q_zero, q_goal_acc, limits)
    _assert_all_waypoints_pass_gate(q_zero, q_acc, dq_acc, limits)
    n_acc = q_acc.shape[0]
    assert n_acc > 1
    t_shorter_acc = (n_acc - 1) * CONTROL_PERIOD_S
    assert float(_C_ACC * abs(q_goal_acc[0]) / t_shorter_acc**2) > float(a_cap[0])

    # 3. Tool-bound move (lower task_space_tcp_speed_max_m_s so tool speed exceeds joint N).
    q_goal_tool = np.array([0.5, 0.4, 0.8, 0.0, 0.0, 0.0], dtype=float)
    n_joint_only = min_jerk_trajectory(q_zero, q_goal_tool, limits)[0].shape[0]
    tool_limits = dataclasses.replace(limits, task_space_tcp_speed_max_m_s=0.04)
    q_tool, dq_tool = min_jerk_trajectory(q_zero, q_goal_tool, tool_limits)
    _assert_all_waypoints_pass_gate(q_zero, q_tool, dq_tool, tool_limits)
    n_tool = q_tool.shape[0]
    assert n_tool > n_joint_only
    assert (
        _max_sampled_tool_speed_m_s(q_zero, q_goal_tool, n_tool)
        <= tool_limits.task_space_tcp_speed_max_m_s
    )
    assert (
        _max_sampled_tool_speed_m_s(q_zero, q_goal_tool, n_tool - 1)
        > tool_limits.task_space_tcp_speed_max_m_s
    )


def test_per_joint_cap_governs_n_even_on_smaller_move() -> None:
    limits = load_limits()
    q_start = _zero_q()
    # Joint 1 moves 0.5 rad; joint 3 moves 0.3 rad, but we give joint 3 a tighter speed cap.
    q_goal = np.array([0.5, 0.0, 0.3, 0.0, 0.0, 0.0], dtype=float)

    v_max_custom = limits.joint_velocity_max_rad_s.copy()
    v_max_custom[2] = 0.08
    custom_limits = dataclasses.replace(limits, joint_velocity_max_rad_s=v_max_custom)

    q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, custom_limits)
    _assert_all_waypoints_pass_gate(q_start, q_traj, dq_traj, custom_limits)

    # Joint 3 alone sets N (and J1 alone would have planned far fewer cycles).
    n_j1_only = min_jerk_trajectory(
        q_start, np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float), custom_limits
    )[0].shape[0]
    n_j3_only = min_jerk_trajectory(
        q_start, np.array([0.0, 0.0, 0.3, 0.0, 0.0, 0.0], dtype=float), custom_limits
    )[0].shape[0]
    assert n_j3_only > n_j1_only
    assert q_traj.shape[0] == n_j3_only


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_guard_adds_one_cycle_when_velocity_peak_lands_on_cap(sign: float) -> None:
    limits = load_limits()
    n_exact = 200  # T = 4.00 s -> |dq| = 0.7467 rad > 0.402 rad (velocity-bound)
    v_cap_j1 = float(limits.joint_velocity_max_rad_s[0])
    dq_exact = sign * v_cap_j1 * (n_exact * CONTROL_PERIOD_S) / _C_VEL

    q_start = np.array([-0.5 * dq_exact, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_goal = np.array([0.5 * dq_exact, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

    q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, limits)
    assert q_traj.shape[0] == n_exact + 1
    _assert_all_waypoints_pass_gate(q_start, q_traj, dq_traj, limits)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_guard_adds_one_cycle_when_acceleration_peak_lands_on_cap(sign: float) -> None:
    limits = load_limits()
    n_exact = 20  # T = 0.40 s -> |dq| = 0.01386 rad < 0.402 rad (acceleration-bound)
    a_cap_j1 = float(limits.joint_acceleration_max_rad_s2[0])
    dq_exact = sign * a_cap_j1 * (n_exact * CONTROL_PERIOD_S) ** 2 / _C_ACC

    q_start = np.array([-0.5 * dq_exact, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_goal = np.array([0.5 * dq_exact, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

    q_traj, dq_traj = min_jerk_trajectory(q_start, q_goal, limits)
    assert q_traj.shape[0] == n_exact + 1
    _assert_all_waypoints_pass_gate(q_start, q_traj, dq_traj, limits)


def test_n_equals_1_tiny_move_and_tool_jump_from_n1() -> None:
    limits = load_limits()
    q_start = _zero_q()

    # Tiny non-zero displacement fits in 1 cycle and lands exactly at (q_goal, +0.0).
    q_tiny = np.array([1e-12, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_traj, dq_traj = min_jerk_trajectory(q_start, q_tiny, limits)
    assert q_traj.shape == (1, N_JOINTS)
    assert dq_traj.shape == (1, N_JOINTS)
    assert np.array_equal(q_traj[0], q_tiny)
    assert np.array_equal(dq_traj[0], _zero_q())
    _assert_all_waypoints_pass_gate(q_start, q_traj, dq_traj, limits)

    # Pre-check Note 1c: N_joint = 1 stretched aggressively by a very tight
    # task_space_tcp_speed_max_m_s.
    # For 3e-5 rad (~9e-6 m at zero pose tool radius), joint acceleration sets N_joint = 1.
    q_n1 = np.array([3e-5, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    assert min_jerk_trajectory(q_start, q_n1, limits)[0].shape[0] == 1
    tiny_tool_limits = dataclasses.replace(limits, task_space_tcp_speed_max_m_s=1e-5)
    q_stretched, dq_stretched = min_jerk_trajectory(q_start, q_n1, tiny_tool_limits)
    assert q_stretched.shape[0] > 1
    _assert_all_waypoints_pass_gate(q_start, q_stretched, dq_stretched, tiny_tool_limits)
    assert (
        _max_sampled_tool_speed_m_s(q_start, q_n1, q_stretched.shape[0] - 1)
        > tiny_tool_limits.task_space_tcp_speed_max_m_s
    )


def test_planner_does_not_check_task_space_d4() -> None:
    limits = load_limits()
    q_start = _zero_q()
    # Out-of-limits goal still produces a smooth trajectory (D4); the gate refuses it.
    q_out = np.array([limits.joint_position_max_rad[0] + 0.2, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_traj, dq_traj = min_jerk_trajectory(q_start, q_out, limits)
    assert q_traj.shape[0] > 1
    assert np.array_equal(q_traj[-1], q_out)
    with pytest.raises(SafetyViolation):
        check_target(q_traj[-1], limits)


def test_equal_start_and_goal_returns_empty_read_only_arrays() -> None:
    limits = load_limits()
    q_pose = np.array([0.1, -0.2, 0.3, -0.1, 0.05, 0.2], dtype=float)

    q_traj, dq_traj = min_jerk_trajectory(q_pose, q_pose.copy(), limits)

    assert q_traj.shape == (0, N_JOINTS)
    assert dq_traj.shape == (0, N_JOINTS)
    assert q_traj.dtype == np.float64
    assert dq_traj.dtype == np.float64
    assert not q_traj.flags.writeable
    assert not dq_traj.flags.writeable


@pytest.mark.parametrize("bad_shape", [(5,), (7,), (6, 1)])
def test_wrong_shape_raises_value_error(bad_shape: tuple[int, ...]) -> None:
    limits = load_limits()
    bad = np.zeros(bad_shape, dtype=float)
    q_ok = _zero_q()

    with pytest.raises(ValueError):
        min_jerk_trajectory(bad, q_ok, limits)
    with pytest.raises(ValueError):
        min_jerk_trajectory(q_ok, bad, limits)


@pytest.mark.parametrize(
    "bad_array",
    [
        [True] * N_JOINTS,
        np.array([True] * N_JOINTS, dtype=bool),
        ["0.0"] * N_JOINTS,
    ],
)
def test_bool_or_string_array_raises_type_error(bad_array: object) -> None:
    limits = load_limits()
    q_ok = _zero_q()

    with pytest.raises(TypeError):
        min_jerk_trajectory(bad_array, q_ok, limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        min_jerk_trajectory(q_ok, bad_array, limits)  # type: ignore[arg-type]


@pytest.mark.parametrize("bad_val", [np.nan, np.inf, -np.inf])
def test_non_finite_angles_raise_value_error(bad_val: float) -> None:
    limits = load_limits()
    q_ok = _zero_q()
    q_bad = _zero_q()
    q_bad[3] = bad_val

    with pytest.raises(ValueError):
        min_jerk_trajectory(q_bad, q_ok, limits)
    with pytest.raises(ValueError):
        min_jerk_trajectory(q_ok, q_bad, limits)


@pytest.mark.parametrize(
    "bad_limits", [None, "limits", {"joint_velocity_max_rad_s": 0.35}, object()]
)
def test_non_robot_limits_raises_type_error(bad_limits: object) -> None:
    q_ok = _zero_q()
    with pytest.raises(TypeError):
        min_jerk_trajectory(q_ok, q_ok, bad_limits)  # type: ignore[arg-type]
