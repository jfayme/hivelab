"""Unit, invariant, and boundary tests for ``hivelab.safety.gate``."""

import dataclasses
import math

import numpy as np
import pytest

from hivelab.arm.backend import FaultClass
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import fk_tcp, gravity_torque_nm, joint_origins_m
from hivelab.safety.gate import (
    SafetyViolation,
    check_path,
    check_target,
    check_waypoint,
    path_tool_speeds_m_s,
    tool_speed_m_s,
)
from hivelab.safety.limits import load_limits


def _zero_q() -> np.ndarray:
    return np.zeros(N_JOINTS, dtype=float)


def test_zero_pose_passes_check_target_with_real_limits() -> None:
    limits = load_limits()
    q_zero = _zero_q()
    check_target(q_zero, limits)


@pytest.mark.parametrize("joint_idx", range(N_JOINTS))
@pytest.mark.parametrize("bound_kind", ["min", "max"])
def test_joint_range_exact_bound_allowed_and_beyond_refused(
    joint_idx: int, bound_kind: str
) -> None:
    limits = load_limits()
    eps = 1e-9
    bound_field = "joint_position_min_rad" if bound_kind == "min" else "joint_position_max_rad"
    bound_array = getattr(limits, bound_field)

    # Exact bound may fail unrelated tool checks on some joints,
    # but must emit no joint-range reason.
    q_exact = _zero_q()
    q_exact[joint_idx] = bound_array[joint_idx]
    try:
        check_target(q_exact, limits)
    except SafetyViolation as exc:
        assert exc.fault_class is FaultClass.REFUSED
        assert not any(
            "joint_position_min_rad" in r or "joint_position_max_rad" in r for r in exc.reasons
        )

    q_beyond = _zero_q()
    q_beyond[joint_idx] = bound_array[joint_idx] + (-eps if bound_kind == "min" else eps)
    with pytest.raises(SafetyViolation) as exc_info:
        check_target(q_beyond, limits)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    reasons = exc_info.value.reasons
    assert any(f"joint{joint_idx + 1}" in r and bound_field in r for r in reasons), reasons


def test_tool_box_bounds_at_zero_pose_and_1e9_beyond() -> None:
    limits = load_limits()
    q_zero = _zero_q()
    tool_xyz = fk_tcp(q_zero)[:3, 3]
    eps = 1e-9

    # Move each task-space box boundary to the zero pose's coordinate (keeping D4 valid).
    cases = [
        ("task_space_x_min_m", {"task_space_x_min_m": float(tool_xyz[0])}, +eps),
        ("task_space_x_max_m", {"task_space_x_max_m": float(tool_xyz[0])}, -eps),
        ("task_space_y_min_m", {"task_space_y_min_m": float(tool_xyz[1])}, +eps),
        ("task_space_y_max_m", {"task_space_y_max_m": float(tool_xyz[1])}, -eps),
        ("task_space_z_min_m", {"task_space_z_min_m": float(tool_xyz[2])}, +eps),
        (
            "task_space_z_max_m",
            {"task_space_z_max_m": float(tool_xyz[2]), "park_z_clear_m": float(tool_xyz[2])},
            -eps,
        ),
    ]

    for field_name, at_pose_kwargs, delta in cases:
        limits_at = dataclasses.replace(limits, **at_pose_kwargs)
        check_target(q_zero, limits_at)

        beyond_kwargs = dict(at_pose_kwargs)
        beyond_kwargs[field_name] = at_pose_kwargs[field_name] + delta
        if "park_z_clear_m" in beyond_kwargs:
            beyond_kwargs["park_z_clear_m"] = beyond_kwargs[field_name]
        limits_beyond = dataclasses.replace(limits, **beyond_kwargs)
        with pytest.raises(SafetyViolation) as exc_info:
            check_target(q_zero, limits_beyond)
        assert exc_info.value.fault_class is FaultClass.REFUSED
        assert any(field_name in r for r in exc_info.value.reasons), exc_info.value.reasons


def test_tool_radius_bounds_at_zero_pose_and_1e9_beyond() -> None:
    limits = load_limits()
    q_zero = _zero_q()
    tool_xyz = fk_tcp(q_zero)[:3, 3]
    radius_m = math.hypot(float(tool_xyz[0]), float(tool_xyz[1]))
    eps = 1e-9

    for field_name, delta in [
        ("task_space_base_keepout_radius_m", +eps),
        ("task_space_reach_max_m", -eps),
    ]:
        limits_at = dataclasses.replace(limits, **{field_name: radius_m})
        check_target(q_zero, limits_at)

        limits_beyond = dataclasses.replace(limits, **{field_name: radius_m + delta})
        with pytest.raises(SafetyViolation) as exc_info:
            check_target(q_zero, limits_beyond)
        assert exc_info.value.fault_class is FaultClass.REFUSED
        assert any(field_name in r for r in exc_info.value.reasons), exc_info.value.reasons


def test_joint_floor_and_gravity_cap_at_zero_pose_and_1e9_beyond() -> None:
    limits = load_limits()
    q_zero = _zero_q()
    eps = 1e-9

    # Arm-clearance floor on joints 3-6 (rows 2..5).
    min_j3_j6_z = float(joint_origins_m(q_zero)[2:, 2].min())
    limits_floor_at = dataclasses.replace(limits, arm_clearance_joint_z_min_m=min_j3_j6_z)
    check_target(q_zero, limits_floor_at)

    limits_floor_beyond = dataclasses.replace(limits, arm_clearance_joint_z_min_m=min_j3_j6_z + eps)
    with pytest.raises(SafetyViolation) as exc_info:
        check_target(q_zero, limits_floor_beyond)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    assert any("arm_clearance_joint_z_min_m" in r for r in exc_info.value.reasons)

    # Gravity feed-forward cap on J3 (positive) and J6 (negative at zero pose).
    tau_zero = gravity_torque_nm(q_zero)
    for joint_idx, joint_name in [(2, "joint3"), (5, "joint6")]:
        cap_at = limits.joint_gravity_ff_max_nm.copy()
        cap_at[joint_idx] = abs(float(tau_zero[joint_idx]))
        check_target(q_zero, dataclasses.replace(limits, joint_gravity_ff_max_nm=cap_at))

        cap_beyond = limits.joint_gravity_ff_max_nm.copy()
        cap_beyond[joint_idx] = abs(float(tau_zero[joint_idx])) - eps
        with pytest.raises(SafetyViolation) as exc_info:
            check_target(q_zero, dataclasses.replace(limits, joint_gravity_ff_max_nm=cap_beyond))
        assert exc_info.value.fault_class is FaultClass.REFUSED
        reasons = exc_info.value.reasons
        assert any(joint_name in r and "joint_gravity_ff_max_nm" in r for r in reasons), reasons


def test_seeded_pose_with_tool_valid_and_joint4_below_floor_is_refused() -> None:
    limits = load_limits()
    rng = np.random.default_rng(0)

    # Search deterministically inside joint ranges for a pose where tool checks pass
    # (box, radius) and gravity is in caps, while joint 4 dips below arm_clearance_joint_z_min_m.
    found_q: np.ndarray | None = None
    for _ in range(50_000):
        q = rng.uniform(limits.joint_position_min_rad, limits.joint_position_max_rad)
        tool_xyz = fk_tcp(q)[:3, 3]
        in_box = (
            limits.task_space_x_min_m <= tool_xyz[0] <= limits.task_space_x_max_m
            and limits.task_space_y_min_m <= tool_xyz[1] <= limits.task_space_y_max_m
            and limits.task_space_z_min_m <= tool_xyz[2] <= limits.task_space_z_max_m
        )
        if not in_box:
            continue
        radius = math.hypot(float(tool_xyz[0]), float(tool_xyz[1]))
        if not (limits.task_space_base_keepout_radius_m <= radius <= limits.task_space_reach_max_m):
            continue
        j4_z = float(joint_origins_m(q)[3, 2])
        if j4_z < limits.arm_clearance_joint_z_min_m:
            found_q = q
            break

    assert found_q is not None, "expected seeded search to find a low-joint-4 pose"
    with pytest.raises(SafetyViolation) as exc_info:
        check_target(found_q, limits)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    reasons = exc_info.value.reasons
    assert any("joint4" in r and "arm_clearance_joint_z_min_m" in r for r in reasons), reasons


def test_check_waypoint_hold_passes() -> None:
    limits = load_limits()
    q_zero = _zero_q()
    dq_zero = _zero_q()
    check_waypoint(q_zero, dq_zero, q_zero, dq_zero, 0.02, limits)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_check_waypoint_commanded_speed_boundary(sign: float) -> None:
    limits = load_limits()
    dt_s = 0.02
    eps = 1e-9
    v_cap = float(limits.joint_velocity_max_rad_s[0])

    q_zero = _zero_q()
    dq_prev = _zero_q()
    dq_prev[0] = sign * v_cap

    dq_at = _zero_q()
    dq_at[0] = sign * v_cap
    check_waypoint(q_zero, dq_prev, q_zero, dq_at, dt_s, limits)

    dq_over = _zero_q()
    dq_over[0] = sign * (v_cap + eps)
    with pytest.raises(SafetyViolation) as exc_info:
        check_waypoint(q_zero, dq_prev, q_zero, dq_over, dt_s, limits)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    reasons = exc_info.value.reasons
    assert any("commanded speed" in r and "joint_velocity_max_rad_s" in r for r in reasons), reasons


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_check_waypoint_step_speed_boundary(sign: float) -> None:
    limits = load_limits()
    dt_s = 0.02
    eps = 1e-9
    v_cap = float(limits.joint_velocity_max_rad_s[0])

    q_prev = _zero_q()
    dq_zero = _zero_q()

    # Keep step speed at v_cap with dq = 0 (accel = 0, tool speed < task_space_tcp_speed_max).
    q_at = _zero_q()
    q_at[0] = sign * v_cap * dt_s
    check_waypoint(q_prev, dq_zero, q_at, dq_zero, dt_s, limits)

    q_over = _zero_q()
    q_over[0] = sign * (v_cap + eps) * dt_s
    with pytest.raises(SafetyViolation) as exc_info:
        check_waypoint(q_prev, dq_zero, q_over, dq_zero, dt_s, limits)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    reasons = exc_info.value.reasons
    assert any("step speed" in r and "joint_velocity_max_rad_s" in r for r in reasons), reasons


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_check_waypoint_acceleration_boundary(sign: float) -> None:
    limits = load_limits()
    dt_s = 0.02
    eps = 1e-9
    a_cap = float(limits.joint_acceleration_max_rad_s2[0])

    q_zero = _zero_q()
    dq_prev = _zero_q()

    dq_at = _zero_q()
    dq_at[0] = sign * a_cap * dt_s
    check_waypoint(q_zero, dq_prev, q_zero, dq_at, dt_s, limits)

    dq_over = _zero_q()
    dq_over[0] = sign * (a_cap + eps) * dt_s
    with pytest.raises(SafetyViolation) as exc_info:
        check_waypoint(q_zero, dq_prev, q_zero, dq_over, dt_s, limits)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    reasons = exc_info.value.reasons
    assert any("acceleration" in r and "joint_acceleration_max_rad_s2" in r for r in reasons), (
        reasons
    )


def test_check_waypoint_tool_speed_boundary() -> None:
    limits = load_limits()
    dt_s = 0.02
    eps = 1e-9
    theta_rad = 0.005  # q_step / dt = 0.25 rad/s, below joint_velocity_max_rad_s

    q_prev = _zero_q()
    q_next = _zero_q()
    q_next[0] = theta_rad
    dq = _zero_q()
    dq[0] = theta_rad / dt_s

    speed = tool_speed_m_s(q_prev, q_next, dt_s)
    limits_at = dataclasses.replace(limits, task_space_tcp_speed_max_m_s=speed)
    check_waypoint(q_prev, dq, q_next, dq, dt_s, limits_at)

    limits_over = dataclasses.replace(limits, task_space_tcp_speed_max_m_s=speed - eps)
    with pytest.raises(SafetyViolation) as exc_info:
        check_waypoint(q_prev, dq, q_next, dq, dt_s, limits_over)
    assert exc_info.value.fault_class is FaultClass.REFUSED
    reasons = exc_info.value.reasons
    assert any("tool speed" in r and "task_space_tcp_speed_max_m_s" in r for r in reasons), reasons


@pytest.mark.parametrize("theta_rad", [0.005, 0.2, -0.15])
def test_tool_speed_m_s_matches_exact_joint1_chord_formula(theta_rad: float) -> None:
    dt_s = 0.02
    q_prev = np.array([0.1, 0.5, 1.0, -0.3, 0.4, -0.2], dtype=float)
    q_next = q_prev.copy()
    q_next[0] += theta_rad

    # Turning joint 1 moves the tool along a horizontal circle around joint 1's axis.
    j1_xy_m = joint_origins_m(q_prev)[0, :2]
    tcp_xy_m = fk_tcp(q_prev)[:2, 3]
    radius_m = float(np.hypot(*(tcp_xy_m - j1_xy_m)))
    expected_m_s = 2.0 * radius_m * abs(math.sin(theta_rad / 2.0)) / dt_s

    assert tool_speed_m_s(q_prev, q_next, dt_s) == pytest.approx(expected_m_s, abs=1e-9, rel=0.0)


def test_multiple_violations_are_aggregated_into_one_error() -> None:
    limits = load_limits()

    # Two broken target checks.
    q_bad = _zero_q()
    q_bad[0] = limits.joint_position_max_rad[0] + 0.1
    q_bad[1] = limits.joint_position_min_rad[1] - 0.1
    with pytest.raises(SafetyViolation) as exc_target:
        check_target(q_bad, limits)
    assert len(exc_target.value.reasons) >= 2
    assert any("joint1" in r and "joint_position_max_rad" in r for r in exc_target.value.reasons)
    assert any("joint2" in r and "joint_position_min_rad" in r for r in exc_target.value.reasons)

    # Target failure + speed failure in one check_waypoint call.
    q_prev = _zero_q()
    dq_prev = _zero_q()
    dq_bad = _zero_q()
    dq_bad[0] = limits.joint_velocity_max_rad_s[0] + 0.1
    with pytest.raises(SafetyViolation) as exc_wp:
        check_waypoint(q_prev, dq_prev, q_bad, dq_bad, 0.02, limits)
    assert exc_wp.value.fault_class is FaultClass.REFUSED
    assert any("joint_position_max_rad" in r for r in exc_wp.value.reasons)
    assert any("commanded speed" in r for r in exc_wp.value.reasons)


def test_safety_violation_validates_reasons_and_fault_class() -> None:
    for bad_empty in ([], [""], ["ok", "   "]):
        with pytest.raises(ValueError):
            SafetyViolation(bad_empty, FaultClass.REFUSED)
    for bad_reasons in ("stale feedback", b"stale", ["ok", 3]):
        with pytest.raises(TypeError):
            SafetyViolation(bad_reasons, FaultClass.REFUSED)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        SafetyViolation(["bad"], "refused")  # type: ignore[arg-type]

    for valid_reasons in (("one", "two"), ["one", "two"], (r for r in ("one", "two"))):
        exc = SafetyViolation(valid_reasons, FaultClass.REFUSED)
        assert exc.reasons == ("one", "two")
        assert exc.fault_class is FaultClass.REFUSED


@pytest.mark.parametrize("bad_limits", [None, {"joint_velocity_max_rad_s": 0.35}])
def test_non_robot_limits_raises_type_error(bad_limits: object) -> None:
    q_ok = _zero_q()
    with pytest.raises(TypeError):
        check_target(q_ok, bad_limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        check_waypoint(q_ok, q_ok, q_ok, q_ok, 0.02, bad_limits)  # type: ignore[arg-type]


@pytest.mark.parametrize("bad_val", [np.nan, np.inf, -np.inf])
def test_non_finite_q_or_dq_raises_safety_violation(bad_val: float) -> None:
    limits = load_limits()
    q_bad = _zero_q()
    q_bad[2] = bad_val

    with pytest.raises(SafetyViolation) as exc_target:
        check_target(q_bad, limits)
    assert exc_target.value.fault_class is FaultClass.REFUSED

    q_ok = _zero_q()
    dq_bad = _zero_q()
    dq_bad[1] = bad_val
    for args in [
        (q_bad, q_ok, q_ok, q_ok),
        (q_ok, dq_bad, q_ok, q_ok),
        (q_ok, q_ok, q_bad, q_ok),
        (q_ok, q_ok, q_ok, dq_bad),
    ]:
        with pytest.raises(SafetyViolation) as exc_wp:
            check_waypoint(*args, 0.02, limits)
        assert exc_wp.value.fault_class is FaultClass.REFUSED


@pytest.mark.parametrize("bad_shape", [(5,), (7,), (6, 1)])
def test_wrong_shape_raises_value_error(bad_shape: tuple[int, ...]) -> None:
    limits = load_limits()
    bad = np.zeros(bad_shape, dtype=float)
    q_ok = _zero_q()

    with pytest.raises(ValueError):
        check_target(bad, limits)
    with pytest.raises(ValueError):
        tool_speed_m_s(bad, q_ok, 0.02)
    with pytest.raises(ValueError):
        tool_speed_m_s(q_ok, bad, 0.02)
    for idx in range(4):
        args = [q_ok, q_ok, q_ok, q_ok]
        args[idx] = bad
        with pytest.raises(ValueError):
            check_waypoint(*args, 0.02, limits)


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
        check_target(bad_array, limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        tool_speed_m_s(bad_array, q_ok, 0.02)  # type: ignore[arg-type]
    for idx in range(4):
        args: list[object] = [q_ok, q_ok, q_ok, q_ok]
        args[idx] = bad_array
        with pytest.raises(TypeError):
            check_waypoint(*args, 0.02, limits)  # type: ignore[arg-type]


@pytest.mark.parametrize("bad_dt", [0.0, -0.02, float("nan"), float("inf"), float("-inf")])
def test_invalid_dt_raises_value_error(bad_dt: float) -> None:
    limits = load_limits()
    q_ok = _zero_q()

    with pytest.raises(ValueError):
        check_waypoint(q_ok, q_ok, q_ok, q_ok, bad_dt, limits)
    with pytest.raises(ValueError):
        tool_speed_m_s(q_ok, q_ok, bad_dt)


@pytest.mark.parametrize("bad_dt", [True, False, np.bool_(True), "0.02", None])
def test_bool_or_non_real_dt_raises_type_error(bad_dt: object) -> None:
    limits = load_limits()
    q_ok = _zero_q()

    with pytest.raises(TypeError):
        check_waypoint(q_ok, q_ok, q_ok, q_ok, bad_dt, limits)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        tool_speed_m_s(q_ok, q_ok, bad_dt)  # type: ignore[arg-type]


@pytest.mark.parametrize("bad_val", [np.nan, np.inf, -np.inf])
def test_tool_speed_m_s_non_finite_q_raises_value_error(bad_val: float) -> None:
    q_ok = _zero_q()
    q_bad = _zero_q()
    q_bad[0] = bad_val

    with pytest.raises(ValueError):
        tool_speed_m_s(q_bad, q_ok, 0.02)
    with pytest.raises(ValueError):
        tool_speed_m_s(q_ok, q_bad, 0.02)


def test_inputs_are_unchanged_after_calls() -> None:
    limits = load_limits()
    q_prev = np.array([0.0, 0.1, 0.2, 0.0, 0.0, 0.0], dtype=float)
    dq_prev = np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    q_next = np.array([0.001, 0.1, 0.2, 0.0, 0.0, 0.0], dtype=float)
    dq_next = np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

    originals = [arr.copy() for arr in (q_prev, dq_prev, q_next, dq_next)]

    check_target(q_next, limits)
    assert tool_speed_m_s(q_prev, q_next, 0.02) >= 0.0
    check_waypoint(q_prev, dq_prev, q_next, dq_next, 0.02, limits)

    for arr, orig in zip((q_prev, dq_prev, q_next, dq_next), originals, strict=True):
        np.testing.assert_array_equal(arr, orig)


def test_path_tool_speeds_m_s_matches_tool_speed_m_s() -> None:
    """Single-pass path_tool_speeds_m_s agrees exactly with consecutive tool_speed_m_s calls."""
    q_start = _zero_q()
    path = np.array(
        [
            [0.05, 0.02, 0.01, 0.0, 0.0, 0.0],
            [0.12, 0.06, 0.04, 0.01, -0.01, 0.02],
            [0.20, 0.11, 0.09, 0.02, -0.03, 0.04],
        ],
        dtype=float,
    )
    speeds = path_tool_speeds_m_s(q_start, path, 0.02)
    expected = [
        tool_speed_m_s(q_start, path[0], 0.02),
        tool_speed_m_s(path[0], path[1], 0.02),
        tool_speed_m_s(path[1], path[2], 0.02),
    ]
    assert speeds == expected
    assert path_tool_speeds_m_s(q_start, np.empty((0, N_JOINTS)), 0.02) == []


def test_path_tool_speeds_and_check_path_reject_malformed_shapes() -> None:
    """path_tool_speeds_m_s and check_path require (N, 6) even for empty paths (MINOR 3)."""
    limits = load_limits()
    q_start = _zero_q()
    dq_start = _zero_q()
    empty_ok = np.empty((0, N_JOINTS), dtype=float)

    check_path(q_start, dq_start, empty_ok, empty_ok, CONTROL_PERIOD_S, limits)

    for bad_path in (np.empty((0, 5)), np.empty((0,)), np.zeros(N_JOINTS), np.empty((0, 6, 1))):
        with pytest.raises(ValueError):
            path_tool_speeds_m_s(q_start, bad_path, CONTROL_PERIOD_S)
        with pytest.raises(ValueError):
            check_path(q_start, dq_start, bad_path, empty_ok, CONTROL_PERIOD_S, limits)
        with pytest.raises(ValueError):
            check_path(q_start, dq_start, empty_ok, bad_path, CONTROL_PERIOD_S, limits)

    # Mismatched q_path vs dq_path lengths, bad limits, and bad dt_s are refused.
    with pytest.raises(ValueError):
        check_path(
            q_start, dq_start, np.zeros((2, N_JOINTS)), np.zeros((3, N_JOINTS)), 0.02, limits
        )
    with pytest.raises(TypeError):
        check_path(q_start, dq_start, empty_ok, empty_ok, 0.02, "not_limits")  # type: ignore[arg-type]
    for bad_dt in (0.0, -0.02, math.nan, math.inf):
        with pytest.raises(ValueError):
            check_path(q_start, dq_start, empty_ok, empty_ok, bad_dt, limits)


def test_check_path_matches_per_step_check_waypoint_bit_for_bit() -> None:
    """check_path agrees identically with per-step check_waypoint across passing and bad paths."""
    limits = load_limits()
    q_zero = _zero_q()
    q_pose_a = np.array([0.4, 0.25, 0.25, 0.1, -0.1, 0.2], dtype=float)
    q_plan, dq_plan = min_jerk_trajectory(q_zero, q_pose_a, limits)

    # Build a diverse suite: passing path, empty path, mid-path jump (after passing steps so
    # reused tool_prev_m feeds the tool speed), commanded overspeed, out-of-range target,
    # non-finite start, and non-finite mid-path row.
    q_mid_jump = q_plan[:10].copy()
    dq_mid_jump = dq_plan[:10].copy()
    q_mid_jump[6] = q_mid_jump[5] + np.array([0.15, 0.15, 0.15, 0.0, 0.0, 0.0])

    q_mid_dq = q_plan[:8].copy()
    dq_mid_dq = dq_plan[:8].copy()
    dq_mid_dq[4, 1] = float(limits.joint_velocity_max_rad_s[1]) + 0.2

    q_mid_nan = q_plan[:6].copy()
    dq_mid_nan = dq_plan[:6].copy()
    q_mid_nan[3, 2] = math.nan

    q_start_nan = q_zero.copy()
    q_start_nan[0] = math.inf

    cases = [
        ("passing_plan", q_zero, q_zero, q_plan, dq_plan),
        ("empty_path", q_zero, q_zero, np.empty((0, N_JOINTS)), np.empty((0, N_JOINTS))),
        ("mid_path_jump_tool_speed", q_zero, q_zero, q_mid_jump, dq_mid_jump),
        ("mid_path_overspeed", q_zero, q_zero, q_mid_dq, dq_mid_dq),
        ("mid_path_nan", q_zero, q_zero, q_mid_nan, dq_mid_nan),
        ("non_finite_start", q_start_nan, q_zero, q_plan[:3], dq_plan[:3]),
        (
            "non_finite_dq_start",
            q_zero,
            np.array([0.0, -math.inf, 0, 0, 0, 0]),
            q_plan[:3],
            dq_plan[:3],
        ),
    ]

    for label, qs, dqs, qp, dqp in cases:
        # Reference: step-by-step check_waypoint with move_joints's waypoint prefix.
        ref_exc: SafetyViolation | None = None
        n = len(qp)
        for i in range(n):
            q_prev = qs if i == 0 else qp[i - 1]
            dq_prev = dqs if i == 0 else dqp[i - 1]
            try:
                check_waypoint(q_prev, dq_prev, qp[i], dqp[i], CONTROL_PERIOD_S, limits)
            except SafetyViolation as refusal:
                ref_exc = SafetyViolation(
                    [f"waypoint {i + 1} of {n}: {r}" for r in refusal.reasons], refusal.fault_class
                )
                break

        got_exc: SafetyViolation | None = None
        try:
            check_path(qs, dqs, qp, dqp, CONTROL_PERIOD_S, limits)
        except SafetyViolation as refusal:
            got_exc = refusal

        if ref_exc is None:
            assert got_exc is None, f"{label}: expected pass, got {got_exc}"
        else:
            assert got_exc is not None, f"{label}: expected refusal {ref_exc}, got pass"
            assert got_exc.fault_class is ref_exc.fault_class
            assert got_exc.reasons == ref_exc.reasons
            assert str(got_exc) == str(ref_exc)
