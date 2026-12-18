"""Unit, invariant, and known-answer tests for ``hivelab.robot.model``."""

import csv
import hashlib
import re
from pathlib import Path

import numpy as np
import pytest
from hypothesis import given, settings
from hypothesis import strategies as st
from hypothesis.extra.numpy import arrays

from hivelab.constants import GRAVITY_M_S2, JOINT_NAMES
from hivelab.robot.model import (
    URDF_PATH,
    fk_origins_gravity,
    fk_tcp,
    gravity_torque_nm,
    joint_origins_m,
)

_KNOWN_ANSWERS_DIR = Path(__file__).resolve().parent / "known_answers"
_Q_STRATEGY = arrays(
    dtype=float,
    shape=(len(JOINT_NAMES),),
    elements=st.floats(min_value=-np.pi, max_value=np.pi, allow_nan=False, allow_infinity=False),
)
_ANGLE_STRATEGY = st.floats(
    min_value=-np.pi,
    max_value=np.pi,
    allow_nan=False,
    allow_infinity=False,
)


def _load_csv_rows(filename: str) -> list[dict[str, str]]:
    with (_KNOWN_ANSWERS_DIR / filename).open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def test_gravity_torque_zero_pose_known_answers() -> None:
    """Verify zero-pose gravity torques against ``tests/known_answers/robot_gravity.csv``.

    Uses ``GRAVITY_M_S2 = 9.81`` (source: Pinocchio's default ``Model.gravity981``),
    matching the convention used to generate Seeed's known-answer torques.
    """
    assert GRAVITY_M_S2 == 9.81
    rows = [
        row
        for row in _load_csv_rows("robot_gravity.csv")
        if row["quantity"] == "gravity_torque_zero_pose"
    ]
    assert rows, "robot_gravity.csv has no gravity_torque_zero_pose rows"

    tau_nm = gravity_torque_nm(np.zeros(len(JOINT_NAMES)))
    for row in rows:
        assert row["unit"] == "N*m"
        joint_idx = JOINT_NAMES.index(row["input"])
        expected_nm = float(row["expected"])
        tol_nm = float(row["tolerance"])
        assert abs(tau_nm[joint_idx] - expected_nm) <= tol_nm


@given(q_rad=_Q_STRATEGY)
def test_vertical_axis_j1_zero_gravity_torque(q_rad: np.ndarray) -> None:
    # Joint 1 has rpy="0 0 0" in the URDF, so its axis stays exactly vertical.
    tau_nm = gravity_torque_nm(q_rad)
    assert abs(tau_nm[0]) <= 1e-9


def test_vertical_axis_j5_zero_pose_gravity_torque() -> None:
    # Joints 2 and 5 use 4-decimal -1.5708 (-pi/2) in the URDF, tilting J5 by ~7e-6 rad
    # and leaving ~4.3e-6 N*m at the zero pose, so a 1e-4 N*m bound applies here.
    tau_nm = gravity_torque_nm(np.zeros(len(JOINT_NAMES)))
    assert abs(tau_nm[4]) <= 1e-4


@given(q_rad=_Q_STRATEGY, new_q1_rad=_ANGLE_STRATEGY)
def test_gravity_torque_independent_of_joint1(q_rad: np.ndarray, new_q1_rad: float) -> None:
    q_shifted = q_rad.copy()
    q_shifted[0] = new_q1_rad
    np.testing.assert_allclose(
        gravity_torque_nm(q_shifted),
        gravity_torque_nm(q_rad),
        atol=1e-12,
        rtol=0.0,
    )


@given(q_rad=_Q_STRATEGY)
def test_fk_tcp_returns_valid_homogeneous_transform(q_rad: np.ndarray) -> None:
    t_base_tcp = fk_tcp(q_rad)
    assert t_base_tcp.shape == (4, 4)
    assert np.all(np.isfinite(t_base_tcp))

    rot = t_base_tcp[:3, :3]
    np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-12, rtol=0.0)
    assert np.isclose(np.linalg.det(rot), 1.0, atol=1e-12, rtol=0.0)
    np.testing.assert_allclose(t_base_tcp[3, :], [0.0, 0.0, 0.0, 1.0], atol=1e-12, rtol=0.0)


@given(q_rad=_Q_STRATEGY, new_q1_rad=_ANGLE_STRATEGY)
def test_joint1_rotates_tool_about_joint1_vertical_axis(
    q_rad: np.ndarray,
    new_q1_rad: float,
) -> None:
    # Joint 1's origin in base_link is offset by (-0.00034, -0.00099) m, so rotating q1
    # preserves tool z-height and radial distance from joint 1's vertical axis.
    q_shifted = q_rad.copy()
    q_shifted[0] = new_q1_rad

    t_before = fk_tcp(q_rad)
    t_after = fk_tcp(q_shifted)
    j1_xy = joint_origins_m(q_rad)[0, :2]

    r_before = float(np.hypot(*(t_before[:2, 3] - j1_xy)))
    r_after = float(np.hypot(*(t_after[:2, 3] - j1_xy)))
    assert np.isclose(t_after[2, 3], t_before[2, 3], atol=1e-12, rtol=0.0)
    assert np.isclose(r_after, r_before, atol=1e-12, rtol=0.0)


@given(q_rad=_Q_STRATEGY)
def test_rigid_tool_offset_from_joint6(q_rad: np.ndarray) -> None:
    def _tool_offset(q: np.ndarray) -> float:
        tcp_xyz_m = fk_tcp(q)[:3, 3]
        j6_xyz_m = joint_origins_m(q)[5]
        return float(np.linalg.norm(tcp_xyz_m - j6_xyz_m))

    zero_offset_m = _tool_offset(np.zeros(len(JOINT_NAMES)))
    assert zero_offset_m > 0.0
    assert np.isclose(_tool_offset(q_rad), zero_offset_m, atol=1e-12, rtol=0.0)


@settings(max_examples=50)
@given(q_rad=_Q_STRATEGY)
def test_joint_origins_order_and_chain_invariance(q_rad: np.ndarray) -> None:
    base_origins = joint_origins_m(q_rad)
    assert base_origins.shape == (len(JOINT_NAMES), 3)
    assert np.all(np.isfinite(base_origins))

    step_rad = 0.2
    for joint_idx in range(len(JOINT_NAMES)):
        q_perturbed = q_rad.copy()
        q_perturbed[joint_idx] += step_rad
        perturbed_origins = joint_origins_m(q_perturbed)
        displacements_m = np.linalg.norm(perturbed_origins - base_origins, axis=1)

        # Moving joint k cannot shift joints 1..k (rows 0..joint_idx) at any pose.
        assert np.all(displacements_m[: joint_idx + 1] <= 1e-12)


@pytest.mark.parametrize(
    "q_rad",
    [
        np.zeros(len(JOINT_NAMES)),
        np.array([0.3, 0.7, 1.1, -0.4, 0.5, -0.6]),
        np.array([-0.8, 1.2, 0.6, 0.7, -0.9, 1.0]),
    ],
)
def test_joint_origins_downstream_move_at_fixed_poses(q_rad: np.ndarray) -> None:
    # Check downstream motion at fixed non-singular poses where every origin k+1..6 sits
    # clearly off joint k's axis, avoiding the measure-zero random-pose flake risk.
    base_origins = joint_origins_m(q_rad)
    step_rad = 0.2
    for joint_idx in range(len(JOINT_NAMES) - 1):
        q_perturbed = q_rad.copy()
        q_perturbed[joint_idx] += step_rad
        perturbed_origins = joint_origins_m(q_perturbed)
        displacements_m = np.linalg.norm(perturbed_origins - base_origins, axis=1)

        assert np.all(displacements_m[: joint_idx + 1] <= 1e-12)
        assert np.all(displacements_m[joint_idx + 1 :] > 1e-6)


@given(q_rad=_Q_STRATEGY)
def test_joint_origins_rigid_link_lengths(q_rad: np.ndarray) -> None:
    zero_lengths_m = np.linalg.norm(
        np.diff(joint_origins_m(np.zeros(len(JOINT_NAMES))), axis=0),
        axis=1,
    )
    assert np.all(zero_lengths_m > 0.0)

    origins = joint_origins_m(q_rad)
    assert origins.shape == (len(JOINT_NAMES), 3)
    assert np.all(np.isfinite(origins))
    lengths_m = np.linalg.norm(np.diff(origins, axis=0), axis=1)
    np.testing.assert_allclose(lengths_m, zero_lengths_m, atol=1e-12, rtol=0.0)


def test_urdf_sha256_matches_source_md() -> None:
    # Read binary bytes so CRLF/LF differences never alter the upstream digest.
    actual_sha256 = hashlib.sha256(URDF_PATH.read_bytes()).hexdigest()
    source_text = (URDF_PATH.parent / "SOURCE.md").read_text(encoding="utf-8")
    match = re.search(r"\*\*sha256:\*\*\s*`([0-9a-f]{64})`", source_text)
    assert match is not None, "sha256 entry missing from SOURCE.md"
    assert actual_sha256 == match.group(1)


@pytest.mark.parametrize("func", [fk_tcp, joint_origins_m, gravity_torque_nm])
@pytest.mark.parametrize(
    "bad_q",
    [
        np.zeros(5),
        np.zeros((6, 1)),
        np.array([0.0, 0.0, np.nan, 0.0, 0.0, 0.0]),
        np.array([0.0, np.inf, 0.0, 0.0, 0.0, 0.0]),
        np.array([0.0, -np.inf, 0.0, 0.0, 0.0, 0.0]),
    ],
)
def test_invalid_q_raises_value_error(func, bad_q: np.ndarray) -> None:
    with pytest.raises(ValueError):
        func(bad_q)


@pytest.mark.parametrize("func", [fk_tcp, joint_origins_m, gravity_torque_nm])
@pytest.mark.parametrize(
    "bad_q",
    [
        [True, False, True, False, True, False],
        np.array([True, False, True, False, True, False], dtype=bool),
        ["0.5"] * len(JOINT_NAMES),
        np.array([0.0] * len(JOINT_NAMES), dtype=object),
    ],
)
def test_non_numeric_and_bool_q_raises_type_error(func, bad_q: object) -> None:
    with pytest.raises(TypeError):
        func(bad_q)


@pytest.mark.parametrize("func", [fk_tcp, joint_origins_m, gravity_torque_nm])
def test_integer_list_q_matches_float_zeros(func) -> None:
    np.testing.assert_array_equal(
        func([0] * len(JOINT_NAMES)),
        func(np.zeros(len(JOINT_NAMES))),
    )


def test_returned_arrays_are_fresh_copies() -> None:
    q_zero = np.zeros(len(JOINT_NAMES))
    t_tcp = fk_tcp(q_zero)
    origins = joint_origins_m(q_zero)
    tau = gravity_torque_nm(q_zero)

    t_tcp_orig = t_tcp.copy()
    origins_orig = origins.copy()
    tau_orig = tau.copy()

    t_tcp.fill(99.0)
    origins.fill(99.0)
    tau.fill(99.0)

    np.testing.assert_array_equal(fk_tcp(q_zero), t_tcp_orig)
    np.testing.assert_array_equal(joint_origins_m(q_zero), origins_orig)
    np.testing.assert_array_equal(gravity_torque_nm(q_zero), tau_orig)


def test_fk_tcp_known_answers() -> None:
    axis_by_quantity = {"tcp_x": 0, "tcp_y": 1, "tcp_z": 2}
    tcp_rows = [
        row for row in _load_csv_rows("robot_geometry.csv") if row["quantity"] in axis_by_quantity
    ]
    if not tcp_rows:
        pytest.skip("robot_geometry.csv has no TCP rows yet (added at Gate 3)")

    for row in tcp_rows:
        assert row["unit"] == "m"
        match = re.search(r"q=\[([^\]]+)\]", row["input"])
        assert match is not None, f"could not parse joint angles from {row['input']!r}"
        q_rad = np.array([float(v.strip()) for v in match.group(1).split(",")])
        t_base_tcp = fk_tcp(q_rad)
        axis_idx = axis_by_quantity[row["quantity"]]
        assert abs(t_base_tcp[axis_idx, 3] - float(row["expected"])) <= float(row["tolerance"])


def test_fk_origins_gravity_matches_individual_functions_and_returns_fresh_copies() -> None:
    """Single-pass fk_origins_gravity matches individual calls and isolates returned arrays."""
    rng = np.random.default_rng(42)
    for idx in range(25):
        q = np.zeros(len(JOINT_NAMES)) if idx == 0 else rng.uniform(-np.pi, np.pi, len(JOINT_NAMES))
        t_tcp, origins, tau = fk_origins_gravity(q)
        np.testing.assert_array_equal(t_tcp, fk_tcp(q))
        np.testing.assert_array_equal(origins, joint_origins_m(q))
        np.testing.assert_array_equal(tau, gravity_torque_nm(q))

    q_check = rng.uniform(-1.0, 1.0, len(JOINT_NAMES))
    t_tcp, origins, tau = fk_origins_gravity(q_check)
    t_orig, origins_orig, tau_orig = t_tcp.copy(), origins.copy(), tau.copy()
    t_tcp.fill(99.0)
    origins.fill(99.0)
    tau.fill(99.0)
    t2, origins2, tau2 = fk_origins_gravity(q_check)
    np.testing.assert_array_equal(t2, t_orig)
    np.testing.assert_array_equal(origins2, origins_orig)
    np.testing.assert_array_equal(tau2, tau_orig)
