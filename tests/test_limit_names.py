"""Limits are named by the space they act in (sub-plan 07p, D1-D4).

The expected values all come from ``robot_limits.csv``; only the names are checked here.
"""

import csv
import dataclasses
import re

import numpy as np
import pytest

from hivelab.constants import N_JOINTS
from hivelab.robot.model import fk_tcp
from hivelab.safety.gate import SafetyViolation, check_target, check_waypoint
from hivelab.safety.limits import LIMITS_PATH, RobotLimits, load_limits

# (new input, new quantity, old input, old quantity): the ten rows of sub-plan 07p, section 3.
_RENAMED_ROWS = [
    ("task_space", "x_min", "workspace", "x_min"),
    ("task_space", "x_max", "workspace", "x_max"),
    ("task_space", "y_min", "workspace", "y_min"),
    ("task_space", "y_max", "workspace", "y_max"),
    ("task_space", "z_min", "workspace", "z_min"),
    ("task_space", "z_max", "workspace", "z_max"),
    ("task_space", "reach_max", "workspace", "reach_max"),
    ("task_space", "base_keepout_radius", "workspace", "base_keepout_radius"),
    ("task_space", "tcp_speed_max", "tcp", "speed_max"),
    ("arm_clearance", "joint_z_min", "workspace", "joint_z_min"),
]

# Per-joint CSV quantities whose field gains the prefix "joint_" (D1).
_JOINT_SPACE_QUANTITIES = (
    "position_min",
    "position_max",
    "velocity_max",
    "acceleration_max",
    "gravity_ff_max",
)

# How a CSV unit is spelled at the end of a field name.
_UNIT_SUFFIX = {
    "rad": "rad",
    "rad/s": "rad_s",
    "rad/s^2": "rad_s2",
    "N*m": "nm",
    "m": "m",
    "m/s": "m_s",
}


@pytest.mark.parametrize(("new_input", "new_quantity", "old_input", "old_quantity"), _RENAMED_ROWS)
def test_loader_refuses_each_old_row_name(
    tmp_path, new_input: str, new_quantity: str, old_input: str, old_quantity: str
) -> None:
    # D4: no translation table. A copy of the real file with one row under its old name
    # must fail twice: the old name is unknown and the new one is missing.
    text = LIMITS_PATH.read_text(encoding="utf-8")
    new_start = f"\n{new_input},{new_quantity},"
    assert text.count(new_start) == 1
    path = tmp_path / "old_name.csv"
    path.write_text(text.replace(new_start, f"\n{old_input},{old_quantity},"), encoding="utf-8")

    with pytest.raises(ValueError) as exc_info:
        load_limits(path)

    message = str(exc_info.value)
    assert f"({old_input},{old_quantity}): unknown row" in message
    assert f"missing row {new_input},{new_quantity}" in message


def test_every_joint_task_and_clearance_field_is_named_after_its_csv_row() -> None:
    # Builds each field name from the row itself (D1, D3), with no name-to-name table, so a
    # row wired to the wrong field (x_min to x_max) cannot pass.
    limits = load_limits()
    checked = 0
    with LIMITS_PATH.open(encoding="utf-8", newline="") as file:
        for row in csv.DictReader(file):
            if row["input"] in ("task_space", "arm_clearance"):
                field = f"{row['input']}_{row['quantity']}_{_UNIT_SUFFIX[row['unit']]}"
                value = getattr(limits, field)
            elif row["input"].startswith("joint") and row["quantity"] in _JOINT_SPACE_QUANTITIES:
                field = f"joint_{row['quantity']}_{_UNIT_SUFFIX[row['unit']]}"
                joint_index = int(row["input"].removeprefix("joint")) - 1
                value = getattr(limits, field)[joint_index]
            else:
                continue
            assert value == float(row["expected"]), f"{row['input']},{row['quantity']}"
            checked += 1

    # Ten task-space and arm-clearance rows, plus five joint-space quantities per joint.
    assert checked == len(_RENAMED_ROWS) + len(_JOINT_SPACE_QUANTITIES) * N_JOINTS


def test_joint_space_arrays_carry_the_prefix_and_no_field_says_workspace() -> None:
    limits = load_limits()
    # The MIT gains, the park pose and pose A keep their names (section 3, "Unchanged";
    # pose A from sub-plan 09c).
    unprefixed_arrays = {
        "mit_kp_nm_per_rad",
        "mit_kd_nm_s_per_rad",
        "park_pose_rad",
        "pose_a_rad",
    }

    for field in dataclasses.fields(RobotLimits):
        assert "workspace" not in field.name
        is_array = isinstance(getattr(limits, field.name), np.ndarray)
        if is_array and field.name not in unprefixed_arrays:
            assert field.name.startswith("joint_"), field.name


def _refusal_reasons(check, *args) -> list[str]:
    """Return the reasons with which a gate check refuses its arguments."""
    with pytest.raises(SafetyViolation) as exc_info:
        check(*args)
    return list(exc_info.value.reasons)


def test_every_gate_refusal_names_a_robot_limits_field() -> None:
    # A refusal message left with an old limit name would mislead whoever reads the alert.
    # So break every limit the gate checks, then look up each name the messages quote.
    limits = load_limits()
    q_zero = np.zeros(N_JOINTS)
    x, y, z = fk_tcp(q_zero)[:3, 3]
    radius = float(np.hypot(x, y))
    reasons = []

    # Joint ranges, from both sides.
    reasons += _refusal_reasons(check_target, limits.joint_position_max_rad + 0.1, limits)
    reasons += _refusal_reasons(check_target, limits.joint_position_min_rad - 0.1, limits)

    # Task-space box: first wholly above the tool point, then wholly below it.
    for near, far in ((0.1, 0.2), (-0.2, -0.1)):
        shifted_box = dataclasses.replace(
            limits,
            task_space_x_min_m=x + near,
            task_space_x_max_m=x + far,
            task_space_y_min_m=y + near,
            task_space_y_max_m=y + far,
            task_space_z_min_m=z + near,
            task_space_z_max_m=z + far,
            park_z_clear_m=z + near,
        )
        reasons += _refusal_reasons(check_target, q_zero, shifted_box)

    # Keep-out beyond the tool radius, then reach inside it.
    for keepout, reach in ((radius + 0.1, radius + 0.2), (radius / 4, radius / 2)):
        ring = dataclasses.replace(
            limits,
            task_space_base_keepout_radius_m=keepout,
            task_space_reach_max_m=reach,
        )
        reasons += _refusal_reasons(check_target, q_zero, ring)

    # Arm-clearance floor above the whole arm, and almost no gravity torque allowed.
    high_floor = dataclasses.replace(limits, arm_clearance_joint_z_min_m=10.0)
    reasons += _refusal_reasons(check_target, q_zero, high_floor)
    weak_cap = dataclasses.replace(limits, joint_gravity_ff_max_nm=np.full(N_JOINTS, 1e-9))
    reasons += _refusal_reasons(check_target, q_zero, weak_cap)

    # One waypoint that jumps joint 1: joint speed, acceleration and tool speed all break.
    q_jump = q_zero.copy()
    q_jump[0] = 0.5
    dq_fast = q_zero.copy()
    dq_fast[0] = 5.0
    reasons += _refusal_reasons(check_waypoint, q_zero, q_zero, q_jump, dq_fast, 0.02, limits)

    # A limit name is a lower-case word ending in a unit, for example task_space_x_min_m.
    limit_name = re.compile(r"[a-z][a-z0-9_]*_(?:rad_s2|rad_s|rad|m_s|nm|m)\b")
    field_names = {field.name for field in dataclasses.fields(RobotLimits)}
    named = set()
    for reason in reasons:
        names_in_reason = limit_name.findall(reason)
        assert names_in_reason, reason
        assert set(names_in_reason) <= field_names, reason
        named.update(names_in_reason)

    # Every limit the gate checks was broken at least once, so every message was read.
    assert named == {
        "joint_position_min_rad",
        "joint_position_max_rad",
        "joint_velocity_max_rad_s",
        "joint_acceleration_max_rad_s2",
        "joint_gravity_ff_max_nm",
        "task_space_x_min_m",
        "task_space_x_max_m",
        "task_space_y_min_m",
        "task_space_y_max_m",
        "task_space_z_min_m",
        "task_space_z_max_m",
        "task_space_base_keepout_radius_m",
        "task_space_reach_max_m",
        "task_space_tcp_speed_max_m_s",
        "arm_clearance_joint_z_min_m",
    }
