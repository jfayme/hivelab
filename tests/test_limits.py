"""Unit, invariant, and known-answer tests for ``hivelab.safety.limits``."""

import csv
import dataclasses
import hashlib
from pathlib import Path

import numpy as np
import pytest

from hivelab.arm.backend import StopBehaviour
from hivelab.constants import N_JOINTS, RUNLOG_COMMIT_PERIOD_S
from hivelab.safety.limits import LIMITS_PATH, RobotLimits, load_limits

_PER_JOINT_QUANTITY_TO_FIELD = {
    "position_min": "joint_position_min_rad",
    "position_max": "joint_position_max_rad",
    "velocity_max": "joint_velocity_max_rad_s",
    "acceleration_max": "joint_acceleration_max_rad_s2",
    "mit_kp": "mit_kp_nm_per_rad",
    "mit_kd": "mit_kd_nm_s_per_rad",
    "gravity_ff_max": "joint_gravity_ff_max_nm",
}

_SCALAR_KEY_TO_FIELD = {
    ("task_space", "tcp_speed_max"): "task_space_tcp_speed_max_m_s",
    ("task_space", "x_min"): "task_space_x_min_m",
    ("task_space", "x_max"): "task_space_x_max_m",
    ("task_space", "y_min"): "task_space_y_min_m",
    ("task_space", "y_max"): "task_space_y_max_m",
    ("task_space", "z_min"): "task_space_z_min_m",
    ("task_space", "z_max"): "task_space_z_max_m",
    ("task_space", "reach_max"): "task_space_reach_max_m",
    ("task_space", "base_keepout_radius"): "task_space_base_keepout_radius_m",
    ("arm_clearance", "joint_z_min"): "arm_clearance_joint_z_min_m",
    ("park", "z_clear"): "park_z_clear_m",
    ("settle", "joint_error_max"): "settle_joint_error_max_rad",
    ("settle", "timeout_s"): "settle_timeout_s",
    ("runlog", "writer_lag_max"): "runlog_writer_lag_max_s",
    ("runlog", "disk_free_min"): "runlog_disk_free_min_gb",
    ("session", "hold_alert"): "session_hold_alert_s",
    ("tracking", "joint_error_max"): "tracking_joint_error_max_rad",
    ("tracking", "grace_s"): "tracking_grace_s",
    ("feedback", "age_max"): "feedback_age_max_s",
    ("feedback", "jump_max"): "feedback_jump_max_rad",
    ("feedback", "speed_max"): "feedback_speed_max_rad_s",
    ("feedback", "bad_in_a_row_max"): "feedback_bad_in_a_row_max",
    ("feedback", "startup_readings_min"): "feedback_startup_readings_min",
    ("motor", "temperature_warn"): "motor_temperature_warn_c",
    ("motor", "temperature_park_and_cool"): "motor_temperature_park_and_cool_c",
    ("motor", "temperature_final"): "motor_temperature_final_c",
    ("motor", "temperature_resume"): "motor_temperature_resume_c",
}

_PER_JOINT_FIELDS = (*_PER_JOINT_QUANTITY_TO_FIELD.values(), "park_pose_rad", "pose_a_rad")


def _read_real_csv_table() -> tuple[list[str], list[list[str]]]:
    with LIMITS_PATH.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    return rows[0], rows[1:]


def _write_csv(path: Path, header: list[str], rows: list[list[str]]) -> Path:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows(rows)
    return path


def _row_index(rows: list[list[str]], input_name: str, quantity: str) -> int:
    for idx, row in enumerate(rows):
        if len(row) >= 2 and row[0] == input_name and row[1] == quantity:
            return idx
    raise AssertionError(f"row ({input_name}, {quantity}) not found in robot_limits.csv")


def test_real_limits_file_loads_and_matches_every_csv_row() -> None:
    assert LIMITS_PATH.exists()
    limits = load_limits()

    raw_bytes = LIMITS_PATH.read_bytes()
    assert limits.sha256 == hashlib.sha256(raw_bytes).hexdigest()
    assert limits.path == LIMITS_PATH.resolve()

    with LIMITS_PATH.open(newline="", encoding="utf-8") as handle:
        csv_rows = list(csv.DictReader(handle))

    assert len(csv_rows) == 82
    for row in csv_rows:
        key = (row["input"], row["quantity"])
        if key == ("fault", "stop_behaviour"):
            assert limits.fault_stop_behaviour == StopBehaviour(row["expected"])
        elif key[0].startswith("joint") and key[1] in _PER_JOINT_QUANTITY_TO_FIELD:
            joint_idx = int(key[0].removeprefix("joint")) - 1
            field = _PER_JOINT_QUANTITY_TO_FIELD[key[1]]
            assert getattr(limits, field)[joint_idx] == float(row["expected"])
        elif key[0] in ("park_pose", "pose_a") and key[1].startswith("joint"):
            joint_idx = int(key[1].removeprefix("joint")) - 1
            assert getattr(limits, f"{key[0]}_rad")[joint_idx] == float(row["expected"])
        else:
            field = _SCALAR_KEY_TO_FIELD[key]
            assert getattr(limits, field) == float(row["expected"])


def test_load_limits_records_custom_path_and_sha256(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    copy_path = _write_csv(tmp_path / "limits_copy.csv", header, rows)

    limits = load_limits(copy_path)
    assert limits.path == copy_path.resolve()
    assert limits.sha256 == hashlib.sha256(copy_path.read_bytes()).hexdigest()


def test_missing_path_raises_file_not_found(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError):
        load_limits(tmp_path / "does_not_exist.csv")


def test_per_joint_arrays_are_read_only_and_dataclass_is_frozen() -> None:
    limits = load_limits()

    for field_name in _PER_JOINT_FIELDS:
        arr = getattr(limits, field_name)
        assert isinstance(arr, np.ndarray)
        assert arr.shape == (N_JOINTS,)
        assert arr.dtype == np.float64
        assert arr.flags.writeable is False
        with pytest.raises(ValueError):
            arr[0] = 0.0

    for field in dataclasses.fields(RobotLimits):
        with pytest.raises(dataclasses.FrozenInstanceError):
            setattr(limits, field.name, getattr(limits, field.name))

    other = load_limits()
    assert (limits == limits) is True
    assert (limits == other) is False


def test_direct_construction_copies_arrays_and_checks_shape() -> None:
    base = load_limits()
    kwargs = {field.name: getattr(base, field.name) for field in dataclasses.fields(RobotLimits)}
    caller_vel = np.full(N_JOINTS, 0.3, dtype=float)
    kwargs["joint_velocity_max_rad_s"] = caller_vel

    direct = RobotLimits(**kwargs)
    assert caller_vel.flags.writeable is True
    caller_vel[0] = 9.9
    assert direct.joint_velocity_max_rad_s[0] == 0.3
    assert direct.joint_velocity_max_rad_s.flags.writeable is False

    kwargs["joint_velocity_max_rad_s"] = np.full(5, 0.3, dtype=float)
    with pytest.raises(ValueError, match="joint_velocity_max_rad_s"):
        RobotLimits(**kwargs)


def test_missing_row_raises_naming_key(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    del rows[_row_index(rows, "joint3", "velocity_max")]
    path = _write_csv(tmp_path / "missing.csv", header, rows)

    with pytest.raises(ValueError, match="joint3,velocity_max"):
        load_limits(path)


def test_duplicate_row_raises_naming_key(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows.append(list(rows[_row_index(rows, "joint2", "mit_kp")]))
    path = _write_csv(tmp_path / "duplicate.csv", header, rows)

    with pytest.raises(ValueError, match=r"joint2,mit_kp.*duplicate"):
        load_limits(path)


def test_unknown_row_raises_naming_key(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows.append(["joint1", "mystery", "1.0", "0", "rad", "test", "JFA", "2026-12-16"])
    path = _write_csv(tmp_path / "unknown.csv", header, rows)

    with pytest.raises(ValueError, match=r"joint1,mystery.*unknown row"):
        load_limits(path)


@pytest.mark.parametrize("bad_expected", ["", "not_a_number", "nan", "inf", "-inf"])
def test_bad_numeric_expected_raises_naming_row(tmp_path: Path, bad_expected: str) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "task_space", "tcp_speed_max")][2] = bad_expected
    path = _write_csv(tmp_path / "bad_value.csv", header, rows)

    with pytest.raises(ValueError, match=r"task_space,tcp_speed_max"):
        load_limits(path)


def test_wrong_unit_raises_naming_row(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "joint1", "position_max")][4] = "deg"
    path = _write_csv(tmp_path / "wrong_unit.csv", header, rows)

    with pytest.raises(ValueError, match=r"joint1,position_max.*unit"):
        load_limits(path)


def test_nonzero_tolerance_raises_naming_row(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "settle", "joint_error_max")][3] = "0.001"
    path = _write_csv(tmp_path / "nonzero_tol.csv", header, rows)

    with pytest.raises(ValueError, match=r"settle,joint_error_max.*tolerance"):
        load_limits(path)


@pytest.mark.parametrize(
    ("column_idx", "column_name", "bad_cell"),
    [
        (5, "source", ""),
        (5, "source", "   "),
        (6, "verified_by", ""),
        (7, "date", ""),
    ],
)
def test_blank_provenance_raises_naming_row_and_column(
    tmp_path: Path, column_idx: int, column_name: str, bad_cell: str
) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", "age_max")][column_idx] = bad_cell
    path = _write_csv(tmp_path / "blank_prov.csv", header, rows)

    with pytest.raises(ValueError, match=rf"feedback,age_max.*{column_name}"):
        load_limits(path)


@pytest.mark.parametrize("bad_date", ["14/12/2026", "20261214", "2026-W50-1", "2026-13-01"])
def test_non_iso_date_raises_naming_row(tmp_path: Path, bad_date: str) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", "jump_max")][7] = bad_date
    path = _write_csv(tmp_path / "bad_date.csv", header, rows)

    with pytest.raises(ValueError, match=r"feedback,jump_max.*date"):
        load_limits(path)


def test_unknown_stop_behaviour_raises_naming_row(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "fault", "stop_behaviour")][2] = "brake"
    path = _write_csv(tmp_path / "bad_stop.csv", header, rows)

    with pytest.raises(ValueError, match=r"fault,stop_behaviour.*brake"):
        load_limits(path)


@pytest.mark.parametrize(
    "bad_allowed",
    ["hold|brake|torque_off", "hold|hold|damp|torque_off", "hold|damp"],
)
def test_changed_stop_behaviour_allowed_set_raises_naming_row(
    tmp_path: Path, bad_allowed: str
) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "fault", "stop_behaviour")][4] = bad_allowed
    path = _write_csv(tmp_path / "bad_stop_unit.csv", header, rows)

    with pytest.raises(ValueError, match=r"fault,stop_behaviour.*unit"):
        load_limits(path)


@pytest.mark.parametrize(
    "ragged_row",
    [
        ["joint1", "extra", "1", "0", "rad", "unquoted, comma", "in source", "JFA", "2026-12-16"],
        ["joint1", "short", "1"],
    ],
)
def test_ragged_row_raises_naming_line_number(tmp_path: Path, ragged_row: list[str]) -> None:
    header, rows = _read_real_csv_table()
    rows.append(ragged_row)
    expected_line = len(rows) + 1
    path = _write_csv(tmp_path / "ragged.csv", header, rows)

    with pytest.raises(ValueError, match=rf"line {expected_line}.*fields"):
        load_limits(path)


def test_changed_header_raises(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    bad_header = [*header[:-1], "dates"]
    path = _write_csv(tmp_path / "bad_header.csv", bad_header, rows)

    with pytest.raises(ValueError, match="header"):
        load_limits(path)


def test_d4_position_range_inverted_raises_naming_fields(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "joint2", "position_min")][2] = "2.9671"
    path = _write_csv(tmp_path / "bad_range.csv", header, rows)

    with pytest.raises(ValueError, match=r"joint2.*joint_position_min_rad.*joint_position_max_rad"):
        load_limits(path)


def test_d4_park_pose_outside_range_raises_naming_fields(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "park_pose", "joint2")][2] = "3.5"
    path = _write_csv(tmp_path / "bad_park.csv", header, rows)

    with pytest.raises(ValueError, match=r"joint2.*park_pose_rad"):
        load_limits(path)


@pytest.mark.parametrize(
    ("input_name", "quantity", "field_name"),
    [
        ("joint4", "velocity_max", "joint_velocity_max_rad_s"),
        ("joint5", "mit_kd", "mit_kd_nm_s_per_rad"),
    ],
)
def test_d4_zero_positive_field_raises_naming_field(
    tmp_path: Path, input_name: str, quantity: str, field_name: str
) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, input_name, quantity)][2] = "0"
    path = _write_csv(tmp_path / "zero_pos.csv", header, rows)

    with pytest.raises(ValueError, match=field_name):
        load_limits(path)


def test_d4_task_space_x_inverted_raises_naming_fields(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "task_space", "x_min")][2] = "0.60"
    path = _write_csv(tmp_path / "bad_ws.csv", header, rows)

    with pytest.raises(ValueError, match=r"task_space_x_min_m.*task_space_x_max_m"):
        load_limits(path)


def test_d4_temperature_order_broken_raises_naming_fields(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "motor", "temperature_warn")][2] = "95"
    path = _write_csv(tmp_path / "bad_temp.csv", header, rows)

    with pytest.raises(
        ValueError, match=r"motor_temperature_warn_c.*motor_temperature_park_and_cool_c"
    ):
        load_limits(path)


def test_d4_keepout_not_below_reach_raises_naming_fields(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "task_space", "base_keepout_radius")][2] = "0.60"
    path = _write_csv(tmp_path / "bad_keepout.csv", header, rows)

    with pytest.raises(
        ValueError, match=r"task_space_base_keepout_radius_m.*task_space_reach_max_m"
    ):
        load_limits(path)


@pytest.mark.parametrize("z_clear_value", ["0.05", "0.70"])
def test_d4_park_z_clear_outside_z_range_raises_naming_field(
    tmp_path: Path, z_clear_value: str
) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "park", "z_clear")][2] = z_clear_value
    path = _write_csv(tmp_path / "bad_park_z.csv", header, rows)

    with pytest.raises(ValueError, match=r"park_z_clear_m"):
        load_limits(path)


def test_d4_park_z_clear_equal_to_z_min_loads(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    z_min_text = rows[_row_index(rows, "task_space", "z_min")][2]
    rows[_row_index(rows, "park", "z_clear")][2] = z_min_text
    path = _write_csv(tmp_path / "inclusive_park_z.csv", header, rows)

    loaded = load_limits(path)
    assert loaded.park_z_clear_m == float(z_min_text)


def test_d4_settle_not_below_tracking_raises_naming_fields(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "settle", "joint_error_max")][2] = "0.10"
    path = _write_csv(tmp_path / "bad_settle.csv", header, rows)

    with pytest.raises(
        ValueError, match=r"settle_joint_error_max_rad.*tracking_joint_error_max_rad"
    ):
        load_limits(path)


def test_direct_construction_enforces_d4_contradictions() -> None:
    base = load_limits()

    bad_kd = base.mit_kd_nm_s_per_rad.copy()
    bad_kd[4] = 0.0
    with pytest.raises(ValueError, match="mit_kd_nm_s_per_rad"):
        dataclasses.replace(base, mit_kd_nm_s_per_rad=bad_kd)

    with pytest.raises(ValueError, match=r"task_space_x_min_m.*task_space_x_max_m"):
        dataclasses.replace(base, task_space_x_min_m=base.task_space_x_max_m)

    with pytest.raises(ValueError, match="task_space_tcp_speed_max_m_s"):
        dataclasses.replace(base, task_space_tcp_speed_max_m_s=float("nan"))

    with pytest.raises(
        ValueError, match=r"task_space_base_keepout_radius_m.*task_space_reach_max_m"
    ):
        dataclasses.replace(base, task_space_base_keepout_radius_m=base.task_space_reach_max_m)

    with pytest.raises(ValueError, match=r"park_z_clear_m"):
        dataclasses.replace(base, park_z_clear_m=base.task_space_z_min_m / 2.0)

    with pytest.raises(ValueError, match=r"park_z_clear_m"):
        dataclasses.replace(base, park_z_clear_m=base.task_space_z_max_m + 0.05)

    with pytest.raises(
        ValueError, match=r"settle_joint_error_max_rad.*tracking_joint_error_max_rad"
    ):
        dataclasses.replace(base, settle_joint_error_max_rad=base.tracking_joint_error_max_rad)


def test_direct_construction_checks_types_and_normalizes_valid_inputs() -> None:
    base = load_limits()

    with pytest.raises(TypeError):
        dataclasses.replace(base, joint_velocity_max_rad_s=[True] * N_JOINTS)
    with pytest.raises(TypeError):
        dataclasses.replace(base, joint_velocity_max_rad_s=np.array([True] * N_JOINTS, dtype=bool))
    with pytest.raises(TypeError):
        dataclasses.replace(base, joint_velocity_max_rad_s=["0.35"] * N_JOINTS)

    with pytest.raises(TypeError):
        dataclasses.replace(base, task_space_tcp_speed_max_m_s=True)
    with pytest.raises(TypeError):
        dataclasses.replace(base, task_space_tcp_speed_max_m_s="0.25")
    with pytest.raises(TypeError):
        dataclasses.replace(base, fault_stop_behaviour="hold")

    int_list = [1, 2, 3, 4, 5, 6]
    with_int_list = dataclasses.replace(base, joint_gravity_ff_max_nm=int_list)
    assert isinstance(with_int_list.joint_gravity_ff_max_nm, np.ndarray)
    assert with_int_list.joint_gravity_ff_max_nm.shape == (N_JOINTS,)
    assert with_int_list.joint_gravity_ff_max_nm.dtype == np.float64
    assert with_int_list.joint_gravity_ff_max_nm.flags.writeable is False
    np.testing.assert_array_equal(
        with_int_list.joint_gravity_ff_max_nm, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    )

    with_np_scalar = dataclasses.replace(
        base, task_space_tcp_speed_max_m_s=np.float64(base.task_space_tcp_speed_max_m_s)
    )
    assert type(with_np_scalar.task_space_tcp_speed_max_m_s) is float
    assert with_np_scalar.task_space_tcp_speed_max_m_s == base.task_space_tcp_speed_max_m_s


def test_multiple_problems_are_all_reported_in_one_error(tmp_path: Path) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "joint1", "position_max")][4] = "deg"
    rows[_row_index(rows, "task_space", "tcp_speed_max")][5] = ""
    path = _write_csv(tmp_path / "two_problems.csv", header, rows)

    with pytest.raises(ValueError) as exc_info:
        load_limits(path)
    message = str(exc_info.value)
    assert "2 problem(s)" in message
    assert "joint1,position_max" in message
    assert "task_space,tcp_speed_max" in message


def test_count_rows_load_as_python_int_matching_csv() -> None:
    """Count rows must load as exact Python int values (sub-plan 05b, D10)."""
    limits = load_limits()
    _, rows = _read_real_csv_table()

    bad_max_expected = int(rows[_row_index(rows, "feedback", "bad_in_a_row_max")][2])
    startup_min_expected = int(rows[_row_index(rows, "feedback", "startup_readings_min")][2])

    assert type(limits.feedback_bad_in_a_row_max) is int
    assert type(limits.feedback_startup_readings_min) is int
    assert limits.feedback_bad_in_a_row_max == bad_max_expected
    assert limits.feedback_startup_readings_min == startup_min_expected


@pytest.mark.parametrize("quantity", ["bad_in_a_row_max", "startup_readings_min"])
@pytest.mark.parametrize("bad_value", ["1.0", "1.5", " 1", "1 ", "1_000", "", "nan", "inf", "two"])
def test_count_row_non_whole_value_raises(tmp_path: Path, quantity: str, bad_value: str) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", quantity)][2] = bad_value
    path = _write_csv(tmp_path / "bad_count.csv", header, rows)

    with pytest.raises(ValueError, match=rf"feedback,{quantity}"):
        load_limits(path)


@pytest.mark.parametrize("quantity", ["bad_in_a_row_max", "startup_readings_min"])
def test_count_row_wrong_unit_raises(tmp_path: Path, quantity: str) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", quantity)][4] = "frames"
    path = _write_csv(tmp_path / "wrong_count_unit.csv", header, rows)

    with pytest.raises(ValueError, match=rf"feedback,{quantity}.*unit"):
        load_limits(path)


@pytest.mark.parametrize(
    ("quantity", "bad_value", "field_name"),
    [
        ("bad_in_a_row_max", "-1", "feedback_bad_in_a_row_max"),
        ("startup_readings_min", "1", "feedback_startup_readings_min"),
        ("startup_readings_min", "0", "feedback_startup_readings_min"),
    ],
)
def test_count_row_below_lower_bound_raises(
    tmp_path: Path, quantity: str, bad_value: str, field_name: str
) -> None:
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", quantity)][2] = bad_value
    path = _write_csv(tmp_path / "low_count.csv", header, rows)

    with pytest.raises(ValueError, match=field_name):
        load_limits(path)


def test_count_row_exact_lower_bounds_load(tmp_path: Path) -> None:
    """Zero bad_in_a_row_max and two startup_readings_min are the smallest legal values."""
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", "bad_in_a_row_max")][2] = "0"
    rows[_row_index(rows, "feedback", "startup_readings_min")][2] = "2"
    path = _write_csv(tmp_path / "min_counts.csv", header, rows)

    loaded = load_limits(path)
    assert loaded.feedback_bad_in_a_row_max == 0
    assert loaded.feedback_startup_readings_min == 2


def test_direct_construction_checks_count_field_types_and_bounds() -> None:
    base = load_limits()

    for bad_val in (True, False, 1.0, "1"):
        with pytest.raises(TypeError):
            dataclasses.replace(base, feedback_bad_in_a_row_max=bad_val)
        with pytest.raises(TypeError):
            dataclasses.replace(base, feedback_startup_readings_min=bad_val)

    with pytest.raises(ValueError, match="feedback_bad_in_a_row_max"):
        dataclasses.replace(base, feedback_bad_in_a_row_max=-1)
    with pytest.raises(ValueError, match="feedback_startup_readings_min"):
        dataclasses.replace(base, feedback_startup_readings_min=1)

    normalized = dataclasses.replace(
        base,
        feedback_bad_in_a_row_max=np.int64(0),
        feedback_startup_readings_min=np.int64(2),
    )
    assert type(normalized.feedback_bad_in_a_row_max) is int
    assert type(normalized.feedback_startup_readings_min) is int
    assert normalized.feedback_bad_in_a_row_max == 0
    assert normalized.feedback_startup_readings_min == 2


def test_speed_max_loads_as_float_matching_csv() -> None:
    """feedback,speed_max loads as a float equal to the CSV value (sub-plan 05c, D1)."""
    limits = load_limits()
    _, rows = _read_real_csv_table()
    expected = float(rows[_row_index(rows, "feedback", "speed_max")][2])

    assert type(limits.feedback_speed_max_rad_s) is float
    assert limits.feedback_speed_max_rad_s == expected


def test_speed_max_rejects_wrong_unit_and_non_positive_values(tmp_path: Path) -> None:
    """feedback,speed_max refuses deg/s, 0, and negative values (sub-plan 05c)."""
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, "feedback", "speed_max")][4] = "deg/s"
    wrong_unit = _write_csv(tmp_path / "wrong_speed_unit.csv", header, rows)
    with pytest.raises(ValueError, match=r"feedback,speed_max.*unit"):
        load_limits(wrong_unit)

    for bad_value in ("0", "-0.5"):
        header, rows = _read_real_csv_table()
        rows[_row_index(rows, "feedback", "speed_max")][2] = bad_value
        path = _write_csv(tmp_path / f"bad_speed_{bad_value}.csv", header, rows)
        with pytest.raises(ValueError, match="feedback_speed_max_rad_s"):
            load_limits(path)


def test_speed_max_must_strictly_exceed_every_joint_velocity_cap(tmp_path: Path) -> None:
    """feedback,speed_max at or below any joint's velocity_max is refused (05c D1, pre-check 3)."""
    base = load_limits()
    max_joint_cap = float(np.max(base.joint_velocity_max_rad_s))

    for bad_speed in (max_joint_cap, float(np.nextafter(max_joint_cap, 0.0))):
        header, rows = _read_real_csv_table()
        rows[_row_index(rows, "feedback", "speed_max")][2] = repr(bad_speed)
        path = _write_csv(tmp_path / "speed_not_above_cap.csv", header, rows)
        with pytest.raises(ValueError, match=r"feedback_speed_max_rad_s.*joint_velocity_max_rad_s"):
            load_limits(path)

    # Raising only a non-first joint's cap to speed_max proves all 6 joints are checked.
    raised_caps = base.joint_velocity_max_rad_s.copy()
    raised_caps[3] = base.feedback_speed_max_rad_s
    with pytest.raises(
        ValueError, match=r"joint4.*feedback_speed_max_rad_s.*joint_velocity_max_rad_s"
    ):
        dataclasses.replace(base, joint_velocity_max_rad_s=raised_caps)


def test_settle_timeout_and_writer_lag_load_as_floats_matching_csv() -> None:
    """settle,timeout_s and runlog,writer_lag_max load as floats matching CSV (08a Part A)."""
    limits = load_limits()
    _, rows = _read_real_csv_table()

    expected_settle = float(rows[_row_index(rows, "settle", "timeout_s")][2])
    expected_lag = float(rows[_row_index(rows, "runlog", "writer_lag_max")][2])

    assert type(limits.settle_timeout_s) is float
    assert type(limits.runlog_writer_lag_max_s) is float
    assert limits.settle_timeout_s == expected_settle
    assert limits.runlog_writer_lag_max_s == expected_lag


@pytest.mark.parametrize(
    ("input_name", "quantity", "field_name"),
    [
        ("settle", "timeout_s", "settle_timeout_s"),
        ("runlog", "writer_lag_max", "runlog_writer_lag_max_s"),
    ],
)
def test_settle_timeout_and_writer_lag_reject_zero_negative_and_wrong_unit(
    tmp_path: Path, input_name: str, quantity: str, field_name: str
) -> None:
    """settle,timeout_s and runlog,writer_lag_max refuse 0, negative, and wrong unit (08a)."""
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, input_name, quantity)][4] = "ms"
    wrong_unit = _write_csv(tmp_path / f"wrong_unit_{quantity}.csv", header, rows)
    with pytest.raises(ValueError, match=rf"{input_name},{quantity}.*unit"):
        load_limits(wrong_unit)

    for bad_value in ("0", "-1.0"):
        header, rows = _read_real_csv_table()
        rows[_row_index(rows, input_name, quantity)][2] = bad_value
        path = _write_csv(tmp_path / f"bad_{quantity}_{bad_value}.csv", header, rows)
        with pytest.raises(ValueError, match=field_name):
            load_limits(path)


def test_writer_lag_max_must_strictly_exceed_commit_period(tmp_path: Path) -> None:
    """runlog,writer_lag_max at or below RUNLOG_COMMIT_PERIOD_S is refused (08a D2)."""
    for bad_lag in (RUNLOG_COMMIT_PERIOD_S, float(np.nextafter(RUNLOG_COMMIT_PERIOD_S, 0.0))):
        header, rows = _read_real_csv_table()
        rows[_row_index(rows, "runlog", "writer_lag_max")][2] = repr(bad_lag)
        path = _write_csv(tmp_path / "lag_not_above_commit.csv", header, rows)
        with pytest.raises(ValueError, match=r"runlog_writer_lag_max_s.*RUNLOG_COMMIT_PERIOD_S"):
            load_limits(path)


def test_session_hold_alert_and_disk_free_min_load_as_floats_matching_csv() -> None:
    """session,hold_alert and runlog,disk_free_min load as floats matching CSV (08b)."""
    limits = load_limits()
    _, rows = _read_real_csv_table()

    expected_alert = float(rows[_row_index(rows, "session", "hold_alert")][2])
    expected_disk = float(rows[_row_index(rows, "runlog", "disk_free_min")][2])

    assert type(limits.session_hold_alert_s) is float
    assert type(limits.runlog_disk_free_min_gb) is float
    assert limits.session_hold_alert_s == expected_alert
    assert limits.runlog_disk_free_min_gb == expected_disk


@pytest.mark.parametrize(
    ("input_name", "quantity", "field_name", "bad_unit"),
    [
        ("session", "hold_alert", "session_hold_alert_s", "ms"),
        ("runlog", "disk_free_min", "runlog_disk_free_min_gb", "MB"),
    ],
)
def test_session_hold_alert_and_disk_free_reject_zero_negative_and_wrong_unit(
    tmp_path: Path, input_name: str, quantity: str, field_name: str, bad_unit: str
) -> None:
    """session,hold_alert and runlog,disk_free_min refuse 0, negative, and wrong unit (08b)."""
    header, rows = _read_real_csv_table()
    rows[_row_index(rows, input_name, quantity)][4] = bad_unit
    wrong_unit = _write_csv(tmp_path / f"wrong_unit_{quantity}.csv", header, rows)
    with pytest.raises(ValueError, match=rf"{input_name},{quantity}.*unit"):
        load_limits(wrong_unit)

    for bad_value in ("0", "-1.0"):
        header, rows = _read_real_csv_table()
        rows[_row_index(rows, input_name, quantity)][2] = bad_value
        path = _write_csv(tmp_path / f"bad_{quantity}_{bad_value}.csv", header, rows)
        with pytest.raises(ValueError, match=field_name):
            load_limits(path)


def test_pose_a_loads_in_joint_order_read_only() -> None:
    """pose_a,joint1..6 load into read-only RobotLimits.pose_a_rad in joint order (09c)."""
    limits = load_limits()
    _, rows = _read_real_csv_table()
    expected = np.array(
        [float(rows[_row_index(rows, "pose_a", f"joint{j}")][2]) for j in range(1, N_JOINTS + 1)]
    )

    assert limits.pose_a_rad.shape == (N_JOINTS,)
    assert limits.pose_a_rad.dtype == np.float64
    assert limits.pose_a_rad.flags.writeable is False
    np.testing.assert_array_equal(limits.pose_a_rad, expected)
    with pytest.raises(ValueError):
        limits.pose_a_rad[0] = 0.0


def test_pose_a_missing_duplicate_nonzero_tolerance_or_wrong_unit_refused(tmp_path: Path) -> None:
    """Missing, duplicate, nonzero-tolerance, or wrong-unit pose_a rows fail loudly (09c)."""
    header, rows = _read_real_csv_table()
    missing_rows = [list(r) for r in rows]
    del missing_rows[_row_index(missing_rows, "pose_a", "joint3")]
    with pytest.raises(ValueError, match=r"pose_a,joint3"):
        load_limits(_write_csv(tmp_path / "missing_pose_a.csv", header, missing_rows))

    dup_rows = [list(r) for r in rows]
    dup_rows.append(list(dup_rows[_row_index(dup_rows, "pose_a", "joint2")]))
    with pytest.raises(ValueError, match=r"pose_a,joint2.*duplicate"):
        load_limits(_write_csv(tmp_path / "dup_pose_a.csv", header, dup_rows))

    tol_rows = [list(r) for r in rows]
    tol_rows[_row_index(tol_rows, "pose_a", "joint4")][3] = "0.01"
    with pytest.raises(ValueError, match=r"pose_a,joint4.*tolerance"):
        load_limits(_write_csv(tmp_path / "tol_pose_a.csv", header, tol_rows))

    unit_rows = [list(r) for r in rows]
    unit_rows[_row_index(unit_rows, "pose_a", "joint5")][4] = "deg"
    with pytest.raises(ValueError, match=r"pose_a,joint5.*unit"):
        load_limits(_write_csv(tmp_path / "unit_pose_a.csv", header, unit_rows))


def test_pose_a_outside_joint_range_refused_and_at_bound_accepted(tmp_path: Path) -> None:
    """pose_a outside joint3 range fails naming pose_a_rad and joint3; exact bounds pass."""
    header, rows = _read_real_csv_table()
    j3_min = float(rows[_row_index(rows, "joint3", "position_min")][2])
    j3_max = float(rows[_row_index(rows, "joint3", "position_max")][2])

    for bad_angle in (float(np.nextafter(j3_min, -np.inf)), float(np.nextafter(j3_max, np.inf))):
        bad_rows = [list(r) for r in rows]
        bad_rows[_row_index(bad_rows, "pose_a", "joint3")][2] = repr(bad_angle)
        path = _write_csv(tmp_path / f"bad_j3_{bad_angle!r}.csv", header, bad_rows)
        with pytest.raises(ValueError, match=r"joint3.*pose_a_rad"):
            load_limits(path)

    for bound_angle in (j3_min, j3_max):
        ok_rows = [list(r) for r in rows]
        ok_rows[_row_index(ok_rows, "pose_a", "joint3")][2] = repr(bound_angle)
        loaded = load_limits(_write_csv(tmp_path / f"ok_j3_{bound_angle!r}.csv", header, ok_rows))
        assert loaded.pose_a_rad[2] == bound_angle
