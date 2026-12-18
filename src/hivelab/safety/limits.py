"""Safety limits of the arm, loaded from the human's ``robot_limits.csv``.

``tests/known_answers/robot_limits.csv`` is the station's only source of safety limits
(AGENTS.md). ``load_limits`` checks the file's structure: the header, the exact set of
rows, units, tolerances and provenance. ``RobotLimits`` checks that the values agree
with each other. Any problem raises; nothing is clamped, defaulted or skipped. Units
are in the field names: rad, rad/s, rad/s², m, m/s, N·m, s, °C and GB (10⁹ bytes). Two
rows count readings (unit ``count``) and are whole numbers.
"""

import csv
import datetime
import hashlib
import io
import itertools
import math
import numbers
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from hivelab.arm.backend import StopBehaviour, checked_joint_array
from hivelab.constants import JOINT_NAMES, N_JOINTS, RUNLOG_COMMIT_PERIOD_S

# With the editable install of environment.yml ("-e ."), this module stays inside the
# repository, three folders below its root (src/hivelab/safety/).
LIMITS_PATH = Path(__file__).resolve().parents[3] / "tests" / "known_answers" / "robot_limits.csv"

_HEADER = ["input", "quantity", "expected", "tolerance", "unit", "source", "verified_by", "date"]

# Rows written once per joint (input joint1 to joint6): quantity -> (field, unit).
_PER_JOINT_ROWS = {
    "position_min": ("joint_position_min_rad", "rad"),
    "position_max": ("joint_position_max_rad", "rad"),
    "velocity_max": ("joint_velocity_max_rad_s", "rad/s"),
    "acceleration_max": ("joint_acceleration_max_rad_s2", "rad/s^2"),
    "mit_kp": ("mit_kp_nm_per_rad", "N*m/rad"),
    "mit_kd": ("mit_kd_nm_s_per_rad", "N*m*s/rad"),
    "gravity_ff_max": ("joint_gravity_ff_max_nm", "N*m"),
}

# Rows written once: (input, quantity) -> (field, unit).
_SCALAR_ROWS = {
    ("task_space", "tcp_speed_max"): ("task_space_tcp_speed_max_m_s", "m/s"),
    ("task_space", "x_min"): ("task_space_x_min_m", "m"),
    ("task_space", "x_max"): ("task_space_x_max_m", "m"),
    ("task_space", "y_min"): ("task_space_y_min_m", "m"),
    ("task_space", "y_max"): ("task_space_y_max_m", "m"),
    ("task_space", "z_min"): ("task_space_z_min_m", "m"),
    ("task_space", "z_max"): ("task_space_z_max_m", "m"),
    ("task_space", "reach_max"): ("task_space_reach_max_m", "m"),
    ("task_space", "base_keepout_radius"): ("task_space_base_keepout_radius_m", "m"),
    ("arm_clearance", "joint_z_min"): ("arm_clearance_joint_z_min_m", "m"),
    ("park", "z_clear"): ("park_z_clear_m", "m"),
    ("settle", "joint_error_max"): ("settle_joint_error_max_rad", "rad"),
    ("settle", "timeout_s"): ("settle_timeout_s", "s"),
    ("tracking", "joint_error_max"): ("tracking_joint_error_max_rad", "rad"),
    ("tracking", "grace_s"): ("tracking_grace_s", "s"),
    ("feedback", "age_max"): ("feedback_age_max_s", "s"),
    ("feedback", "jump_max"): ("feedback_jump_max_rad", "rad"),
    ("feedback", "speed_max"): ("feedback_speed_max_rad_s", "rad/s"),
    ("motor", "temperature_warn"): ("motor_temperature_warn_c", "degC"),
    ("motor", "temperature_park_and_cool"): ("motor_temperature_park_and_cool_c", "degC"),
    ("motor", "temperature_final"): ("motor_temperature_final_c", "degC"),
    ("motor", "temperature_resume"): ("motor_temperature_resume_c", "degC"),
    ("runlog", "writer_lag_max"): ("runlog_writer_lag_max_s", "s"),
    ("runlog", "disk_free_min"): ("runlog_disk_free_min_gb", "GB"),
    ("session", "hold_alert"): ("session_hold_alert_s", "s"),
}

# Rows that count readings (sub-plan 05b, D10): (input, quantity) -> field. They are
# written as whole numbers and stored as int, so "1.0" or "1.5" in the CSV is refused.
_COUNT_UNIT = "count"
_COUNT_ROWS = {
    ("feedback", "bad_in_a_row_max"): "feedback_bad_in_a_row_max",
    ("feedback", "startup_readings_min"): "feedback_startup_readings_min",
}

# The stop behaviour is a word, not a number: its unit column lists the allowed words.
_STOP_KEY = ("fault", "stop_behaviour")


def _numeric_row_table() -> dict[tuple[str, str], tuple[str, int | None, str]]:
    """Map every numeric row's (input, quantity) to its field, joint index and unit."""
    table = {}
    for joint_index in range(N_JOINTS):
        joint = JOINT_NAMES[joint_index]
        for quantity, (field, unit) in _PER_JOINT_ROWS.items():
            table[(joint, quantity)] = (field, joint_index, unit)
        # The park pose and pose A are written the other way round: input park_pose or
        # pose_a, quantity jointN.
        table[("park_pose", joint)] = ("park_pose_rad", joint_index, "rad")
        table[("pose_a", joint)] = ("pose_a_rad", joint_index, "rad")
    for key, (field, unit) in _SCALAR_ROWS.items():
        table[key] = (field, None, unit)
    for key, field in _COUNT_ROWS.items():
        table[key] = (field, None, _COUNT_UNIT)
    return table


_NUMERIC_ROWS = _numeric_row_table()
_PER_JOINT_FIELDS = (
    *[field for field, _ in _PER_JOINT_ROWS.values()],
    "park_pose_rad",
    "pose_a_rad",
)
_SCALAR_FIELDS = tuple(field for field, _ in _SCALAR_ROWS.values())
_COUNT_FIELDS = tuple(_COUNT_ROWS.values())

# Caps, gains and tolerances that must be strictly positive: a zero or negative value is
# a typo (kd = 0, for example, would make DAMP drop the arm instead of letting it sink).
_POSITIVE_FIELDS = (
    "joint_velocity_max_rad_s",
    "joint_acceleration_max_rad_s2",
    "mit_kp_nm_per_rad",
    "mit_kd_nm_s_per_rad",
    "joint_gravity_ff_max_nm",
    "task_space_tcp_speed_max_m_s",
    "task_space_reach_max_m",
    "task_space_base_keepout_radius_m",
    "settle_joint_error_max_rad",
    "settle_timeout_s",
    "tracking_joint_error_max_rad",
    "tracking_grace_s",
    "feedback_age_max_s",
    "feedback_jump_max_rad",
    "feedback_speed_max_rad_s",
    "runlog_writer_lag_max_s",
    "runlog_disk_free_min_gb",
    "session_hold_alert_s",
)

# The temperature ladder, lowest first; out of order, a stage would be skipped.
_TEMPERATURE_LADDER = (
    "motor_temperature_resume_c",
    "motor_temperature_warn_c",
    "motor_temperature_park_and_cool_c",
    "motor_temperature_final_c",
)


def _problem_list(title: str, problems: list[str]) -> str:
    """Format problems as one error message, one per line."""
    return f"{title}: {len(problems)} problem(s)\n" + "\n".join(f"- {p}" for p in problems)


@dataclass(frozen=True, eq=False)
class RobotLimits:
    """The station's safety limits, as set by the human in ``robot_limits.csv``.

    Each scalar field is one CSV row, ``input`` and ``quantity`` joined with the unit
    last (``task_space,x_min`` gives ``task_space_x_min_m``), stored as ``float``. Each
    per-joint field gathers the rows of joints 1-6 into a (6,) float array, in joint
    order, copied in and read-only. Joint-space limits take the prefix ``joint_``
    (``jointN,position_min`` gives ``joint_position_min_rad``); the MIT gains, the park
    pose and pose A keep their own names (``mit_kp_nm_per_rad``, ``park_pose_rad``,
    ``pose_a_rad``). Pose A is the bench target approved at Gate 2; the loader checks
    only that it lies in the joint ranges, and a test checks it against the gate. The two
    count fields (unit ``count``) are stored as ``int``. Build it with ``load_limits``. A
    direct construction (in tests) runs the same type and consistency checks, but its
    ``sha256`` then describes no file.

    Raises
    ------
    TypeError
        If a number field holds bool or non-numeric values, a count field is not an
        integer, or ``fault_stop_behaviour`` is not a ``StopBehaviour``.
    ValueError
        If a per-joint field does not have shape (6,), or if values contradict each
        other; every contradiction is listed in one error.
    """

    # Per joint: (6,) float arrays, joints 1-6 in order, read-only.
    joint_position_min_rad: np.ndarray
    joint_position_max_rad: np.ndarray
    joint_velocity_max_rad_s: np.ndarray
    joint_acceleration_max_rad_s2: np.ndarray
    mit_kp_nm_per_rad: np.ndarray
    mit_kd_nm_s_per_rad: np.ndarray
    joint_gravity_ff_max_nm: np.ndarray
    park_pose_rad: np.ndarray
    pose_a_rad: np.ndarray  # the M1 bench target approved at Gate 2 (sub-plan 09c)
    # Scalars.
    task_space_tcp_speed_max_m_s: float
    task_space_x_min_m: float
    task_space_x_max_m: float
    task_space_y_min_m: float
    task_space_y_max_m: float
    task_space_z_min_m: float
    task_space_z_max_m: float
    task_space_reach_max_m: float
    task_space_base_keepout_radius_m: float
    arm_clearance_joint_z_min_m: float
    park_z_clear_m: float
    settle_joint_error_max_rad: float
    settle_timeout_s: float
    tracking_joint_error_max_rad: float
    tracking_grace_s: float
    feedback_age_max_s: float
    feedback_jump_max_rad: float
    feedback_speed_max_rad_s: float
    feedback_bad_in_a_row_max: int  # bad readings in a row a motor may send; one more stops
    feedback_startup_readings_min: int  # distinct readings the startup consensus needs
    motor_temperature_warn_c: float
    motor_temperature_park_and_cool_c: float
    motor_temperature_final_c: float
    motor_temperature_resume_c: float
    runlog_writer_lag_max_s: float
    runlog_disk_free_min_gb: float  # free disk the session needs before a run (08b D11)
    session_hold_alert_s: float  # a hold alerts you each time it lasts this long (08b D8)
    fault_stop_behaviour: StopBehaviour
    # Provenance.
    sha256: str  # hex digest of the file's bytes: the same bytes that were parsed
    path: Path  # absolute path of the file loaded

    def __post_init__(self) -> None:
        """Check the types, store read-only copies, then check consistency."""
        # load_limits passes only checked floats, but a direct construction could pass
        # anything, so each per-joint field goes through the shared check (six integers
        # or floats, never bool or text) and is stored as a read-only copy. The dataclass
        # is frozen, so values are stored with object.__setattr__.
        for name in _PER_JOINT_FIELDS:
            array = checked_joint_array(name, getattr(self, name))
            array.flags.writeable = False
            object.__setattr__(self, name, array)

        # Python counts True as the number 1, so bool is rejected before the number check.
        for name in _SCALAR_FIELDS:
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, numbers.Real):
                raise TypeError(f"{name} must be a real number, got {value!r}")
            object.__setattr__(self, name, float(value))
        # A count is a whole number of readings: 1.0 or True would hide a typo or a bug,
        # so only integers are accepted (NumPy integers included, bool not).
        for name in _COUNT_FIELDS:
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, numbers.Integral):
                raise TypeError(f"{name} must be an integer, got {value!r}")
            object.__setattr__(self, name, int(value))
        if not isinstance(self.fault_stop_behaviour, StopBehaviour):
            raise TypeError(
                f"fault_stop_behaviour must be a StopBehaviour, got {self.fault_stop_behaviour!r}"
            )

        problems = self._contradictions()
        if problems:
            raise ValueError(_problem_list("robot limits contradict each other", problems))

    def _contradictions(self) -> list[str]:
        """List the values that break an ordering or sign the design implies."""
        problems = []

        # Every number must be finite: Python's float() accepts "nan" and "inf".
        for name in (*_PER_JOINT_FIELDS, *_SCALAR_FIELDS):
            if not np.all(np.isfinite(getattr(self, name))):
                problems.append(f"{name} must be finite, got {getattr(self, name)}")

        # Each joint needs a real range, with the park pose and pose A inside it;
        # otherwise the park would be refused only when it is needed, during a thermal
        # park, and a move to pose A only when stage 3 starts.
        for k in range(N_JOINTS):
            low, high = self.joint_position_min_rad[k], self.joint_position_max_rad[k]
            if not low < high:
                problems.append(
                    f"{JOINT_NAMES[k]}: joint_position_min_rad {low} is not below "
                    f"joint_position_max_rad {high}"
                )
            for pose_name in ("park_pose_rad", "pose_a_rad"):
                angle = getattr(self, pose_name)[k]
                if not low <= angle <= high:
                    problems.append(
                        f"{JOINT_NAMES[k]}: {pose_name} {angle} is outside [{low}, {high}]"
                    )

        for name in _POSITIVE_FIELDS:
            if not np.all(np.asarray(getattr(self, name)) > 0):
                problems.append(f"{name} must be positive, got {getattr(self, name)}")

        # The task-space box needs a size on every axis.
        for axis in ("x", "y", "z"):
            low = getattr(self, f"task_space_{axis}_min_m")
            high = getattr(self, f"task_space_{axis}_max_m")
            if not low < high:
                problems.append(
                    f"task_space_{axis}_min_m {low} is not below task_space_{axis}_max_m {high}"
                )

        # Some reach must lie outside the base keep-out, or every tool target is refused.
        keepout, reach = self.task_space_base_keepout_radius_m, self.task_space_reach_max_m
        if not keepout < reach:
            problems.append(
                f"task_space_base_keepout_radius_m {keepout} is not below "
                f"task_space_reach_max_m {reach}"
            )

        # The park route after IK lifts the tool to park_z_clear_m; outside the task-space
        # height, that park would be refused only when it is needed.
        z_min, z_clear, z_max = (
            self.task_space_z_min_m,
            self.park_z_clear_m,
            self.task_space_z_max_m,
        )
        if not z_min <= z_clear <= z_max:
            problems.append(f"park_z_clear_m {z_clear} is outside [{z_min}, {z_max}]")

        # The end-of-move tolerance must be tighter than the error allowed while moving;
        # otherwise the settle check would accept an arm the tracking check calls faulty.
        settle, tracking = self.settle_joint_error_max_rad, self.tracking_joint_error_max_rad
        if not settle < tracking:
            problems.append(
                f"settle_joint_error_max_rad {settle} is not below "
                f"tracking_joint_error_max_rad {tracking}"
            )

        # The planner runs the binding joint at exactly its speed cap, so a speed watch at
        # or below any joint's cap would stop correct moves (sub-plan 05c, D1).
        speed_max = self.feedback_speed_max_rad_s
        for k in range(N_JOINTS):
            cap = self.joint_velocity_max_rad_s[k]
            if not speed_max > cap:
                problems.append(
                    f"{JOINT_NAMES[k]}: feedback_speed_max_rad_s {speed_max} is not above "
                    f"joint_velocity_max_rad_s {cap}"
                )

        # A healthy writer commits every RUNLOG_COMMIT_PERIOD_S, so a row can wait up to
        # about that long; a lag limit at or below it would stop every run (08a, D2).
        lag_max = self.runlog_writer_lag_max_s
        if not lag_max > RUNLOG_COMMIT_PERIOD_S:
            problems.append(
                f"runlog_writer_lag_max_s {lag_max} is not above "
                f"RUNLOG_COMMIT_PERIOD_S {RUNLOG_COMMIT_PERIOD_S}"
            )

        for lower, upper in itertools.pairwise(_TEMPERATURE_LADDER):
            low, high = getattr(self, lower), getattr(self, upper)
            if not low < high:
                problems.append(f"{lower} {low} is not below {upper} {high}")

        # 0 bad readings in a row is the strictest setting (the first bad one stops); a
        # negative count is a typo. A consensus needs at least two readings to compare:
        # one reading alone could itself be the bad one (foundation.md section 6).
        if self.feedback_bad_in_a_row_max < 0:
            problems.append(
                f"feedback_bad_in_a_row_max must be 0 or more, got {self.feedback_bad_in_a_row_max}"
            )
        if self.feedback_startup_readings_min < 2:
            problems.append(
                "feedback_startup_readings_min must be 2 or more, "
                f"got {self.feedback_startup_readings_min}"
            )
        return problems


def _finite_float(text: str) -> float | None:
    """Return text as a finite float, or None if it is not one."""
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def _whole_number(text: str) -> int | None:
    """Return text as an int if it is written as a whole number, or None if it is not."""
    # int() alone also accepts " 1" and "1_000"; float() would accept "1.0" and "1e0".
    if re.fullmatch(r"[+-]?[0-9]+", text) is None:
        return None
    return int(text)


def _is_iso_date(text: str) -> bool:
    """Return True for a real calendar date written exactly as YYYY-MM-DD."""
    # date.fromisoformat alone also accepts "20261214" and "2026-W50-1" (Python 3.11+).
    if re.fullmatch(r"[0-9]{4}-[0-9]{2}-[0-9]{2}", text) is None:
        return False
    try:
        datetime.date.fromisoformat(text)
    except ValueError:  # for example 2026-13-01
        return False
    return True


def _read_row(key: tuple[str, str], row: dict[str, str]) -> tuple[object, list[str]]:
    """Read one known row; return its value (None if unreadable) and its problems."""
    problems = []

    # Provenance: every limit says why it was set, by whom and when.
    for column in ("source", "verified_by", "date"):
        if row[column].strip() == "":
            problems.append(f"{column} is blank")
    if row["date"].strip() != "" and not _is_iso_date(row["date"]):
        problems.append(f"date must be YYYY-MM-DD, got {row['date']!r}")

    # A limit is a bound, not a measured value, so a tolerance has no defined meaning.
    if _finite_float(row["tolerance"]) != 0.0:
        problems.append(f"tolerance must be 0, got {row['tolerance']!r}")

    if key == _STOP_KEY:
        # Exactly the enum's words, each once, so the CSV and the code name the same set.
        allowed = row["unit"].split("|")
        enum_values = {behaviour.value for behaviour in StopBehaviour}
        if len(allowed) != len(StopBehaviour) or set(allowed) != enum_values:
            problems.append(f"unit must list {sorted(enum_values)} once each, got {row['unit']!r}")
        try:
            return StopBehaviour(row["expected"]), problems
        except ValueError:
            return None, [*problems, f"unknown stop behaviour {row['expected']!r}"]

    unit = _NUMERIC_ROWS[key][2]
    if row["unit"] != unit:
        problems.append(f"unit must be {unit!r}, got {row['unit']!r}")
    if unit == _COUNT_UNIT:
        count = _whole_number(row["expected"])
        if count is None:
            problems.append(f"value must be a whole number, got {row['expected']!r}")
        return count, problems
    value = _finite_float(row["expected"])
    if value is None:
        problems.append(f"value must be a finite number, got {row['expected']!r}")
    return value, problems


def load_limits(path: Path = LIMITS_PATH) -> RobotLimits:
    """Load and check the safety limits in ``robot_limits.csv``.

    Parameters
    ----------
    path : Path
        The CSV file; by default the human's ``tests/known_answers/robot_limits.csv``.

    Returns
    -------
    RobotLimits
        Every limit in the file, with the file's SHA-256 and absolute path.

    Raises
    ------
    FileNotFoundError
        If the file does not exist.
    ValueError
        If the header differs; otherwise one error listing every problem found: a
        missing, duplicate, unknown or ragged row, a blank or non-finite value, a count
        that is not a whole number, a wrong unit, a nonzero tolerance, missing
        provenance, or contradicting values.
    """
    path = Path(path).resolve()

    # Read the file once and hash those same bytes, so the hash always describes the
    # values in use; a second read could see a file edited in between.
    raw = path.read_bytes()
    reader = csv.reader(io.StringIO(raw.decode("utf-8"), newline=""))
    header = next(reader, None)
    if header != _HEADER:
        raise ValueError(f"{path.name}: the header must be {_HEADER}, got {header}")

    values: dict[str, object] = {name: [math.nan] * N_JOINTS for name in _PER_JOINT_FIELDS}
    first_line: dict[tuple[str, str], int] = {}
    problems: list[str] = []
    for fields in reader:
        if not fields:  # an empty line
            continue
        # A ragged row (for example an unquoted comma in `source`) would shift columns.
        if len(fields) != len(_HEADER):
            problems.append(f"line {reader.line_num}: {len(fields)} fields, not {len(_HEADER)}")
            continue
        row = dict(zip(_HEADER, fields, strict=True))
        key = (row["input"], row["quantity"])
        where = f"line {reader.line_num} ({row['input']},{row['quantity']})"
        if key in first_line:
            problems.append(f"{where}: duplicate of line {first_line[key]}")
            continue
        first_line[key] = reader.line_num
        if key not in _NUMERIC_ROWS and key != _STOP_KEY:
            problems.append(f"{where}: unknown row")
            continue

        value, row_problems = _read_row(key, row)
        problems.extend(f"{where}: {problem}" for problem in row_problems)
        if key == _STOP_KEY:
            values["fault_stop_behaviour"] = value
            continue
        field, joint_index, _ = _NUMERIC_ROWS[key]
        if joint_index is None:
            values[field] = value
        else:
            values[field][joint_index] = value

    # The key set, not a row count, decides: every expected row must be present.
    for key in (*_NUMERIC_ROWS, _STOP_KEY):
        if key not in first_line:
            problems.append(f"missing row {key[0]},{key[1]}")
    if problems:
        raise ValueError(_problem_list(path.name, problems))

    return RobotLimits(**values, sha256=hashlib.sha256(raw).hexdigest(), path=path)
