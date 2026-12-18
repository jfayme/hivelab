"""Unit and contract tests for ``hivelab.arm.backend``."""

import csv
import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest

from hivelab.arm.backend import (
    ArmBackend,
    ArmBackendError,
    FaultClass,
    JointState,
    StopBehaviour,
    checked_joint_array,
    checked_protocol_array,
    checked_real,
)
from hivelab.constants import (
    N_JOINTS,
    PROTOCOL_DQ_MAX_RAD_S,
    PROTOCOL_Q_MAX_RAD,
    PROTOCOL_TAU_MAX_NM,
)
from hivelab.safety.limits import load_limits

_KNOWN_ANSWERS_DIR = Path(__file__).resolve().parent / "known_answers"
_FLOAT_FIELD_NAMES = ("q_rad", "torque_nm", "temp_c", "age_s")
_INT_FIELD_NAMES = ("seq", "fault_flags")
_ARRAY_FIELD_NAMES = (*_FLOAT_FIELD_NAMES, *_INT_FIELD_NAMES)


def _make_state(**overrides: object) -> JointState:
    """Build a valid JointState, replacing any named fields from ``overrides``."""
    defaults: dict[str, object] = {
        "q_rad": np.linspace(-0.5, 0.5, N_JOINTS),
        "torque_nm": np.zeros(N_JOINTS, dtype=float),
        "temp_c": np.full(N_JOINTS, 35.0),
        "age_s": np.full(N_JOINTS, 0.01),
        "seq": np.arange(1, N_JOINTS + 1, dtype=np.int64),
        "fault_flags": np.zeros(N_JOINTS, dtype=np.int64),
        "read_time_s": 100.0,
    }
    defaults.update(overrides)
    return JointState(**defaults)


def _load_stop_behaviour_row() -> dict[str, str]:
    limits_path = _KNOWN_ANSWERS_DIR / "robot_limits.csv"
    with limits_path.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            if row["input"] == "fault" and row["quantity"] == "stop_behaviour":
                return row
    raise AssertionError("fault,stop_behaviour row missing from robot_limits.csv")


def test_n_joints_is_six() -> None:
    assert N_JOINTS == 6


def test_joint_state_builds_from_lists_and_arrays() -> None:
    list_state = JointState(
        q_rad=[0, 1, 2, 3, 4, 5],
        torque_nm=[0.1, -0.2, 0.3, -0.4, 0.5, -0.6],
        temp_c=[30, 31, 32, 33, 34, 35],
        age_s=[0.01, 0.02, 0.01, 0.01, 0.02, 0.01],
        seq=[10, 11, 12, 13, 14, 15],
        fault_flags=[0, 0, 1, 0, 0, 0],
        read_time_s=12.5,
    )
    array_state = JointState(
        q_rad=np.zeros(N_JOINTS, dtype=np.float32),
        torque_nm=np.ones(N_JOINTS, dtype=np.float64),
        temp_c=np.full(N_JOINTS, 40, dtype=np.int32),
        age_s=np.zeros(N_JOINTS, dtype=np.float32),
        seq=np.arange(N_JOINTS, dtype=np.int32),
        fault_flags=np.zeros(N_JOINTS, dtype=np.uint16),
        read_time_s=np.float64(25.0),
    )

    for state in (list_state, array_state):
        for name in _FLOAT_FIELD_NAMES:
            arr = getattr(state, name)
            assert isinstance(arr, np.ndarray)
            assert arr.shape == (N_JOINTS,)
            assert arr.dtype == np.float64
        for name in _INT_FIELD_NAMES:
            arr = getattr(state, name)
            assert isinstance(arr, np.ndarray)
            assert arr.shape == (N_JOINTS,)
            assert np.issubdtype(arr.dtype, np.integer)
        assert type(state.read_time_s) is float


@pytest.mark.parametrize("field_name", _ARRAY_FIELD_NAMES)
@pytest.mark.parametrize("bad_shape", [(5,), (7,), (6, 1)])
def test_joint_state_rejects_wrong_shapes(field_name: str, bad_shape: tuple[int, ...]) -> None:
    bad_value = (
        np.zeros(bad_shape, dtype=np.int64)
        if field_name in _INT_FIELD_NAMES
        else np.zeros(bad_shape, dtype=float)
    )
    with pytest.raises(ValueError):
        _make_state(**{field_name: bad_value})


@pytest.mark.parametrize("field_name", _INT_FIELD_NAMES)
@pytest.mark.parametrize(
    "bad_values",
    [
        [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        np.array([1.5, 2.0, 3.0, 4.0, 5.0, 6.0], dtype=float),
        np.arange(N_JOINTS, dtype=np.uint64),
        np.array([2**63, 0, 0, 0, 0, 0], dtype=np.uint64),
    ],
)
def test_joint_state_rejects_float_and_overflowing_int_fields(
    field_name: str, bad_values: object
) -> None:
    with pytest.raises(TypeError):
        _make_state(**{field_name: bad_values})


@pytest.mark.parametrize("field_name", _FLOAT_FIELD_NAMES)
@pytest.mark.parametrize("extreme_value", [np.nan, np.inf, -np.inf, 1e300, -1e300])
def test_joint_state_accepts_non_finite_and_extreme_float_values(
    field_name: str, extreme_value: float
) -> None:
    values = np.zeros(N_JOINTS, dtype=float)
    values[2] = extreme_value
    state = _make_state(**{field_name: values})
    stored = getattr(state, field_name)
    if np.isnan(extreme_value):
        assert np.isnan(stored[2])
    else:
        assert stored[2] == extreme_value


@pytest.mark.parametrize("field_name", _ARRAY_FIELD_NAMES)
def test_joint_state_rejects_bool_arrays(field_name: str) -> None:
    bool_values = np.array([True, False, True, False, True, False], dtype=bool)
    with pytest.raises(TypeError):
        _make_state(**{field_name: bool_values})
    with pytest.raises(TypeError):
        _make_state(**{field_name: bool_values.tolist()})


@pytest.mark.parametrize("field_name", _ARRAY_FIELD_NAMES)
def test_joint_state_rejects_string_arrays(field_name: str) -> None:
    with pytest.raises(TypeError):
        _make_state(**{field_name: ["1", "2", "3", "4", "5", "6"]})


@pytest.mark.parametrize("bad_time", [float("nan"), float("inf"), float("-inf"), np.nan, np.inf])
def test_read_time_s_rejects_non_finite(bad_time: float) -> None:
    with pytest.raises(ValueError):
        _make_state(read_time_s=bad_time)


@pytest.mark.parametrize("bad_time", [True, False, "10.0", None, [10.0]])
def test_read_time_s_rejects_bool_and_non_real(bad_time: object) -> None:
    with pytest.raises(TypeError):
        _make_state(read_time_s=bad_time)


def test_read_time_s_accepts_int_and_stores_float() -> None:
    state = _make_state(read_time_s=42)
    assert state.read_time_s == 42.0
    assert type(state.read_time_s) is float


@pytest.mark.parametrize("field_name", (*_ARRAY_FIELD_NAMES, "read_time_s"))
def test_joint_state_is_frozen(field_name: str) -> None:
    state = _make_state()
    with pytest.raises(dataclasses.FrozenInstanceError):
        setattr(state, field_name, getattr(state, field_name))


@pytest.mark.parametrize("field_name", _ARRAY_FIELD_NAMES)
def test_joint_state_arrays_are_read_only(field_name: str) -> None:
    state = _make_state()
    arr = getattr(state, field_name)
    assert arr.flags.writeable is False
    with pytest.raises(ValueError):
        arr[0] = 0


def test_joint_state_copies_caller_arrays_without_locking_them() -> None:
    caller_arrays: dict[str, np.ndarray] = {
        "q_rad": np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6], dtype=float),
        "torque_nm": np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0], dtype=float),
        "temp_c": np.array([30.0, 31.0, 32.0, 33.0, 34.0, 35.0], dtype=float),
        "age_s": np.array([0.01, 0.02, 0.03, 0.04, 0.05, 0.06], dtype=float),
        "seq": np.array([1, 2, 3, 4, 5, 6], dtype=np.int64),
        "fault_flags": np.array([0, 1, 0, 0, 0, 0], dtype=np.int64),
    }
    originals = {name: arr.copy() for name, arr in caller_arrays.items()}

    state = _make_state(**caller_arrays)

    for name, caller_arr in caller_arrays.items():
        assert caller_arr.flags.writeable is True
        caller_arr[:] = 99
        np.testing.assert_array_equal(getattr(state, name), originals[name])


def test_joint_state_equality_does_not_raise_on_arrays() -> None:
    first = _make_state()
    second = _make_state()
    assert (first == first) is True
    assert (first == second) is False


def test_stop_behaviour_matches_known_answers_csv() -> None:
    row = _load_stop_behaviour_row()
    allowed_values = row["unit"].split("|")
    assert {member.value for member in StopBehaviour} == set(allowed_values)
    assert len(StopBehaviour) == len(allowed_values)

    parsed = StopBehaviour(row["expected"])
    assert isinstance(parsed, StopBehaviour)
    assert parsed.value == row["expected"]


def test_fault_class_has_exactly_the_four_responses() -> None:
    assert {member.name for member in FaultClass} == {
        "REFUSED",
        "SAFE_PARK",
        "STOP_AND_ALERT",
        "BACKSTOP",
    }
    assert {member.value for member in FaultClass} == {
        "refused",
        "safe_park",
        "stop_and_alert",
        "backstop",
    }


def test_arm_backend_protocol_runtime_check() -> None:
    class CompleteBackend:
        def read_state(self) -> JointState:
            return _make_state()

        def enable(self, tau_ff_nm: np.ndarray) -> None:
            del tau_ff_nm

        def command_position(
            self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
        ) -> None:
            del q_rad, dq_rad_s, tau_ff_nm

        def stop(self, behaviour: StopBehaviour) -> None:
            del behaviour

    class MissingStopBackend:
        def read_state(self) -> JointState:
            return _make_state()

        def enable(self, tau_ff_nm: np.ndarray) -> None:
            del tau_ff_nm

        def command_position(
            self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
        ) -> None:
            del q_rad, dq_rad_s, tau_ff_nm

    assert isinstance(CompleteBackend(), ArmBackend)
    assert not isinstance(MissingStopBackend(), ArmBackend)


def test_checked_joint_array_copies_and_returns_writeable_float64() -> None:
    int_list = [0, 1, 2, 3, 4, 5]
    from_list = checked_joint_array("q_rad", int_list)
    assert from_list.dtype == np.float64
    assert from_list.shape == (N_JOINTS,)
    assert from_list.flags.writeable is True
    int_list[0] = 99
    np.testing.assert_array_equal(from_list, np.array([0.0, 1.0, 2.0, 3.0, 4.0, 5.0]))

    float_arr = np.array([0.5, -0.5, 1.0, -1.0, 0.25, -0.25], dtype=np.float32)
    from_float = checked_joint_array("q_rad", float_arr)
    assert from_float.dtype == np.float64
    assert from_float.flags.writeable is True
    float_arr[0] = 99.0
    assert from_float[0] == 0.5


def test_checked_joint_array_integer_mode() -> None:
    seq_in = np.array([1, 2, 3, 4, 5, 6], dtype=np.int32)
    seq_out = checked_joint_array("seq", seq_in, integer=True)
    assert seq_out.dtype == np.int64
    assert seq_out.flags.writeable is True
    seq_in[0] = 99
    assert seq_out[0] == 1

    for bad in (
        np.zeros(N_JOINTS, dtype=float),
        np.arange(N_JOINTS, dtype=np.uint64),
        np.array([True, False, True, False, True, False], dtype=bool),
    ):
        with pytest.raises(TypeError):
            checked_joint_array("seq", bad, integer=True)


@pytest.mark.parametrize(
    "bad_values",
    [
        np.array([True] * N_JOINTS, dtype=bool),
        [True] * N_JOINTS,
        ["0.0"] * N_JOINTS,
        np.array([1, 2, 3, 4, 5, None], dtype=object),
        np.zeros(N_JOINTS, dtype=np.complex128),
    ],
)
def test_checked_joint_array_rejects_invalid_dtypes(bad_values: object) -> None:
    with pytest.raises(TypeError):
        checked_joint_array("q_rad", bad_values)


@pytest.mark.parametrize("bad_shape", [(5,), (6, 1), ()])
def test_checked_joint_array_rejects_wrong_shapes(bad_shape: tuple[int, ...]) -> None:
    bad = np.zeros(bad_shape, dtype=float)
    with pytest.raises(ValueError):
        checked_joint_array("q_rad", bad)


@pytest.mark.skipif(
    np.dtype(np.longdouble) == np.dtype(np.float64),
    reason="np.longdouble equals float64 on this platform",
)
def test_checked_joint_array_rejects_longdouble_when_wider_than_float64() -> None:
    wide = np.zeros(N_JOINTS, dtype=np.longdouble)
    with pytest.raises(TypeError):
        checked_joint_array("q_rad", wide)


# --- Step 07 (D5, D6): the backend error type and the protocol ranges --------------------


def test_arm_backend_error_is_distinct_from_caller_errors() -> None:
    # D5: the session must tell "the backend cannot do it" from its own bug (RuntimeError)
    # or a bad argument (ValueError, TypeError), so it may not be a subclass of any of them.
    assert issubclass(ArmBackendError, Exception)
    assert not issubclass(ArmBackendError, (RuntimeError, ValueError, TypeError, OSError))
    with pytest.raises(ArmBackendError, match="adapter unplugged"):
        raise ArmBackendError("adapter unplugged")


@pytest.mark.parametrize("method_name", ["read_state", "enable", "command_position", "stop"])
def test_every_backend_method_names_arm_backend_error_in_its_docstring(method_name: str) -> None:
    assert "ArmBackendError" in getattr(ArmBackend, method_name).__doc__


def test_protocol_ranges_are_the_motorbridge_0_6_1_values() -> None:
    # Source: motorbridge 0.6.1, commit 7aabc98, motor_vendors/robstride/src/motor.rs
    # (sub-plan 07, section 2). RS06 drives joints 1-3 and RS00 joints 4-6.
    np.testing.assert_array_equal(PROTOCOL_Q_MAX_RAD, np.full(N_JOINTS, 4.0 * math.pi))
    np.testing.assert_array_equal(PROTOCOL_DQ_MAX_RAD_S, [50.0, 50.0, 50.0, 33.0, 33.0, 33.0])
    np.testing.assert_array_equal(PROTOCOL_TAU_MAX_NM, [36.0, 36.0, 36.0, 14.0, 14.0, 14.0])


@pytest.mark.parametrize(
    "bound",
    [PROTOCOL_Q_MAX_RAD, PROTOCOL_DQ_MAX_RAD_S, PROTOCOL_TAU_MAX_NM],
    ids=["q", "dq", "tau"],
)
def test_protocol_ranges_are_read_only_float64_arrays_of_six_positive_values(
    bound: np.ndarray,
) -> None:
    assert bound.shape == (N_JOINTS,)
    assert bound.dtype == np.float64
    assert np.all(np.isfinite(bound))
    assert np.all(bound > 0.0)
    assert not bound.flags.writeable
    with pytest.raises(ValueError):
        bound[0] = 1.0


def test_protocol_ranges_lie_far_above_every_safety_limit() -> None:
    # They are encoding ranges, not safety limits: a value that reaches them is a bug upstream.
    limits = load_limits()
    assert np.all(limits.joint_position_max_rad < PROTOCOL_Q_MAX_RAD)
    assert np.all(-limits.joint_position_min_rad < PROTOCOL_Q_MAX_RAD)
    assert np.all(limits.joint_velocity_max_rad_s < PROTOCOL_DQ_MAX_RAD_S)
    assert np.all(limits.joint_gravity_ff_max_nm < PROTOCOL_TAU_MAX_NM)


# --- Step 07 follow-up (MINOR 4): the shared protocol-range check ------------------------

_PROTOCOL_CASES = [
    pytest.param(PROTOCOL_Q_MAX_RAD, "rad", id="q"),
    pytest.param(PROTOCOL_DQ_MAX_RAD_S, "rad/s", id="dq"),
    pytest.param(PROTOCOL_TAU_MAX_NM, "N*m", id="tau"),
]


@pytest.mark.parametrize(("bound", "unit"), _PROTOCOL_CASES)
@pytest.mark.parametrize("sign", [1.0, -1.0])
@pytest.mark.parametrize("joint_index", range(N_JOINTS))
def test_checked_protocol_array_accepts_the_bound_and_refuses_just_beyond(
    bound: np.ndarray, unit: str, sign: float, joint_index: int
) -> None:
    at_bound = np.zeros(N_JOINTS)
    at_bound[joint_index] = sign * bound[joint_index]
    result = checked_protocol_array("x", at_bound, bound, unit)
    np.testing.assert_array_equal(result, at_bound)  # inclusive, never clamped

    beyond = np.zeros(N_JOINTS)
    beyond[joint_index] = sign * np.nextafter(bound[joint_index], np.inf)
    with pytest.raises(ValueError, match=f"joint{joint_index + 1}"):
        checked_protocol_array("x", beyond, bound, unit)


def test_checked_protocol_array_message_names_the_value_bound_and_unit_as_plain_floats() -> None:
    values = np.zeros(N_JOINTS)
    values[3] = 20.0
    with pytest.raises(ValueError) as error:
        checked_protocol_array("tau_ff_nm", values, PROTOCOL_TAU_MAX_NM, "N*m")
    message = str(error.value)
    assert message == "tau_ff_nm[joint4] 20.0 N*m exceeds protocol bound 14.0 N*m"


def test_checked_protocol_array_returns_a_writeable_float64_copy() -> None:
    values = [0, 1, 2, 3, 4, 5]
    result = checked_protocol_array("q_rad", values, PROTOCOL_Q_MAX_RAD, "rad")
    assert result.dtype == np.float64
    assert result.flags.writeable
    original = np.arange(N_JOINTS, dtype=np.float64)
    copy = checked_protocol_array("q_rad", original, PROTOCOL_Q_MAX_RAD, "rad")
    copy[0] = 9.0
    assert original[0] == 0.0


@pytest.mark.parametrize(
    ("values", "error"),
    [
        pytest.param(np.full(N_JOINTS, np.nan), ValueError, id="nan"),
        pytest.param(np.full(N_JOINTS, np.inf), ValueError, id="inf"),
        pytest.param(np.zeros(5), ValueError, id="shape"),
        pytest.param(np.zeros(N_JOINTS, dtype=bool), TypeError, id="bool"),
        pytest.param(np.array(["0"] * N_JOINTS), TypeError, id="string"),
    ],
)
def test_checked_protocol_array_refuses_malformed_values(
    values: np.ndarray, error: type[Exception]
) -> None:
    with pytest.raises(error):
        checked_protocol_array("q_rad", values, PROTOCOL_Q_MAX_RAD, "rad")


@pytest.mark.parametrize(
    ("protocol_max", "error"),
    [
        pytest.param(np.zeros(N_JOINTS), ValueError, id="zero"),
        pytest.param(-PROTOCOL_TAU_MAX_NM, ValueError, id="negative"),
        pytest.param(np.full(N_JOINTS, np.nan), ValueError, id="nan"),
        pytest.param(np.full(N_JOINTS, np.inf), ValueError, id="inf"),
        pytest.param(np.ones(5), ValueError, id="shape"),
        pytest.param(np.ones(N_JOINTS, dtype=bool), TypeError, id="bool"),
    ],
)
def test_checked_protocol_array_refuses_a_bad_bound(
    protocol_max: np.ndarray, error: type[Exception]
) -> None:
    with pytest.raises(error):
        checked_protocol_array("x", np.zeros(N_JOINTS), protocol_max, "N*m")


def test_checked_protocol_array_refuses_a_unit_that_is_not_text() -> None:
    with pytest.raises(TypeError):
        checked_protocol_array("x", np.zeros(N_JOINTS), PROTOCOL_TAU_MAX_NM, None)


def test_checked_real_and_checked_joint_array_finite() -> None:
    """Shared input checks validate reals (excluding bool) and finite arrays (08b cleanup)."""
    assert checked_real("dt", 1) == 1.0 and type(checked_real("dt", np.float64(2.5))) is float
    assert checked_real("t", -3.0) == -3.0
    assert checked_real("dt", 0.001, positive=True) == 0.001

    for bad_type in (True, False, np.bool_(True), "1.0", None):
        with pytest.raises(TypeError):
            checked_real("x", bad_type)
    for bad_val in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            checked_real("x", bad_val)
    for non_pos in (0.0, -0.5, math.nan, math.inf):
        with pytest.raises(ValueError):
            checked_real("x", non_pos, positive=True)

    finite = checked_joint_array("q", [1, 2, 3, 4, 5, 6], finite=True)
    assert finite.dtype == np.float64
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            checked_joint_array("q", [0.0, bad, 0.0, 0.0, 0.0, 0.0], finite=True)


def test_checked_joint_array_path_validates_n_by_6_shapes() -> None:
    """path=True accepts (N, 6) for N >= 0 and refuses malformed empty or 1D/3D shapes."""
    empty = checked_joint_array("q_path", np.empty((0, N_JOINTS)), path=True)
    assert empty.shape == (0, N_JOINTS)
    assert empty.dtype == np.float64
    assert empty.flags.writeable

    path = checked_joint_array("q_path", [[0, 1, 2, 3, 4, 5], [1, 2, 3, 4, 5, 6]], path=True)
    assert path.shape == (2, N_JOINTS)
    assert path.dtype == np.float64

    for bad_shape in (np.empty((0, 5)), np.empty((0,)), np.zeros(N_JOINTS), np.empty((0, 6, 1))):
        with pytest.raises(ValueError, match=r"\(N, 6\)"):
            checked_joint_array("q_path", bad_shape, path=True)

    with pytest.raises(TypeError):
        checked_joint_array("q_path", np.zeros((2, N_JOINTS), dtype=bool), path=True)
    with pytest.raises(ValueError):
        checked_joint_array(
            "q_path",
            [[0.0] * N_JOINTS, [math.nan, 0.0, 0.0, 0.0, 0.0, 0.0]],
            path=True,
            finite=True,
        )
