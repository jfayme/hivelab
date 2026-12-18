"""The contract every arm backend keeps and every caller relies on.

Two backends implement ``ArmBackend``: ``SimArm`` (Inc 7) and ``MotorBridgeArm``
(Inc 10-11). The safety gate, ``move_joints``, the session and ``hivelab mirror`` use
only what is defined here. Units are SI (rad, rad/s, N·m, s), temperatures in °C. Every
per-joint array holds joints 1-6 in the URDF convention, with the motor signs and
offsets already applied by the backend. This module checks the structure of a reading,
never its values: judging values is the safety gate's job.
"""

import math
import numbers
from dataclasses import dataclass
from enum import Enum
from typing import Protocol, runtime_checkable

import numpy as np

from hivelab.constants import JOINT_NAMES, N_JOINTS

_FLOAT_FIELDS = ("q_rad", "torque_nm", "temp_c", "age_s")
_INT_FIELDS = ("seq", "fault_flags")


class ArmBackendError(Exception):
    """The backend could not read from the bus, enable the motors, or send a command.

    Distinguishes hardware and bus failures (such as a refused enable or an unplugged
    CAN adapter) from caller logic bugs (``RuntimeError``) and malformed arguments
    (``TypeError`` or ``ValueError``). On ``stop(TORQUE_OFF)``, this signals that the
    software could not cut torque and the operator must use the physical E-stop.
    """


def checked_real(name: str, value: object, *, positive: bool = False) -> float:
    """Return a finite real number as a float (positive if ``positive``); raise if malformed.

    The one input check for scalar quantities in hivelab, as ``checked_joint_array`` is
    for per-joint arrays.

    Raises
    ------
    TypeError
        For bool (Python counts True as the number 1), text, or any other non-real value.
    ValueError
        For NaN or inf, or with ``positive``, for 0 or a negative value.
    """
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise TypeError(f"{name} must be a real number, got {value!r}")
    number = float(value)
    if positive and not (math.isfinite(number) and number > 0):
        raise ValueError(f"{name} must be finite and positive, got {value!r}")
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite, got {value!r}")
    return number


def checked_joint_array(
    name: str,
    values: object,
    *,
    integer: bool = False,
    finite: bool = False,
    path: bool = False,
) -> np.ndarray:
    """Return a copy of one value per joint, float64 (int64 if ``integer``); raise if malformed.

    The one input check for per-joint arrays in hivelab. Finiteness is checked only on
    request, because callers differ: NaN marks an unseen motor in a ``JointState``, is a
    refusal in the safety gate, and a ``ValueError`` elsewhere (``finite``). Read-only is
    left to the caller.

    Parameters
    ----------
    name : str
        Name of the argument or field, for the error message.
    values : array_like
        Six values, joints 1-6: integers or floats (only integers if ``integer``).
    integer : bool
        Require integer values and return int64, as for sequence numbers.
    finite : bool
        Refuse NaN and inf with a ``ValueError``.
    path : bool
        Require shape (N, 6) instead of (6,): one row per waypoint, N >= 0.

    Raises
    ------
    TypeError
        For bool, text, object or complex values, floats when ``integer`` is set, or
        a dtype that cannot be cast safely (uint64 to int64, long double to float64).
    ValueError
        For any shape but (6,) (with ``path``, (N, 6)), or with ``finite``, for NaN or inf.
    """
    array = np.asarray(values)

    # NumPy would quietly turn True into 1.0 rad, the string "0.5" into 0.5, or truncate
    # a sequence number 3.7 to 3. So integer fields accept only integers, and float
    # fields integers or floats. NumPy does not count bool as an integer type.
    is_integer = np.issubdtype(array.dtype, np.integer)
    is_float = np.issubdtype(array.dtype, np.floating)
    if integer and not is_integer:
        raise TypeError(f"{name} must hold integers, got dtype {array.dtype}")
    if not integer and not (is_integer or is_float):
        raise TypeError(f"{name} must hold real numbers, got dtype {array.dtype}")
    # A path may be empty, (0, 6), but never (0, 5) or (0,): its rows must still be joints.
    if path and (array.ndim != 2 or array.shape[1] != N_JOINTS):
        raise ValueError(f"{name} must have shape (N, {N_JOINTS}), got {array.shape}")
    if not path and array.shape != (N_JOINTS,):
        raise ValueError(f"{name} must have shape ({N_JOINTS},), got {array.shape}")

    # astype always copies, so the caller's array and the result stay independent.
    # "safe" casting decides by dtype, not by value: it refuses every uint64 array, even
    # one holding 0-5, because some uint64 values would wrap to negative int64 numbers,
    # and a long double (80-bit on Linux), which float64 would round.
    checked = array.astype(np.int64 if integer else np.float64, casting="safe")
    if finite and not np.all(np.isfinite(checked)):
        raise ValueError(f"{name} must be finite, got {checked}")
    return checked


def checked_protocol_array(
    name: str, values: object, protocol_max: np.ndarray, unit: str
) -> np.ndarray:
    """Return a finite (6,) float64 copy checked against inclusive wire-encoding bounds.

    Shared by every backend (``SimArm`` and ``MotorBridgeArm``) so wire-encoding checks
    never drift apart. Values above ``protocol_max`` are refused, never clamped.

    Parameters
    ----------
    name : str
        Name of the argument, for the error message.
    values : array_like
        Six values, joints 1-6: integers or floats, finite, within ``[-bound, +bound]``.
    protocol_max : np.ndarray
        Positive finite per-joint wire-encoding ceiling (shape (6,)), such as
        ``PROTOCOL_Q_MAX_RAD``, ``PROTOCOL_DQ_MAX_RAD_S``, or ``PROTOCOL_TAU_MAX_NM``.
    unit : str
        ASCII unit string for error messages (for example ``"rad"``, ``"rad/s"``, ``"N*m"``).

    Raises
    ------
    TypeError
        If ``values`` or ``protocol_max`` fails ``checked_joint_array`` type checks, or
        ``unit`` is not a string.
    ValueError
        If ``values`` has the wrong shape, a non-finite entry, or any entry with
        ``abs(value) > protocol_max[i]``, or if ``protocol_max`` is invalid.
    """
    if not isinstance(unit, str):
        raise TypeError(f"unit must be a str, got {unit!r}")
    bounds = checked_joint_array("protocol_max", protocol_max)
    if not np.all(np.isfinite(bounds)) or np.any(bounds <= 0.0):
        raise ValueError(f"protocol_max must hold finite positive values, got {bounds}")

    array = checked_joint_array(name, values, finite=True)

    for idx in range(N_JOINTS):
        value = float(array[idx])
        bound = float(bounds[idx])
        if abs(value) > bound:
            raise ValueError(
                f"{name}[{JOINT_NAMES[idx]}] {value!r} {unit} exceeds protocol bound "
                f"{bound!r} {unit}"
            )
    return array


@dataclass(frozen=True, eq=False)
class JointState:
    """One reading of the six arm motors, taken at host time ``read_time_s``.

    The arrays are copied in and stored read-only, so after the gate has checked a
    reading, neither the caller nor the backend can change it. NaN, inf and any
    magnitude are accepted: a bad reading must reach the gate to be counted. A motor
    that has never sent a status frame reads ``age_s = inf``, NaN values, ``seq = -1``
    and ``fault_flags = 0`` (see ``ArmBackend.read_state``).

    Attributes
    ----------
    q_rad : np.ndarray
        Joint angles, shape (6,), float, in rad.
    torque_nm : np.ndarray
        Torque reported by each motor, shape (6,), float, in N·m.
    temp_c : np.ndarray
        Temperature reported by each motor (``t_mos``), shape (6,), float, in °C.
    age_s : np.ndarray
        Time since each motor's last status frame, at ``read_time_s``, shape (6,),
        float, in s. Motor i's frame arrived at ``read_time_s - age_s[i]``; the gate
        computes measured speed from these frame times.
    seq : np.ndarray
        Each motor's status-frame sequence number, shape (6,), integer.
    fault_flags : np.ndarray
        Each motor's fault bits, shape (6,), integer; 0 means no fault reported.
    read_time_s : float
        Host monotonic time (``time.monotonic()``) when the reading was taken, in s.

    Raises
    ------
    ValueError
        If an array does not have shape (6,), or ``read_time_s`` is NaN or inf.
    TypeError
        If a float field holds bool or non-numeric values, ``seq`` or ``fault_flags``
        holds anything but integers, or ``read_time_s`` is not a real number.
    """

    q_rad: np.ndarray
    torque_nm: np.ndarray
    temp_c: np.ndarray
    age_s: np.ndarray
    seq: np.ndarray
    fault_flags: np.ndarray
    read_time_s: float

    def __post_init__(self) -> None:
        """Check every field and store read-only copies of the arrays."""
        # The dataclass is frozen, so the checked copies are stored with object.__setattr__.
        for name in _FLOAT_FIELDS:
            copy = checked_joint_array(name, getattr(self, name))
            copy.flags.writeable = False
            object.__setattr__(self, name, copy)
        for name in _INT_FIELDS:
            copy = checked_joint_array(name, getattr(self, name), integer=True)
            copy.flags.writeable = False
            object.__setattr__(self, name, copy)

        # The host clock is not a motor: a bad time is a backend bug, and it would turn
        # every frame time read_time_s - age_s[i] into NaN.
        object.__setattr__(self, "read_time_s", checked_real("read_time_s", self.read_time_s))


class StopBehaviour(Enum):
    """How the motors stop; ``ArmBackend.stop`` gives the meaning of each.

    The values are exactly the allowed values of ``fault,stop_behaviour`` in
    ``tests/known_answers/robot_limits.csv``, so the CSV string maps to the enum with
    no translation table: ``StopBehaviour("hold")``.
    """

    HOLD = "hold"
    DAMP = "damp"
    TORQUE_OFF = "torque_off"


class FaultClass(Enum):
    """The four responses of ``foundation.md`` section 6, named by what the session does.

    The cause of a fault goes in the violation's reason text, not in its class. Until
    2026-12-16 the plan called the last three Class A, Class B and the backstop.
    """

    # A command the gate refuses before any of it is sent (added 2026-12-16, step 05a D2):
    # nothing moves, the session keeps its state and reports every reason; the next
    # command may be sent.
    REFUSED = "refused"
    # 90 °C with fresh feedback, no tracking or motor fault: safe park, then torque off, LATCHED.
    SAFE_PARK = "safe_park"
    # Tracking error or collision, stale or corrupt feedback, motor fault: hold and alert;
    # never move automatically.
    STOP_AND_ALERT = "stop_and_alert"
    # 125 °C, also during a safe park: torque off, LATCHED. A safe park that is refused or
    # stopped holds and alerts instead (sub-plan 08b, R3, option b). (The physical E-stop is
    # not a class: it cuts power outside the software, which then sees stale feedback.)
    BACKSTOP = "backstop"


@runtime_checkable
class ArmBackend(Protocol):
    """The methods every arm backend offers; their docstrings are the contract.

    ``isinstance(backend, ArmBackend)`` checks only that the four methods exist. Each
    backend's own tests check that it keeps every rule below. Only a backend talks to
    the motors, and every command it receives has passed the safety gate first.

    Order of checks in every method: argument errors (``TypeError``, ``ValueError``),
    then caller state errors (``RuntimeError``), then backend/bus failures
    (``ArmBackendError``).
    """

    def read_state(self) -> JointState:
        """Return the latest reading of the six motors, without waiting for a new frame.

        Never raises on a bad or stale value: stale feedback is returned with its
        ``age_s`` for the gate to judge (and for ``hivelab mirror`` to show). A motor
        that has never sent a status frame reports ``age_s = inf``; ``q_rad``,
        ``torque_nm`` and ``temp_c`` = NaN; ``seq = -1``; ``fault_flags = 0``. Never an
        age of 0.

        Raises
        ------
        ArmBackendError
            If the backend cannot read at all (bus closed or unreadable).
        """

    def enable(self, tau_ff_nm: np.ndarray) -> None:
        """Switch the motors on without a jump, holding the latest delivered measured pose.

        The first target is the latest delivered measured pose, sent with ``tau_ff_nm``:
        the gravity torque at that pose, computed by the caller with
        ``hivelab.robot.model`` and checked against ``gravity_ff_max`` by the safety
        gate. The backend has no model and no safety limits. Away from the stacked rest
        pose, enabling without ``tau_ff_nm`` would let the arm sag until the first
        command; it is also what ``stop(HOLD)`` holds with before any command, and the
        bring-up sign check passes 0, 50 or 100 % of it. If any motor has not delivered
        a valid finite pose within ``PROTOCOL_Q_MAX_RAD``, or the backend refuses to
        enable, it raises ``ArmBackendError`` and leaves no motor enabled. Checking
        whether delivered frames are fresh enough is the caller's job (safety gate and
        3-sample startup consensus), not the backend's.

        Parameters
        ----------
        tau_ff_nm : np.ndarray
            Feed-forward torque for joints 1-6, shape (6,), in N·m.

        Raises
        ------
        TypeError
            If ``tau_ff_nm`` holds bool, non-numeric, or unsafe-to-cast values.
        ValueError
            If ``tau_ff_nm`` has the wrong shape, a non-finite value, or a magnitude
            above ``PROTOCOL_TAU_MAX_NM`` (inclusive). Values are never clamped.
        RuntimeError
            If the motors are already enabled (including while in ``DAMP``).
        ArmBackendError
            If the backend refuses to enable, cannot reach the bus, or lacks a valid
            finite delivered angle within ``PROTOCOL_Q_MAX_RAD`` for any motor; no motor
            is left enabled.
        """

    def command_position(
        self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
    ) -> None:
        """Send one 50 Hz command: target angles, target speeds and feed-forward torques.

        Parameters
        ----------
        q_rad : np.ndarray
            Target angles of joints 1-6, shape (6,), in rad.
        dq_rad_s : np.ndarray
            Target speeds of joints 1-6, shape (6,), in rad/s.
        tau_ff_nm : np.ndarray
            Feed-forward torques of joints 1-6 (gravity at the commanded angles),
            shape (6,), in N·m.

        Raises
        ------
        TypeError
            If an argument holds bool, non-numeric, or unsafe-to-cast values.
        ValueError
            If an argument has the wrong shape, a non-finite value, or a magnitude
            above ``PROTOCOL_Q_MAX_RAD``, ``PROTOCOL_DQ_MAX_RAD_S``, or
            ``PROTOCOL_TAU_MAX_NM`` (inclusive). Values are never clamped.
        RuntimeError
            If the motors are not enabled, or are in ``DAMP`` (only
            ``stop(TORQUE_OFF)`` leaves ``DAMP``). The call never enables the motors or
            leaves ``DAMP`` and is never ignored.
        ArmBackendError
            If the command cannot be sent to the bus.
        """

    def stop(self, behaviour: StopBehaviour) -> None:
        """Stop motion in one of the three ways of ``StopBehaviour``.

        - ``HOLD``: the motors stay enabled at the last commanded position, with a zero
          velocity target and the last commanded feed-forward. After ``enable()`` with
          no command yet, that is the enable pose and the enable feed-forward. Raises
          ``RuntimeError`` if the motors are disabled or in ``DAMP``.
        - ``DAMP``: the motors stay enabled with position gain set to 0 and damping kept,
          so the arm sinks slowly. Only ``TORQUE_OFF`` leaves ``DAMP`` and switches the
          motors off; calling ``stop(HOLD)`` or ``command_position()`` while in ``DAMP``
          raises ``RuntimeError``. Calling ``stop(DAMP)`` again while already in
          ``DAMP`` is a harmless no-op.
        - ``TORQUE_OFF``: the motors are switched off; joints 2-3 drop unless the arm
          is folded at rest (accepted 2026-12-14). This is the only way to leave
          ``DAMP`` or switch the motors off. It is allowed in every state, sending it
          twice is harmless, and on hardware it disables motors on the bus before any
          clock or logging bookkeeping. It raises only if the command cannot be sent, so
          the caller knows to use the E-stop.

        Parameters
        ----------
        behaviour : StopBehaviour
            Which stop to perform.

        Raises
        ------
        TypeError
            If ``behaviour`` is not a ``StopBehaviour``.
        RuntimeError
            If ``behaviour`` is ``HOLD`` or ``DAMP`` and the motors are not enabled, or
            if ``behaviour`` is ``HOLD`` and the motors are in ``DAMP``: neither ever
            enables the arm or snaps back after ``DAMP``.
        ArmBackendError
            If the stop command cannot be sent (on ``TORQUE_OFF``, use the E-stop).
        """
