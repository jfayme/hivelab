"""Safety gate, first half: refuse a target pose or a commanded waypoint that breaks a limit.

Every motion command passes through ``hivelab.safety`` (AGENTS.md). This module checks
what the controller is about to command, before any of it is sent: ``check_target`` for
a pose, ``check_waypoint`` for one step between two commanded (q, dq) pairs. The checks
on feedback (``check_state``) come in step 5b.

Every limit comes from the ``RobotLimits`` passed in, which ``load_limits`` reads from
the human's ``robot_limits.csv``; no limit is written here. Each bound is applied
exactly as written: inclusive, with no tolerance, and nothing is ever clamped. The
definitions are the ones the limits were decided with (2026-12-14 limits analysis,
``passes()`` in ``notebooks/limits-check-2026-12-14/arm_model.py``): the tool radius is
measured from ``base_link``'s z axis, and the joint floor applies to the origins of
joints 3-6.

Two kinds of error, by cause (sub-plan 05a, D5):

- ``SafetyViolation`` with fault class ``REFUSED``: a value breaks a limit, or is NaN or
  infinite. One error lists every broken check.
- ``ValueError`` or ``TypeError``: the call itself is malformed (a wrong shape, bool or
  non-numeric values, a ``dt_s`` that is not a finite positive number): a bug in the
  caller, not a question of limits.
"""

import math
import numbers
from collections.abc import Iterable

import numpy as np

from hivelab.arm.backend import N_JOINTS, FaultClass
from hivelab.robot.model import fk_tcp, gravity_torque_nm, joint_origins_m
from hivelab.safety.limits import RobotLimits

# The joint floor applies to joints 3-6. Joint 1 turns about the vertical axis, so the
# origins of joints 1 and 2 never change height.
_FLOOR_FIRST_JOINT = 3


class SafetyViolation(Exception):
    """A command broke at least one limit; none of it may be sent.

    Attributes
    ----------
    reasons : tuple of str
        One line per broken check, naming the limit field and both values.
    fault_class : FaultClass
        What the session does about it; ``REFUSED`` for every refusal of this module.
    """

    def __init__(self, reasons: Iterable[str], fault_class: FaultClass) -> None:
        # A bare string is iterable too: "stale feedback" would become 14 one-letter
        # reasons. So reasons must be a collection, never one string.
        if isinstance(reasons, str | bytes):
            raise TypeError(
                f"reasons must be a collection of strings, got one {type(reasons).__name__}"
            )
        reasons = tuple(reasons)

        # A violation without a reason, or with a blank one, would stop the arm without
        # saying why.
        if not reasons:
            raise ValueError("a SafetyViolation needs at least one reason")
        for reason in reasons:
            if not isinstance(reason, str):
                raise TypeError(f"each reason must be a string, got {reason!r}")
            if not reason.strip():
                raise ValueError(f"each reason must say why, got {reason!r}")
        if not isinstance(fault_class, FaultClass):
            raise TypeError(f"fault_class must be a FaultClass, got {fault_class!r}")
        message = f"{fault_class.value}: {len(reasons)} broken check(s)\n"
        super().__init__(message + "\n".join(f"- {reason}" for reason in reasons))
        self.reasons = reasons
        self.fault_class = fault_class


def _text(value: float) -> str:
    """Shortest text that reads back as the same float, so a 1e-9 breach is visible."""
    return repr(float(value))


def _checked_joint_array(name: str, values: np.ndarray) -> np.ndarray:
    """Return a float copy of one value per joint; raise if the call is malformed."""
    array = np.asarray(values)

    # NumPy would quietly read True as 1.0 and the string "0.5" as 0.5, so only integer
    # or float input is accepted. NumPy does not count bool as an integer type.
    is_integer = np.issubdtype(array.dtype, np.integer)
    is_float = np.issubdtype(array.dtype, np.floating)
    if not (is_integer or is_float):
        raise TypeError(f"{name} must hold real numbers, got dtype {array.dtype}")
    if array.shape != (N_JOINTS,):
        raise ValueError(f"{name} must have shape ({N_JOINTS},), got {array.shape}")
    return array.astype(np.float64)


def _checked_dt(dt_s: float) -> float:
    """Return dt_s as a float; raise unless it is a finite positive number of seconds."""
    # Python counts True as the number 1, which would silently mean dt = 1 s.
    if isinstance(dt_s, bool) or not isinstance(dt_s, numbers.Real):
        raise TypeError(f"dt_s must be a real number, got {dt_s!r}")
    if not (math.isfinite(dt_s) and dt_s > 0):
        raise ValueError(f"dt_s must be finite and positive, got {dt_s!r}")
    return float(dt_s)


def _refuse_non_finite(arrays: dict[str, np.ndarray]) -> None:
    """Raise a SafetyViolation naming every array that holds NaN or inf."""
    # This runs before any limit or model function: a NaN compares False with every
    # bound, so it would pass the limit checks, and the model functions would raise
    # ValueError instead of a refusal.
    reasons = []
    for name, array in arrays.items():
        if not np.all(np.isfinite(array)):
            reasons.append(f"{name} must be finite, got {array}")
    if reasons:
        raise SafetyViolation(reasons, FaultClass.REFUSED)


def _target_reasons(q: np.ndarray, limits: RobotLimits) -> list[str]:
    """List every target check that q breaks; q is a finite float array of shape (6,)."""
    reasons = []

    # Joint ranges, joint by joint.
    for k in range(N_JOINTS):
        joint = f"joint{k + 1}"
        low, high = limits.position_min_rad[k], limits.position_max_rad[k]
        if q[k] < low:
            reasons.append(f"{joint} q {_text(q[k])} rad is below position_min_rad {_text(low)}")
        if q[k] > high:
            reasons.append(f"{joint} q {_text(q[k])} rad is above position_max_rad {_text(high)}")

    # Tool box: each coordinate of the tool point between its min and max.
    tool_xyz_m = fk_tcp(q)[:3, 3]
    box_m = {
        "x": (limits.workspace_x_min_m, limits.workspace_x_max_m),
        "y": (limits.workspace_y_min_m, limits.workspace_y_max_m),
        "z": (limits.workspace_z_min_m, limits.workspace_z_max_m),
    }
    for i, (axis, (low, high)) in enumerate(box_m.items()):
        value = tool_xyz_m[i]
        if value < low:
            reasons.append(
                f"tool {axis} {_text(value)} m is below workspace_{axis}_min_m {_text(low)}"
            )
        if value > high:
            reasons.append(
                f"tool {axis} {_text(value)} m is above workspace_{axis}_max_m {_text(high)}"
            )

    # Tool radius from base_link's z axis: outside the base keep-out, inside the reach.
    radius_m = math.hypot(tool_xyz_m[0], tool_xyz_m[1])
    keepout_m, reach_m = limits.workspace_base_keepout_radius_m, limits.workspace_reach_max_m
    if radius_m < keepout_m:
        reasons.append(
            f"tool radius {_text(radius_m)} m is below "
            f"workspace_base_keepout_radius_m {_text(keepout_m)}"
        )
    if radius_m > reach_m:
        reasons.append(
            f"tool radius {_text(radius_m)} m is above workspace_reach_max_m {_text(reach_m)}"
        )

    # Joint floor: the tool point alone misses poses where the elbow or wrist dips low,
    # for example joint 4 below the floor while the tool is high (sub-plan 05a, section 2).
    floor_m = limits.workspace_joint_z_min_m
    origins_z_m = joint_origins_m(q)[_FLOOR_FIRST_JOINT - 1 :, 2]  # row k - 1 is joint k
    for joint_number, z in enumerate(origins_z_m, start=_FLOOR_FIRST_JOINT):
        if z < floor_m:
            reasons.append(
                f"joint{joint_number} origin z {_text(z)} m is below "
                f"workspace_joint_z_min_m {_text(floor_m)}"
            )

    # Gravity feed-forward at q (ADR-0006: computed at the commanded q, never clamped).
    gravity_nm = gravity_torque_nm(q)
    for k in range(N_JOINTS):
        cap = limits.gravity_ff_max_nm[k]
        if abs(gravity_nm[k]) > cap:
            reasons.append(
                f"joint{k + 1} gravity feed-forward {_text(gravity_nm[k])} N*m is beyond "
                f"gravity_ff_max_nm {_text(cap)} in magnitude"
            )

    return reasons


def check_target(q_rad: np.ndarray, limits: RobotLimits) -> None:
    """Refuse a target pose that breaks any limit.

    Checks the joint ranges; the tool point inside the workspace box; the tool radius
    from ``base_link``'s z axis between the base keep-out and the reach; the origins of
    joints 3-6 at or above the joint floor; and the gravity feed-forward within its cap.

    Parameters
    ----------
    q_rad : np.ndarray
        Angles of joints 1-6, shape (6,), in rad.
    limits : RobotLimits
        The limits to check against, from ``load_limits``.

    Raises
    ------
    SafetyViolation
        Fault class ``REFUSED``, listing every broken check; also for NaN or inf.
    ValueError, TypeError
        For a wrong shape, bool or non-numeric angles, or ``limits`` that is not a
        ``RobotLimits``.
    """
    if not isinstance(limits, RobotLimits):
        raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
    q = _checked_joint_array("q_rad", q_rad)
    _refuse_non_finite({"q_rad": q})
    reasons = _target_reasons(q, limits)
    if reasons:
        raise SafetyViolation(reasons, FaultClass.REFUSED)


def tool_speed_m_s(q_prev_rad: np.ndarray, q_next_rad: np.ndarray, dt_s: float) -> float:
    """Chord speed of the tool point: distance between its positions at two poses over dt.

    Inc 6 times its moves with this same function, so a planned trajectory passes the
    gate by construction (sub-plan 05a, D4). Inside a 20 ms step the true path speed
    exceeds the chord speed by a relative kappa**2 * s**2 / 24, for a path of curvature
    kappa and a step length s: under 0.05% at 0.25 m/s on a 5 cm radius.

    Parameters
    ----------
    q_prev_rad, q_next_rad : np.ndarray
        Angles of joints 1-6 at the two poses, shape (6,), in rad.
    dt_s : float
        Time between the two poses, in s.

    Returns
    -------
    float
        Tool speed, in m/s.

    Raises
    ------
    ValueError, TypeError
        For a wrong shape, bool or non-numeric angles, or NaN or inf (as the model
        functions do); for a ``dt_s`` that is not a finite positive number.
    """
    dt = _checked_dt(dt_s)
    step_m = fk_tcp(q_next_rad)[:3, 3] - fk_tcp(q_prev_rad)[:3, 3]
    return float(np.linalg.norm(step_m)) / dt


def check_waypoint(
    q_prev_rad: np.ndarray,
    dq_prev_rad_s: np.ndarray,
    q_next_rad: np.ndarray,
    dq_next_rad_s: np.ndarray,
    dt_s: float,
    limits: RobotLimits,
) -> None:
    """Refuse a commanded step from (q_prev, dq_prev) to (q_next, dq_next) that breaks a limit.

    Checks every target check on ``q_next``; the commanded speed ``|dq_next|``; the step
    speed ``|q_next - q_prev| / dt``, which catches a position jump whose dq says 0; the
    acceleration ``|dq_next - dq_prev| / dt``; and the tool speed. All broken checks,
    target ones included, are listed in one error.

    Parameters
    ----------
    q_prev_rad, q_next_rad : np.ndarray
        Commanded angles of joints 1-6 at the two waypoints, shape (6,), in rad.
    dq_prev_rad_s, dq_next_rad_s : np.ndarray
        Commanded joint speeds at the two waypoints, shape (6,), in rad/s.
    dt_s : float
        Time between the two waypoints, in s (0.02 at 50 Hz).
    limits : RobotLimits
        The limits to check against, from ``load_limits``.

    Raises
    ------
    SafetyViolation
        Fault class ``REFUSED``, listing every broken check; also for NaN or inf.
    ValueError, TypeError
        For a wrong shape, bool or non-numeric values, a ``dt_s`` that is not a
        finite positive number, or ``limits`` that is not a ``RobotLimits``.
    """
    if not isinstance(limits, RobotLimits):
        raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
    q_prev = _checked_joint_array("q_prev_rad", q_prev_rad)
    dq_prev = _checked_joint_array("dq_prev_rad_s", dq_prev_rad_s)
    q_next = _checked_joint_array("q_next_rad", q_next_rad)
    dq_next = _checked_joint_array("dq_next_rad_s", dq_next_rad_s)
    dt = _checked_dt(dt_s)
    _refuse_non_finite(
        {
            "q_prev_rad": q_prev,
            "dq_prev_rad_s": dq_prev,
            "q_next_rad": q_next,
            "dq_next_rad_s": dq_next,
        }
    )

    reasons = _target_reasons(q_next, limits)

    # Joint speed and acceleration, joint by joint.
    v_max = limits.velocity_max_rad_s
    a_max = limits.acceleration_max_rad_s2
    commanded_speed = np.abs(dq_next)
    step_speed = np.abs(q_next - q_prev) / dt
    acceleration = np.abs(dq_next - dq_prev) / dt
    for k in range(N_JOINTS):
        joint = f"joint{k + 1}"
        if commanded_speed[k] > v_max[k]:
            reasons.append(
                f"{joint} commanded speed |dq_next| {_text(commanded_speed[k])} rad/s is above "
                f"velocity_max_rad_s {_text(v_max[k])}"
            )
        if step_speed[k] > v_max[k]:
            reasons.append(
                f"{joint} step speed |q_next - q_prev| / dt {_text(step_speed[k])} rad/s is "
                f"above velocity_max_rad_s {_text(v_max[k])}"
            )
        if acceleration[k] > a_max[k]:
            reasons.append(
                f"{joint} acceleration |dq_next - dq_prev| / dt {_text(acceleration[k])} "
                f"rad/s^2 is above acceleration_max_rad_s2 {_text(a_max[k])}"
            )

    # Tool speed (chord speed, D4).
    tool_speed = tool_speed_m_s(q_prev, q_next, dt)
    if tool_speed > limits.tcp_speed_max_m_s:
        reasons.append(
            f"tool speed {_text(tool_speed)} m/s is above "
            f"tcp_speed_max_m_s {_text(limits.tcp_speed_max_m_s)}"
        )

    if reasons:
        raise SafetyViolation(reasons, FaultClass.REFUSED)
