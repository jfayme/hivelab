"""Safety gate, first half: refuse a target pose or a commanded waypoint that breaks a limit.

Every motion command passes through ``hivelab.safety`` (AGENTS.md). This module checks
what the controller is about to command, before any of it is sent: ``check_target`` for
a pose, ``check_waypoint`` for one step between two commanded (q, dq) pairs, and
``check_path`` for every step of a path, with the reasons ``check_waypoint`` gives. What
the motors report is judged in ``feedback.py`` (``start_feedback``, ``check_state``).

Every limit comes from the ``RobotLimits`` passed in, which ``load_limits`` reads from
the human's ``robot_limits.csv``; no limit is written here. Each bound is applied
exactly as written: inclusive, with no tolerance, and nothing is ever clamped. The
definitions are the ones the limits were decided with (2026-12-14 limits analysis,
``passes()`` in ``notebooks/limits-check-2026-12-14/arm_model.py``): the tool radius is
measured from ``base_link``'s z axis, and the arm-clearance floor applies to the origins of
joints 3-6.

Two kinds of error, by cause (sub-plan 05a, D5):

- ``SafetyViolation`` with fault class ``REFUSED``: a value breaks a limit, or is NaN or
  infinite. One error lists every broken check.
- ``ValueError`` or ``TypeError``: the call itself is malformed (a wrong shape, bool or
  non-numeric values, a ``dt_s`` that is not a finite positive number): a bug in the
  caller, not a question of limits.
"""

import math
from collections.abc import Iterable

import numpy as np

from hivelab.arm.backend import FaultClass, checked_joint_array, checked_real
from hivelab.constants import FLOOR_FIRST_JOINT, JOINT_NAMES, N_JOINTS
from hivelab.robot.model import fk_origins_gravity, fk_tcp
from hivelab.safety.limits import RobotLimits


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


def float_text(value: float) -> str:
    """Return the shortest text that reads back as the same float, so a 1e-9 breach shows.

    Every reason of the safety gate, the feedback checks, the moves and the session
    writes its numbers with it.
    """
    return repr(float(value))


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


def _target_reasons(q: np.ndarray, limits: RobotLimits) -> tuple[list[str], np.ndarray]:
    """List every target check that q breaks, and return q's tool point (m) with them.

    q is a finite float array of shape (6,). One model pass serves every check, and
    the tool point serves ``check_waypoint``'s tool speed (2026-12-18 speedup).
    """
    reasons = []
    T_base_tcp, origins_m, gravity_nm = fk_origins_gravity(q)

    # Joint-space ranges, joint by joint.
    for k in range(N_JOINTS):
        joint = JOINT_NAMES[k]
        low, high = limits.joint_position_min_rad[k], limits.joint_position_max_rad[k]
        if q[k] < low:
            reasons.append(
                f"{joint} q {float_text(q[k])} rad is below "
                f"joint_position_min_rad {float_text(low)}"
            )
        if q[k] > high:
            reasons.append(
                f"{joint} q {float_text(q[k])} rad is above "
                f"joint_position_max_rad {float_text(high)}"
            )

    # Task-space box: each coordinate of the tool point between its min and max.
    tool_xyz_m = T_base_tcp[:3, 3]
    box_m = {
        "x": (limits.task_space_x_min_m, limits.task_space_x_max_m),
        "y": (limits.task_space_y_min_m, limits.task_space_y_max_m),
        "z": (limits.task_space_z_min_m, limits.task_space_z_max_m),
    }
    for i, (axis, (low, high)) in enumerate(box_m.items()):
        value = tool_xyz_m[i]
        if value < low:
            reasons.append(
                f"tool {axis} {float_text(value)} m is below "
                f"task_space_{axis}_min_m {float_text(low)}"
            )
        if value > high:
            reasons.append(
                f"tool {axis} {float_text(value)} m is above "
                f"task_space_{axis}_max_m {float_text(high)}"
            )

    # Task-space tool radius from base_link's z axis: outside base keep-out, inside reach.
    radius_m = math.hypot(tool_xyz_m[0], tool_xyz_m[1])
    keepout_m, reach_m = limits.task_space_base_keepout_radius_m, limits.task_space_reach_max_m
    if radius_m < keepout_m:
        reasons.append(
            f"tool radius {float_text(radius_m)} m is below "
            f"task_space_base_keepout_radius_m {float_text(keepout_m)}"
        )
    if radius_m > reach_m:
        reasons.append(
            f"tool radius {float_text(radius_m)} m is above "
            f"task_space_reach_max_m {float_text(reach_m)}"
        )

    # Arm-clearance floor: the tool point alone misses poses where the elbow or wrist dips
    # low, for example joint 4 below the floor while the tool is high (sub-plan 05a, §2).
    floor_m = limits.arm_clearance_joint_z_min_m
    for k in range(FLOOR_FIRST_JOINT - 1, N_JOINTS):  # joints 3-6; row k is joint k + 1
        z = origins_m[k, 2]
        if z < floor_m:
            reasons.append(
                f"{JOINT_NAMES[k]} origin z {float_text(z)} m is below "
                f"arm_clearance_joint_z_min_m {float_text(floor_m)}"
            )

    # Joint-space gravity feed-forward at q (ADR-0006: at commanded q, never clamped).
    for k in range(N_JOINTS):
        cap = limits.joint_gravity_ff_max_nm[k]
        if abs(gravity_nm[k]) > cap:
            reasons.append(
                f"{JOINT_NAMES[k]} gravity feed-forward {float_text(gravity_nm[k])} N*m is "
                f"beyond joint_gravity_ff_max_nm {float_text(cap)} in magnitude"
            )

    return reasons, tool_xyz_m


def check_target(q_rad: np.ndarray, limits: RobotLimits) -> None:
    """Refuse a target pose that breaks any limit.

    Checks the joint-space ranges; the tool point inside the task-space box; the tool
    radius from ``base_link``'s z axis between the base keep-out and the reach; the
    origins of joints 3-6 at or above the arm-clearance floor; and the joint-space
    gravity feed-forward within its cap.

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
    q = checked_joint_array("q_rad", q_rad)
    _refuse_non_finite({"q_rad": q})
    reasons, _ = _target_reasons(q, limits)
    if reasons:
        raise SafetyViolation(reasons, FaultClass.REFUSED)


def _chord_speed_m_s(tool_prev_m: np.ndarray, tool_next_m: np.ndarray, dt: float) -> float:
    """Return the distance between two tool points over dt, in m/s (D4)."""
    return float(np.linalg.norm(tool_next_m - tool_prev_m)) / dt


def tool_speed_m_s(q_prev_rad: np.ndarray, q_next_rad: np.ndarray, dt_s: float) -> float:
    """Chord speed of the tool point: distance between its positions at two poses over dt.

    ``check_waypoint`` and Inc 6's planner (``path_tool_speeds_m_s``) compute the same
    chord from the same tool points, so a planned trajectory passes the gate by
    construction (sub-plan 05a, D4). Inside a 20 ms step the true path speed exceeds
    the chord speed by a relative kappa**2 * s**2 / 24, for a path of curvature kappa
    and a step length s: under 0.05% at 0.25 m/s on a 5 cm radius.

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
    dt = checked_real("dt_s", dt_s, positive=True)
    tool_next_m = fk_tcp(q_next_rad)[:3, 3]
    tool_prev_m = fk_tcp(q_prev_rad)[:3, 3]
    return _chord_speed_m_s(tool_prev_m, tool_next_m, dt)


def path_tool_speeds_m_s(
    q_start_rad: np.ndarray, q_path_rad: np.ndarray, dt_s: float
) -> list[float]:
    """Tool speed of each step of a path, exactly as ``check_waypoint`` computes it.

    Step i goes from row i - 1 of ``q_path_rad`` (``q_start_rad`` for i = 0) to row i.
    Each pose's tool point is computed once, so N waypoints cost N + 1 model passes
    instead of 2N (2026-12-18 speedup).

    Parameters
    ----------
    q_start_rad : np.ndarray
        Angles where the path starts, shape (6,), in rad.
    q_path_rad : np.ndarray
        The path's waypoints, shape (N, 6), in rad.
    dt_s : float
        Time between two waypoints, in s.

    Returns
    -------
    list of float
        N tool speeds, in m/s.

    Raises
    ------
    ValueError, TypeError
        As ``tool_speed_m_s``; also for a path that is not of shape (N, 6), even an
        empty one (08b sci-review MINOR 3).
    """
    dt = checked_real("dt_s", dt_s, positive=True)
    q_path = checked_joint_array("q_path_rad", q_path_rad, path=True)
    previous_m = fk_tcp(q_start_rad)[:3, 3]
    speeds = []
    for q_next in q_path:
        next_m = fk_tcp(q_next)[:3, 3]
        speeds.append(_chord_speed_m_s(previous_m, next_m, dt))
        previous_m = next_m
    return speeds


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
    q_prev = checked_joint_array("q_prev_rad", q_prev_rad)
    dq_prev = checked_joint_array("dq_prev_rad_s", dq_prev_rad_s)
    q_next = checked_joint_array("q_next_rad", q_next_rad)
    dq_next = checked_joint_array("dq_next_rad_s", dq_next_rad_s)
    dt = checked_real("dt_s", dt_s, positive=True)
    _refuse_non_finite(
        {
            "q_prev_rad": q_prev,
            "dq_prev_rad_s": dq_prev,
            "q_next_rad": q_next,
            "dq_next_rad_s": dq_next,
        }
    )

    tool_prev_m = fk_tcp(q_prev)[:3, 3]
    reasons, _ = _step_reasons(q_prev, dq_prev, q_next, dq_next, dt, limits, tool_prev_m)
    if reasons:
        raise SafetyViolation(reasons, FaultClass.REFUSED)


def _step_reasons(
    q_prev: np.ndarray,
    dq_prev: np.ndarray,
    q_next: np.ndarray,
    dq_next: np.ndarray,
    dt: float,
    limits: RobotLimits,
    tool_prev_m: np.ndarray,
) -> tuple[list[str], np.ndarray]:
    """List every check one finite step breaks, as ``check_waypoint`` words them.

    Returns q_next's tool point (m) with them, which is the next step's ``tool_prev_m``.
    """
    reasons, tool_next_m = _target_reasons(q_next, limits)

    # Joint-space speed and acceleration, joint by joint.
    v_max = limits.joint_velocity_max_rad_s
    a_max = limits.joint_acceleration_max_rad_s2
    commanded_speed = np.abs(dq_next)
    step_speed = np.abs(q_next - q_prev) / dt
    acceleration = np.abs(dq_next - dq_prev) / dt
    for k in range(N_JOINTS):
        joint = JOINT_NAMES[k]
        if commanded_speed[k] > v_max[k]:
            reasons.append(
                f"{joint} commanded speed |dq_next| {float_text(commanded_speed[k])} rad/s is "
                f"above joint_velocity_max_rad_s {float_text(v_max[k])}"
            )
        if step_speed[k] > v_max[k]:
            reasons.append(
                f"{joint} step speed |q_next - q_prev| / dt {float_text(step_speed[k])} rad/s is "
                f"above joint_velocity_max_rad_s {float_text(v_max[k])}"
            )
        if acceleration[k] > a_max[k]:
            reasons.append(
                f"{joint} acceleration |dq_next - dq_prev| / dt {float_text(acceleration[k])} "
                f"rad/s^2 is above joint_acceleration_max_rad_s2 {float_text(a_max[k])}"
            )

    # Task-space tool speed (chord speed, D4), between the two steps' tool points.
    tool_speed = _chord_speed_m_s(tool_prev_m, tool_next_m, dt)
    if tool_speed > limits.task_space_tcp_speed_max_m_s:
        reasons.append(
            f"tool speed {float_text(tool_speed)} m/s is above "
            f"task_space_tcp_speed_max_m_s {float_text(limits.task_space_tcp_speed_max_m_s)}"
        )
    return reasons, tool_next_m


def check_path(
    q_start_rad: np.ndarray,
    dq_start_rad_s: np.ndarray,
    q_path_rad: np.ndarray,
    dq_path_rad_s: np.ndarray,
    dt_s: float,
    limits: RobotLimits,
) -> None:
    """Refuse a path at its first step that ``check_waypoint`` would refuse.

    Step i goes from row i - 1 of the path ((q_start, dq_start) for i = 0) to row i. The
    reasons are exactly those of ``check_waypoint`` for that step, each prefixed with
    "waypoint i of N: " (i from 1), as ``move_joints`` reports them. The inputs are
    checked once for the whole path, and each step reuses the tool point of the step
    before, so a move is checked in one model pass per waypoint (sub-plan 08b
    follow-up, your decision D2: the check before a move's first send must stay well
    under ``feedback_age_max_s``).

    Parameters
    ----------
    q_start_rad, dq_start_rad_s : np.ndarray
        Commanded angles (rad) and joint speeds (rad/s) where the path starts, shape (6,).
    q_path_rad, dq_path_rad_s : np.ndarray
        The path's commanded angles (rad) and joint speeds (rad/s), shape (N, 6), N >= 0.
    dt_s : float
        Time between two waypoints, in s (0.02 at 50 Hz).
    limits : RobotLimits
        The limits to check against, from ``load_limits``.

    Raises
    ------
    SafetyViolation
        Fault class ``REFUSED``, listing every broken check of the first refused step;
        also for NaN or inf, at the first step that holds one.
    ValueError, TypeError
        For a wrong shape (the two path arrays must have the same one), bool or
        non-numeric values, a ``dt_s`` that is not a finite positive number, or
        ``limits`` that is not a ``RobotLimits``.
    """
    if not isinstance(limits, RobotLimits):
        raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
    q_start = checked_joint_array("q_start_rad", q_start_rad)
    dq_start = checked_joint_array("dq_start_rad_s", dq_start_rad_s)
    q_path = checked_joint_array("q_path_rad", q_path_rad, path=True)
    dq_path = checked_joint_array("dq_path_rad_s", dq_path_rad_s, path=True)
    if dq_path.shape != q_path.shape:
        raise ValueError(
            f"dq_path_rad_s must have the shape of q_path_rad {q_path.shape}, got {dq_path.shape}"
        )
    dt = checked_real("dt_s", dt_s, positive=True)

    # Which steps hold a NaN or inf, found once: step i uses rows i - 1 and i (the start
    # for i = 0). Only those steps pay for the per-step finiteness check.
    start_finite = bool(np.all(np.isfinite(q_start)) and np.all(np.isfinite(dq_start)))
    row_finite = np.all(np.isfinite(q_path), axis=1) & np.all(np.isfinite(dq_path), axis=1)
    n = len(q_path)
    tool_prev_m = None  # the tool point of the step's start, once known
    for i in range(n):
        if i == 0:
            q_prev, dq_prev, prev_finite = q_start, dq_start, start_finite
        else:
            q_prev, dq_prev, prev_finite = q_path[i - 1], dq_path[i - 1], row_finite[i - 1]
        q_next, dq_next = q_path[i], dq_path[i]
        try:
            if not (prev_finite and row_finite[i]):
                _refuse_non_finite(
                    {
                        "q_prev_rad": q_prev,
                        "dq_prev_rad_s": dq_prev,
                        "q_next_rad": q_next,
                        "dq_next_rad_s": dq_next,
                    }
                )
            if tool_prev_m is None:
                tool_prev_m = fk_tcp(q_prev)[:3, 3]
            reasons, tool_prev_m = _step_reasons(
                q_prev, dq_prev, q_next, dq_next, dt, limits, tool_prev_m
            )
            if reasons:
                raise SafetyViolation(reasons, FaultClass.REFUSED)
        except SafetyViolation as refusal:
            # This prefix is read by replay.py (09b).
            prefixed = [f"waypoint {i + 1} of {n}: {reason}" for reason in refusal.reasons]
            raise SafetyViolation(prefixed, FaultClass.REFUSED) from None
