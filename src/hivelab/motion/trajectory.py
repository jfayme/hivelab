"""Minimum-jerk joint moves, timed to the station's speed and acceleration caps.

A move from q_start to q_goal follows the straight line in joint space with the
minimum-jerk timing s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, tau = t / T (Flash and
Hogan 1985, J. Neurosci. 5(7):1688-1703): it starts and ends at rest, with zero
acceleration. Its duration T is the fewest whole 50 Hz cycles that keep every joint's
peak speed and acceleration within its caps and every 20 ms tool step within the tool
speed cap (sub-plan 06, D1-D3). Units are SI: rad, rad/s, m/s, s.

The planner plans; the safety gate refuses (D4). It does not check targets or the
workspace: Inc 8a runs ``check_waypoint`` on every waypoint before moving.
"""

import math

import numpy as np

from hivelab.arm.backend import N_JOINTS
from hivelab.safety.gate import tool_speed_m_s
from hivelab.safety.limits import RobotLimits

CONTROL_PERIOD_S = 0.02  # 50 Hz streaming: ADR-0006 design constant, not a CSV row

# Peaks of the minimum-jerk profile, from its polynomial: the speed peak is
# s'(1/2) = 15/8, and the acceleration peak is |s''| = 10/sqrt(3) at
# tau = 1/2 +- sqrt(3)/6. (foundation.md rounds the second to 5.774.)
_PEAK_SPEED = 15 / 8
_PEAK_ACCELERATION = 10 / math.sqrt(3)

# Joint peaks are planned this far (relative) under each cap, so a sampled value with
# rounding in its last digit can never land above an inclusive bound: 3.5e-10 rad/s
# under 0.35 rad/s (D3). It can add one cycle to a move; it changes no limit.
_JOINT_CAP_GUARD = 1e-9


def _checked_angles(name: str, values: np.ndarray) -> np.ndarray:
    """Return a float copy of six finite joint angles; raise if the call is malformed."""
    array = np.asarray(values)

    # NumPy would quietly read True as 1.0 and the string "0.5" as 0.5, so only integer
    # or float input is accepted. NumPy does not count bool as an integer type.
    is_integer = np.issubdtype(array.dtype, np.integer)
    is_float = np.issubdtype(array.dtype, np.floating)
    if not (is_integer or is_float):
        raise TypeError(f"{name} must hold real numbers, got dtype {array.dtype}")
    if array.shape != (N_JOINTS,):
        raise ValueError(f"{name} must have shape ({N_JOINTS},), got {array.shape}")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be finite, got {array}")
    return array.astype(np.float64)


def _profile(tau: np.ndarray) -> np.ndarray:
    """Fraction of the move done at normalised time tau: s(tau), from 0 to 1."""
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5


def _profile_rate(tau: np.ndarray) -> np.ndarray:
    """Return the profile's derivative ds/dtau, zero at both ends."""
    return 30 * tau**2 - 60 * tau**3 + 30 * tau**4


def _joint_peaks_within_caps(distance_rad: np.ndarray, n_cycles: int, limits: RobotLimits) -> bool:
    """Check that a move of n_cycles keeps every joint's peaks within its guarded caps."""
    duration_s = n_cycles * CONTROL_PERIOD_S
    peak_speed = _PEAK_SPEED * distance_rad / duration_s
    peak_acceleration = _PEAK_ACCELERATION * distance_rad / duration_s**2
    speed_ok = peak_speed <= limits.velocity_max_rad_s * (1 - _JOINT_CAP_GUARD)
    acceleration_ok = peak_acceleration <= limits.acceleration_max_rad_s2 * (1 - _JOINT_CAP_GUARD)
    return bool(np.all(speed_ok) and np.all(acceleration_ok))


def _joint_cycles(distance_rad: np.ndarray, limits: RobotLimits) -> int:
    """Fewest cycles whose joint peaks stay within the guarded caps (D1, D3)."""
    # Closed form: T >= (15/8) |dq| / v and T >= sqrt((10/sqrt(3)) |dq| / a), joint by joint.
    v_cap = limits.velocity_max_rad_s * (1 - _JOINT_CAP_GUARD)
    a_cap = limits.acceleration_max_rad_s2 * (1 - _JOINT_CAP_GUARD)
    duration_s = max(
        np.max(_PEAK_SPEED * distance_rad / v_cap),
        np.max(np.sqrt(_PEAK_ACCELERATION * distance_rad / a_cap)),
    )
    n_cycles = max(1, math.ceil(duration_s / CONTROL_PERIOD_S))

    # Rounding can put the closed form one cycle off either way, so settle on the
    # comparison itself: the smallest n that passes, with n - 1 failing.
    while not _joint_peaks_within_caps(distance_rad, n_cycles, limits):
        n_cycles += 1
    while n_cycles > 1 and _joint_peaks_within_caps(distance_rad, n_cycles - 1, limits):
        n_cycles -= 1
    return n_cycles


def _waypoints(
    q_start: np.ndarray, q_goal: np.ndarray, n_cycles: int
) -> tuple[np.ndarray, np.ndarray]:
    """Positions and speeds of waypoints 1..n at t = i * CONTROL_PERIOD_S (D5)."""
    delta_q = q_goal - q_start
    duration_s = n_cycles * CONTROL_PERIOD_S
    tau = np.arange(1, n_cycles + 1) / n_cycles
    q = q_start + np.outer(_profile(tau), delta_q)
    dq = np.outer(_profile_rate(tau), delta_q) / duration_s

    # The last waypoint is the goal itself, at rest: q_start + delta_q can differ from
    # q_goal in the last digit, and 0 * (negative) would give -0.0.
    q[-1] = q_goal
    dq[-1] = 0.0
    return q, dq


def _peak_tool_speed_m_s(q_start: np.ndarray, q: np.ndarray) -> float:
    """Largest 20 ms tool speed along the waypoints, from q_start, as the gate computes it."""
    peak = 0.0
    previous = q_start
    for q_next in q:
        peak = max(peak, tool_speed_m_s(previous, q_next, CONTROL_PERIOD_S))
        previous = q_next
    return peak


def min_jerk_trajectory(
    q_start_rad: np.ndarray, q_goal_rad: np.ndarray, limits: RobotLimits
) -> tuple[np.ndarray, np.ndarray]:
    """Waypoints of the fastest minimum-jerk move from q_start to q_goal within the caps.

    Waypoint i (i = 1..N) is at t = i * ``CONTROL_PERIOD_S``:
    q_i = q_start + dq * s(i / N) and dq_i = dq * s'(i / N) / T, with T = N * 0.02 s.
    N is the fewest cycles for which every joint's peak speed (15/8) |dq| / T and peak
    acceleration (10/sqrt(3)) |dq| / T**2 stay within its caps (less 1e-9, D3), and
    every 20 ms tool speed, measured with the gate's ``tool_speed_m_s`` from q_start
    on, stays within ``tcp_speed_max_m_s`` (D2). So every waypoint passes the speed
    and acceleration checks of ``check_waypoint``, starting from (q_start, 0). Targets
    and the workspace are not checked here (D4).

    Parameters
    ----------
    q_start_rad : np.ndarray
        Joint angles where the move starts, shape (6,), in rad: the pose the arm is
        commanded to hold. It is not a waypoint.
    q_goal_rad : np.ndarray
        Joint angles where the move ends, shape (6,), in rad.
    limits : RobotLimits
        The caps to plan within, from ``load_limits``.

    Returns
    -------
    q_rad : np.ndarray
        Commanded angles, shape (N, 6), in rad, read-only. The last row is exactly
        q_goal. N = 0 when q_goal equals q_start.
    dq_rad_s : np.ndarray
        Commanded joint speeds, shape (N, 6), in rad/s, read-only. The last row is 0.

    Raises
    ------
    ValueError, TypeError
        For a wrong shape, bool or non-numeric angles, NaN or inf, or ``limits`` that
        is not a ``RobotLimits``.
    """
    if not isinstance(limits, RobotLimits):
        raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
    q_start = _checked_angles("q_start_rad", q_start_rad)
    q_goal = _checked_angles("q_goal_rad", q_goal_rad)

    # No move: no waypoint.
    if np.array_equal(q_start, q_goal):
        q = np.empty((0, N_JOINTS))
        dq = np.empty((0, N_JOINTS))
    else:
        # Joint caps first (closed form), then the tool cap on the actual waypoints.
        n_joint = _joint_cycles(np.abs(q_goal - q_start), limits)
        n_cycles = n_joint
        q, dq = _waypoints(q_start, q_goal, n_cycles)
        tool_cap = limits.tcp_speed_max_m_s
        peak = _peak_tool_speed_m_s(q_start, q)

        # Tool speeds scale about as 1 / T, so grow by peak / cap, at least one cycle.
        while peak > tool_cap:
            n_cycles = max(n_cycles + 1, math.ceil(n_cycles * peak / tool_cap))
            q, dq = _waypoints(q_start, q_goal, n_cycles)
            peak = _peak_tool_speed_m_s(q_start, q)

        # The jump can overshoot: step back while one cycle fewer also passes, never
        # below the joint duration.
        while n_cycles > n_joint:
            q_fewer, dq_fewer = _waypoints(q_start, q_goal, n_cycles - 1)
            if _peak_tool_speed_m_s(q_start, q_fewer) > tool_cap:
                break
            n_cycles, q, dq = n_cycles - 1, q_fewer, dq_fewer

    q.flags.writeable = False
    dq.flags.writeable = False
    return q, dq
