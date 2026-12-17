"""Simulated 6-DOF arm backend with deterministic clock and on-demand fault injection.

``SimArm`` implements ``ArmBackend`` so ``move_joints`` (Inc 8a), ``ArmController``
(Inc 8b) and ``hivelab mirror`` (Inc 9) can run and be drilled on every safety fault
without hardware. None of its parameters is a safety limit, and nothing here reads
``robot_limits.csv``. Units are SI: rad, rad/s, N·m, s, and °C.

What the sim models (sub-plan 07, D1-D6):
- Time comes from an injected clock (``ManualClock`` for tests, ``time.monotonic`` by
  default) and advances only when a method or ``true_q_rad`` is called.
- While enabled and tracking, each unjammed joint follows the exact first-order lag
  ``q(t) = q_cmd + (q0 - q_cmd) * exp(-t / time_constant_s)``.
- Each motor emits status frames on the fixed grid ``t0 + k * frame_period_s``
  (k = 0, 1, 2, ...), sampled once time moves strictly past ``t_sample`` and delivered
  ``latency_s`` later; ``read_state()`` returns the newest frame that arrived strictly
  before now, so ``age_s`` is always > 0.
- Seven fault injectors cover temperature, implausible readings, fault flags, jams,
  paused feedback, refused enable, and bus loss.

What the sim leaves out (D7, checked on real hardware at Gate 3 and Inc 13): gravity
(``DAMP`` and ``TORQUE_OFF`` freeze joints rather than dropping them), inertia and
overshoot, self-heating, jam torque rise, the 16-bit encoder grid, per-motor frame
phase, MIT reply frames, and motors cutting themselves off internally.
"""

import math
import numbers
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal

import numpy as np

from hivelab.arm.backend import (
    ArmBackendError,
    JointState,
    StopBehaviour,
    checked_protocol_array,
)
from hivelab.constants import (
    N_JOINTS,
    PROTOCOL_DQ_MAX_RAD_S,
    PROTOCOL_Q_MAX_RAD,
    PROTOCOL_TAU_MAX_NM,
)


def _read_only_copy(array: np.ndarray) -> np.ndarray:
    """Return a read-only float64 copy of a (6,) array."""
    copy = np.array(array, dtype=np.float64, copy=True)
    copy.flags.writeable = False
    return copy


def _checked_real(
    name: str,
    value: object,
    *,
    allow_nan: bool = False,
    allow_inf: bool = False,
) -> float:
    """Return a float after rejecting bool, non-real types, and disallowed non-finites."""
    # Python treats bool as an int (numbers.Real), so exclude it explicitly.
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise TypeError(f"{name} must be a real number, got {value!r}")
    result = float(value)
    if math.isnan(result) and not allow_nan:
        raise ValueError(f"{name} must be finite, got {value!r}")
    if math.isinf(result) and not allow_inf:
        raise ValueError(f"{name} must be finite, got {value!r}")
    return result


def _checked_joint_index(joint: object) -> int:
    """Validate a 1-based joint number (1..6) and return its 0-based array index."""
    if isinstance(joint, bool) or not isinstance(joint, numbers.Integral):
        raise TypeError(f"joint must be an integer 1..{N_JOINTS}, got {joint!r}")
    number = int(joint)
    if not 1 <= number <= N_JOINTS:
        raise ValueError(f"joint must be between 1 and {N_JOINTS}, got {number}")
    return number - 1


class ManualClock:
    """Deterministic test clock that moves forward only when ``advance`` is called.

    Parameters
    ----------
    start_s : float, default 0.0
        Initial clock time, in s. Must be finite.
    """

    def __init__(self, start_s: float = 0.0) -> None:
        self._now_s = _checked_real("start_s", start_s)

    def __call__(self) -> float:
        """Return the current simulated time, in s."""
        return self._now_s

    def advance(self, dt_s: float) -> None:
        """Advance the clock by ``dt_s`` seconds (must be finite and >= 0)."""
        step = _checked_real("dt_s", dt_s)
        if step < 0.0:
            raise ValueError(f"dt_s must be >= 0, got {dt_s!r}")
        updated = self._now_s + step
        if not math.isfinite(updated):
            raise ValueError(f"clock overflow advancing by {dt_s!r} s")
        self._now_s = updated


@dataclass(frozen=True, eq=False)
class SimCommand:
    """One command accepted by ``SimArm`` (refused calls are never recorded).

    Attributes
    ----------
    time_s : float
        Clock time when the command was accepted, in s.
    kind : {"enable", "command", "stop"}
        Which backend method was called.
    q_rad : np.ndarray or None
        Commanded or held joint angles, shape (6,), read-only, in rad. Set for
        ``enable``, ``command``, and ``stop(HOLD)``; ``None`` for ``DAMP`` and
        ``TORQUE_OFF``.
    dq_rad_s : np.ndarray or None
        Commanded joint speeds, shape (6,), read-only, in rad/s. Set for ``command``
        and ``stop(HOLD)`` (zeros); ``None`` otherwise.
    tau_ff_nm : np.ndarray or None
        Feed-forward torques, shape (6,), read-only, in N·m. Set for ``enable``,
        ``command``, and ``stop(HOLD)``; ``None`` for ``DAMP`` and ``TORQUE_OFF``.
    behaviour : StopBehaviour or None
        Stop behaviour when ``kind == "stop"``; ``None`` otherwise.
    """

    time_s: float
    kind: Literal["enable", "command", "stop"]
    q_rad: np.ndarray | None
    dq_rad_s: np.ndarray | None
    tau_ff_nm: np.ndarray | None
    behaviour: StopBehaviour | None


@dataclass(frozen=True)
class _MotorFrame:
    """One motor status frame sampled at ``t_sample`` and arriving at ``arrive_time_s``."""

    arrive_time_s: float
    q_rad: float
    torque_nm: float
    temp_c: float
    seq: int
    fault_flags: int


class SimArm:
    """Simulated arm backend keeping the ``ArmBackend`` contract with fault injection.

    Parameters
    ----------
    q_rad : np.ndarray or None, default None
        Initial joint angles, shape (6,), in rad (within ``PROTOCOL_Q_MAX_RAD``).
        Defaults to all zeros (the folded park pose).
    clock : Callable[[], float], default time.monotonic
        Monotonic time source returning seconds. A clock moving backwards raises
        ``RuntimeError``.
    time_constant_s : float, default 0.05
        First-order lag time constant shared across all six joints, in s (> 0).
    frame_period_s : float, default 0.02
        Status-frame sampling period on the fixed grid ``t0 + k * frame_period_s``,
        in s (> 0).
    latency_s : float, default 0.002
        Delay from frame sample time to host arrival time, in s (>= 0).
    temp_c : float, default 25.0
        Initial reported temperature on all six motors, in °C.
    """

    def __init__(
        self,
        q_rad: np.ndarray | None = None,
        *,
        clock: Callable[[], float] = time.monotonic,
        time_constant_s: float = 0.05,
        frame_period_s: float = 0.02,
        latency_s: float = 0.002,
        temp_c: float = 25.0,
    ) -> None:
        if not callable(clock):
            raise TypeError(f"clock must be callable, got {clock!r}")

        initial_q = (
            np.zeros(N_JOINTS, dtype=np.float64)
            if q_rad is None
            else checked_protocol_array("q_rad", q_rad, PROTOCOL_Q_MAX_RAD, "rad")
        )
        tau_s = _checked_real("time_constant_s", time_constant_s)
        if tau_s <= 0.0:
            raise ValueError(f"time_constant_s must be > 0, got {time_constant_s!r}")
        period_s = _checked_real("frame_period_s", frame_period_s)
        if period_s <= 0.0:
            raise ValueError(f"frame_period_s must be > 0, got {frame_period_s!r}")
        lat_s = _checked_real("latency_s", latency_s)
        if lat_s < 0.0:
            raise ValueError(f"latency_s must be >= 0, got {latency_s!r}")
        init_temp_c = _checked_real("temp_c", temp_c)

        t0_s = _checked_real("clock()", clock())

        self._clock = clock
        self._t0_s = t0_s
        self._sim_time_s = t0_s
        self._time_constant_s = tau_s
        self._frame_period_s = period_s
        self._latency_s = lat_s

        # Simulated mechanical state: while enabled and not damped, unjammed joints
        # relax toward _target_q_rad. DAMP keeps _enabled True, freezes motion, and can
        # only be exited via stop(TORQUE_OFF).
        self._true_q_rad = initial_q.copy()
        self._target_q_rad = initial_q.copy()
        self._target_tau_ff_nm = np.zeros(N_JOINTS, dtype=np.float64)
        self._enabled = False
        self._damped = False

        # Per-motor fault state and status-frame pipeline (in-flight buffer preserves
        # causal latency so commands between t_sample and t_arrive never rewrite history).
        self._temp_c = np.full(N_JOINTS, init_temp_c, dtype=np.float64)
        self._fault_flags = np.zeros(N_JOINTS, dtype=np.int64)
        self._jammed = np.zeros(N_JOINTS, dtype=bool)
        self._paused = np.zeros(N_JOINTS, dtype=bool)
        self._implausible_queue: list[deque[list[float | int]]] = [deque() for _ in range(N_JOINTS)]
        self._refuse_next_enable = False
        self._bus_lost = False

        self._next_frame_k = 0
        self._next_seq = np.zeros(N_JOINTS, dtype=np.int64)
        self._delivered: list[_MotorFrame | None] = [None] * N_JOINTS
        self._in_flight: list[deque[_MotorFrame]] = [deque() for _ in range(N_JOINTS)]
        self._command_log: list[SimCommand] = []

    def _read_clock(self) -> float:
        """Read the injected clock and refuse non-finite or backwards timestamps."""
        now_s = _checked_real("clock()", self._clock())
        if now_s < self._sim_time_s:
            raise RuntimeError(
                f"clock went backwards: {now_s!r} s is earlier than {self._sim_time_s!r} s"
            )
        return now_s

    def _integrate_lag(self, dt_s: float) -> None:
        """Advance unjammed joints along the exact first-order lag over ``dt_s`` s."""
        if dt_s <= 0.0 or not self._enabled or self._damped:
            return
        decay = math.exp(-dt_s / self._time_constant_s)
        free = ~self._jammed
        self._true_q_rad[free] = (
            self._target_q_rad[free] + (self._true_q_rad[free] - self._target_q_rad[free]) * decay
        )

    def _consume_implausible(self, motor_idx: int, count: int) -> None:
        """Drop ``count`` pending implausible offsets as skipped frames pass."""
        queue = self._implausible_queue[motor_idx]
        remaining_to_skip = count
        while queue and remaining_to_skip > 0:
            entry = queue[0]
            available = int(entry[1])
            if available <= remaining_to_skip:
                queue.popleft()
                remaining_to_skip -= available
            else:
                entry[1] = available - remaining_to_skip
                remaining_to_skip = 0

    def _pop_implausible_offset(self, motor_idx: int) -> float:
        """Return the implausible offset for this motor's next emitted frame (0.0 if clean)."""
        queue = self._implausible_queue[motor_idx]
        if not queue:
            return 0.0
        entry = queue[0]
        offset = float(entry[0])
        entry[1] = int(entry[1]) - 1
        if int(entry[1]) == 0:
            queue.popleft()
        return offset

    def _advance_to_now(self) -> float:
        """Bring the lag physics and causal status frames up to the current clock time.

        Frames are sampled on the multiplied grid ``t0 + k * frame_period_s`` whenever
        ``t_sample < now_s`` (so setup faults injected at ``t0`` appear in Frame 0),
        buffered in flight until ``arrive_time_s < now_s``, and then delivered.
        """
        now_s = self._read_clock()

        # Fast-forward in O(1) across any old frames that would be overwritten before
        # now_s (e.g., a 60 s hold drill), while keeping seq counts and skipped
        # implausible frames exact.
        k_latest_arrived = math.floor((now_s - self._t0_s - self._latency_s) / self._frame_period_s)
        while self._t0_s + k_latest_arrived * self._frame_period_s + self._latency_s >= now_s:
            k_latest_arrived -= 1
        while self._t0_s + (k_latest_arrived + 1) * self._frame_period_s + self._latency_s < now_s:
            k_latest_arrived += 1

        if k_latest_arrived > self._next_frame_k:
            skipped = k_latest_arrived - self._next_frame_k
            for idx in range(N_JOINTS):
                if not self._paused[idx]:
                    self._next_seq[idx] += skipped
                    self._consume_implausible(idx, skipped)
            self._next_frame_k = k_latest_arrived

        # Sample the newest arrived frame and any currently in-flight frames in exact
        # chronological order, integrating the lag to each sample timestamp first.
        while True:
            t_sample = self._t0_s + self._next_frame_k * self._frame_period_s
            if not t_sample < now_s:
                break
            self._integrate_lag(t_sample - self._sim_time_s)
            self._sim_time_s = t_sample

            arrive_s = t_sample + self._latency_s
            reporting_torque = self._enabled and not self._damped
            for idx in range(N_JOINTS):
                if self._paused[idx]:
                    continue
                q_reported = float(self._true_q_rad[idx]) + self._pop_implausible_offset(idx)
                torque_reported = float(self._target_tau_ff_nm[idx]) if reporting_torque else 0.0
                frame = _MotorFrame(
                    arrive_time_s=arrive_s,
                    q_rad=q_reported,
                    torque_nm=torque_reported,
                    temp_c=float(self._temp_c[idx]),
                    seq=int(self._next_seq[idx]),
                    fault_flags=int(self._fault_flags[idx]),
                )
                self._next_seq[idx] += 1
                self._in_flight[idx].append(frame)

            self._next_frame_k += 1

        # Finish integrating the arm from the last sampled frame up to now_s.
        self._integrate_lag(now_s - self._sim_time_s)
        self._sim_time_s = now_s

        # Deliver every in-flight frame that arrived strictly before now_s (age_s > 0).
        for idx in range(N_JOINTS):
            flight = self._in_flight[idx]
            while flight and flight[0].arrive_time_s < now_s:
                self._delivered[idx] = flight.popleft()

        return now_s

    # --- ArmBackend interface -------------------------------------------------

    def read_state(self) -> JointState:
        """Return the latest delivered status frame for each motor at the current clock."""
        now_s = self._advance_to_now()
        if self._bus_lost:
            raise ArmBackendError("bus lost: cannot read motor state")

        q_rad = np.full(N_JOINTS, np.nan, dtype=np.float64)
        torque_nm = np.full(N_JOINTS, np.nan, dtype=np.float64)
        temp_c = np.full(N_JOINTS, np.nan, dtype=np.float64)
        age_s = np.full(N_JOINTS, np.inf, dtype=np.float64)
        seq = np.full(N_JOINTS, -1, dtype=np.int64)
        fault_flags = np.zeros(N_JOINTS, dtype=np.int64)

        for idx, frame in enumerate(self._delivered):
            if frame is not None:
                q_rad[idx] = frame.q_rad
                torque_nm[idx] = frame.torque_nm
                temp_c[idx] = frame.temp_c
                age_s[idx] = now_s - frame.arrive_time_s
                seq[idx] = frame.seq
                fault_flags[idx] = frame.fault_flags

        return JointState(
            q_rad=q_rad,
            torque_nm=torque_nm,
            temp_c=temp_c,
            age_s=age_s,
            seq=seq,
            fault_flags=fault_flags,
            read_time_s=now_s,
        )

    def _latest_measured_pose(self) -> np.ndarray:
        """Return the latest delivered (6,) measured pose, or raise ``ArmBackendError``."""
        measured_q = np.empty(N_JOINTS, dtype=np.float64)
        for idx, frame in enumerate(self._delivered):
            if frame is None:
                raise ArmBackendError(
                    f"cannot enable: joint{idx + 1} has not delivered a status frame yet"
                )
            if not math.isfinite(frame.q_rad):
                raise ArmBackendError(
                    f"cannot enable: joint{idx + 1} latest measured angle is non-finite "
                    f"({frame.q_rad!r} rad)"
                )
            bound = float(PROTOCOL_Q_MAX_RAD[idx])
            if abs(frame.q_rad) > bound:
                raise ArmBackendError(
                    f"cannot enable: joint{idx + 1} latest measured angle {frame.q_rad!r} rad "
                    f"exceeds protocol bound {bound!r} rad"
                )
            measured_q[idx] = frame.q_rad
        return measured_q

    def enable(self, tau_ff_nm: np.ndarray) -> None:
        """Enable all six motors, holding the latest delivered measured pose with ``tau_ff_nm``.

        Raises ``ArmBackendError`` if any motor has not yet delivered a valid finite
        angle within ``PROTOCOL_Q_MAX_RAD``, matching real hardware that has no valid
        pose to hold before frames arrive. Freshness checks remain the caller's job.
        """
        tau_ff = checked_protocol_array("tau_ff_nm", tau_ff_nm, PROTOCOL_TAU_MAX_NM, "N*m")
        now_s = self._advance_to_now()
        if self._enabled:
            raise RuntimeError("motors are already enabled")
        if self._bus_lost:
            raise ArmBackendError("bus lost: cannot enable motors")
        measured_q = self._latest_measured_pose()
        if self._refuse_next_enable:
            self._refuse_next_enable = False
            raise ArmBackendError("enable refused by simulated backend")

        self._enabled = True
        self._damped = False
        self._target_q_rad = measured_q.copy()
        self._target_tau_ff_nm = tau_ff.copy()
        self._command_log.append(
            SimCommand(
                time_s=now_s,
                kind="enable",
                q_rad=_read_only_copy(self._target_q_rad),
                dq_rad_s=None,
                tau_ff_nm=_read_only_copy(self._target_tau_ff_nm),
                behaviour=None,
            )
        )

    def command_position(
        self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
    ) -> None:
        """Send one 50 Hz target angle, velocity, and feed-forward torque command."""
        q = checked_protocol_array("q_rad", q_rad, PROTOCOL_Q_MAX_RAD, "rad")
        dq = checked_protocol_array("dq_rad_s", dq_rad_s, PROTOCOL_DQ_MAX_RAD_S, "rad/s")
        tau_ff = checked_protocol_array("tau_ff_nm", tau_ff_nm, PROTOCOL_TAU_MAX_NM, "N*m")
        now_s = self._advance_to_now()
        if not self._enabled:
            raise RuntimeError("motors are not enabled")
        if self._damped:
            raise RuntimeError("motors are in DAMP; call stop(TORQUE_OFF) first")
        if self._bus_lost:
            raise ArmBackendError("bus lost: cannot send command")

        self._target_q_rad = q.copy()
        self._target_tau_ff_nm = tau_ff.copy()
        self._command_log.append(
            SimCommand(
                time_s=now_s,
                kind="command",
                q_rad=_read_only_copy(q),
                dq_rad_s=_read_only_copy(dq),
                tau_ff_nm=_read_only_copy(tau_ff),
                behaviour=None,
            )
        )

    def stop(self, behaviour: StopBehaviour) -> None:
        """Stop motion with ``HOLD``, ``DAMP``, or ``TORQUE_OFF``.

        - ``HOLD`` keeps the last commanded pose and feed-forward (or the enable pose
          and feed-forward before any command) with zero velocity. Raises
          ``RuntimeError`` if disabled or in ``DAMP``.
        - ``DAMP`` keeps ``is_enabled == True``, clears reported torque to 0, and
          freezes ``true_q_rad`` (D7: no gravity model). Only ``TORQUE_OFF`` leaves
          ``DAMP``; calling ``stop(DAMP)`` again while already in ``DAMP`` is a
          harmless no-op.
        - ``TORQUE_OFF`` disables the motors in any state and freezes ``true_q_rad``.
          If the clock fails while the bus is intact, torque is still cut before the
          clock error is re-raised.
        """
        if not isinstance(behaviour, StopBehaviour):
            raise TypeError(f"behaviour must be a StopBehaviour, got {behaviour!r}")

        if behaviour is StopBehaviour.TORQUE_OFF:
            # Advance physics and frames up to now on a healthy clock so frame history
            # is exact. If the clock fails while the bus is intact, still cut torque
            # before re-raising so a bad clock can never leave motors enabled.
            try:
                now_s = self._advance_to_now()
            except Exception:
                if not self._bus_lost:
                    self._enabled = False
                    self._damped = False
                    self._target_tau_ff_nm = np.zeros(N_JOINTS, dtype=np.float64)
                raise
            if self._bus_lost:
                raise ArmBackendError("bus lost: cannot send stop(torque_off)")
            self._enabled = False
            self._damped = False
            self._target_tau_ff_nm = np.zeros(N_JOINTS, dtype=np.float64)
            self._command_log.append(
                SimCommand(
                    time_s=now_s,
                    kind="stop",
                    q_rad=None,
                    dq_rad_s=None,
                    tau_ff_nm=None,
                    behaviour=StopBehaviour.TORQUE_OFF,
                )
            )
            return

        now_s = self._advance_to_now()
        if not self._enabled:
            raise RuntimeError(f"cannot stop({behaviour.value}) while motors are disabled")
        if behaviour is StopBehaviour.HOLD and self._damped:
            raise RuntimeError(
                "cannot stop(hold) while motors are in DAMP; call stop(TORQUE_OFF) first"
            )
        if self._bus_lost:
            raise ArmBackendError(f"bus lost: cannot send stop({behaviour.value})")

        if behaviour is StopBehaviour.HOLD:
            self._command_log.append(
                SimCommand(
                    time_s=now_s,
                    kind="stop",
                    q_rad=_read_only_copy(self._target_q_rad),
                    dq_rad_s=_read_only_copy(np.zeros(N_JOINTS, dtype=np.float64)),
                    tau_ff_nm=_read_only_copy(self._target_tau_ff_nm),
                    behaviour=StopBehaviour.HOLD,
                )
            )
        else:  # StopBehaviour.DAMP
            self._damped = True
            self._target_tau_ff_nm = np.zeros(N_JOINTS, dtype=np.float64)
            self._command_log.append(
                SimCommand(
                    time_s=now_s,
                    kind="stop",
                    q_rad=None,
                    dq_rad_s=None,
                    tau_ff_nm=None,
                    behaviour=StopBehaviour.DAMP,
                )
            )

    # --- Test inspection properties (not part of ArmBackend) ------------------

    @property
    def command_log(self) -> tuple[SimCommand, ...]:
        """Tuple of every call accepted by ``enable``, ``command_position``, or ``stop``."""
        return tuple(self._command_log)

    @property
    def is_enabled(self) -> bool:
        """Whether the simulated motors are currently enabled."""
        return self._enabled

    @property
    def true_q_rad(self) -> np.ndarray:
        """Read-only copy of the true simulated joint angles at the current clock, in rad."""
        self._advance_to_now()
        return _read_only_copy(self._true_q_rad)

    # --- Fault injection methods (joints numbered 1-6) ------------------------

    def set_temperature_c(self, joint: int, temp_c: float) -> None:
        """Set the temperature reported by ``joint`` (1..6) on future frames, in °C."""
        idx = _checked_joint_index(joint)
        temp = _checked_real("temp_c", temp_c)
        self._advance_to_now()
        self._temp_c[idx] = temp

    def inject_implausible(self, joint: int, offset_rad: float, count: int = 1) -> None:
        """Add ``offset_rad`` (finite, NaN, or inf) to the next ``count`` frames of ``joint``."""
        idx = _checked_joint_index(joint)
        offset = _checked_real("offset_rad", offset_rad, allow_nan=True, allow_inf=True)
        if isinstance(count, bool) or not isinstance(count, numbers.Integral):
            raise TypeError(f"count must be an integer >= 1, got {count!r}")
        n_frames = int(count)
        if n_frames < 1:
            raise ValueError(f"count must be >= 1, got {n_frames}")
        self._advance_to_now()
        self._implausible_queue[idx].append([offset, n_frames])

    def set_fault_flags(self, joint: int, flags: int) -> None:
        """Set the non-negative fault bitmask reported by ``joint`` (1..6) on future frames."""
        idx = _checked_joint_index(joint)
        if isinstance(flags, bool) or not isinstance(flags, numbers.Integral):
            raise TypeError(f"flags must be an integer, got {flags!r}")
        bits = int(flags)
        if bits < 0 or bits > np.iinfo(np.int64).max:
            raise ValueError(f"flags must be in 0..{np.iinfo(np.int64).max}, got {bits}")
        self._advance_to_now()
        self._fault_flags[idx] = bits

    def set_jammed(self, joint: int, jammed: bool) -> None:
        """Freeze (``True``) or release (``False``) simulated motion of ``joint`` (1..6)."""
        idx = _checked_joint_index(joint)
        if not isinstance(jammed, bool):
            raise TypeError(f"jammed must be a bool, got {jammed!r}")
        self._advance_to_now()
        self._jammed[idx] = jammed

    def set_feedback_paused(self, joint: int, paused: bool) -> None:
        """Pause (``True``) or resume (``False``) status frames for ``joint`` (1..6)."""
        idx = _checked_joint_index(joint)
        if not isinstance(paused, bool):
            raise TypeError(f"paused must be a bool, got {paused!r}")
        self._advance_to_now()
        self._paused[idx] = paused

    def refuse_next_enable(self) -> None:
        """Make the next ``enable()`` raise ``ArmBackendError`` with no state change."""
        self._advance_to_now()
        self._refuse_next_enable = True

    def lose_bus(self) -> None:
        """Simulate an unplugged CAN adapter: all ``ArmBackend`` calls raise ``ArmBackendError``."""
        self._advance_to_now()
        self._bus_lost = True
