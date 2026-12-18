"""Read-only live view of the arm: ``hivelab mirror`` (sub-plan 09).

The mirror reads the arm, judges each reading as the safety gate does, draws the pose in
MeshCat and prints a report once a second. It never enables, commands or stops the arm:
``run_mirror`` is given only a ``read_state`` callable, never the backend (D1).

- Each reading is judged by ``check_state`` against a history started by
  ``start_feedback``. A fault is shown with every reason and never ends the mirror; the
  history is then dropped and the startup consensus starts again (D2).
- Readings come every ``CONTROL_PERIOD_S``, so a jump or an overspeed means what it means
  in a move; the arm is drawn 10 times a second and reported once a second (D3).
- What is drawn is the raw reading. The report gives angles in rad with degrees in
  parentheses (D4, R2).
- The drawn arm is the URDF model the gate uses, with the meshes from ``data/`` (D5), and
  the task-space and arm-clearance limits can be drawn around it (R3, a visual aid only).
"""

import math
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import meshcat
import meshcat.geometry as mg
import meshcat.transformations as mt
import numpy as np
import pinocchio as pin
from pinocchio.visualize import MeshcatVisualizer

from hivelab.arm.backend import FaultClass, JointState, checked_joint_array, checked_real
from hivelab.constants import CONTROL_PERIOD_S, JOINT_NAMES, N_JOINTS, TCP_FRAME
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import URDF_PATH, fk_tcp
from hivelab.safety.feedback import FeedbackFault, FeedbackHistory, check_state, start_feedback
from hivelab.safety.gate import SafetyViolation, check_path, check_target
from hivelab.safety.limits import RobotLimits

# One MeshCat display() took 15 ms (median) and up to 36 ms on the Windows laptop (probe,
# 2026-12-18), so the arm is drawn every 5th cycle (10 Hz), not every 20 ms cycle (D3).
_DRAW_EVERY_CYCLES = 5
# One report a second keeps the terminal readable.
_REPORT_EVERY_CYCLES = round(1.0 / CONTROL_PERIOD_S)
# The arm-clearance floor is drawn as a thin plate, 1 mm thick: a display size only.
_FLOOR_THICKNESS_M = 0.001


@dataclass(frozen=True)
class Verdict:
    """The gate's verdict on one reading (D2).

    Attributes
    ----------
    trusted : bool
        The gate holds a history and this reading raised no fault.
    fault_class : FaultClass or None
        The most severe class of this reading's faults; None if it had none.
    reasons : tuple of str
        Every warning, fault or consensus reason, one line each; empty while the
        consensus is still collecting its first readings.
    """

    trusted: bool
    fault_class: FaultClass | None
    reasons: tuple[str, ...]


class MirrorJudge:
    """Judge each reading as the gate does, and never stop on a fault (D2).

    Parameters
    ----------
    limits : RobotLimits
        The limits, from ``load_limits``.
    """

    def __init__(self, limits: RobotLimits) -> None:
        if not isinstance(limits, RobotLimits):
            raise TypeError(f"limits must be a RobotLimits, got {type(limits).__name__}")
        self._limits = limits
        self._history: FeedbackHistory | None = None
        # The consensus judges the last few readings, one per cycle, as the session's
        # Enable collects them (supervisor._startup_checks).
        self._window: deque[JointState] = deque(maxlen=limits.feedback_startup_readings_min)
        self._bad_before = np.zeros(N_JOINTS, dtype=np.int64)  # from dropped histories
        self.restarts = 0  # consensus restarts after a fault

    @property
    def bad_frames(self) -> np.ndarray:
        """Bad frames per joint that the gate's histories counted, summed over restarts."""
        if self._history is None:
            return self._bad_before.copy()
        return self._bad_before + self._history.bad_total

    def judge(self, state: JointState) -> Verdict:
        """Return the gate's verdict on one reading; a fault restarts the consensus."""
        if self._history is None:
            return self._consensus(state)
        try:
            self._history, warnings = check_state(state, self._history, self._limits)
        except FeedbackFault as fault:
            # Some faults leave a history that never recovers: a joint moved by hand stays
            # too far from its last good angle, and a motor that restarts numbers its
            # frames from 0, which reads as going backwards. So the history is dropped.
            # Its count includes the frame that caused the fault (pre-check note 1).
            self._bad_before += fault.history.bad_total
            self._history = None
            self.restarts += 1
            return Verdict(False, fault.fault_class, fault.reasons)
        return Verdict(True, None, warnings)

    def _consensus(self, state: JointState) -> Verdict:
        """Add a reading to the window and try the startup consensus on it."""
        self._window.append(state)
        if len(self._window) < self._limits.feedback_startup_readings_min:
            return Verdict(False, None, ())
        try:
            history, warnings = start_feedback(list(self._window), self._limits)
        except SafetyViolation as refusal:
            # The window slides: the next reading replaces the oldest, so the consensus
            # passes as soon as the latest readings agree.
            reasons = tuple(f"startup consensus: {reason}" for reason in refusal.reasons)
            return Verdict(False, refusal.fault_class, reasons)
        self._history = history
        self._window.clear()
        return Verdict(True, None, warnings)


@dataclass(frozen=True)
class MirrorSummary:
    """What a mirror run counted.

    Attributes
    ----------
    cycles : int
        Readings judged.
    overruns : int
        Cycles that started more than one ``CONTROL_PERIOD_S`` late.
    restarts : int
        Startup consensus restarts after a fault.
    untrusted_cycles : int
        Readings whose verdict was not trusted.
    not_drawn : int
        Draws skipped because an angle was not finite.
    bad_frames : np.ndarray
        Bad frames per joint, (6,) int, read-only.
    """

    cycles: int
    overruns: int
    restarts: int
    untrusted_cycles: int
    not_drawn: int
    bad_frames: np.ndarray


def _angle_text(q_rad: float) -> str:
    """Write an angle in rad with degrees in parentheses: the mirror's only degrees (R2)."""
    return f"{q_rad:+.4f} rad ({math.degrees(q_rad):+.1f} deg)"


def _report_text(
    state: JointState,
    limits: RobotLimits,
    bad_frames: np.ndarray,
    counts: str,
    latest: tuple[float, Verdict] | None,
) -> str:
    """Build the 1 Hz report on the latest reading (D4)."""
    lines = [counts, "joint    q                         temp_c    age_s      seq  flags  bad"]
    for k, name in enumerate(JOINT_NAMES):
        lines.append(
            f"{name:<8} {_angle_text(float(state.q_rad[k])):<25} {state.temp_c[k]:6.1f} "
            f"{state.age_s[k]:8.4f} {state.seq[k]:8d} {state.fault_flags[k]:6d} {bad_frames[k]:4d}"
        )
    if np.all(np.isfinite(state.q_rad)):
        x_m, y_m, z_m = fk_tcp(state.q_rad)[:3, 3]
        lines.append(f"tool tcp_xyz_m: {x_m:.4f} {y_m:.4f} {z_m:.4f}")
    else:
        lines.append("tool tcp_xyz_m: not computed, an angle is not finite")
    try:
        check_target(state.q_rad, limits)
        lines.append("pose: inside the limits (check_target)")
    except SafetyViolation as refusal:
        lines.append("pose: outside the limits (check_target):")
        lines += [f"  - {reason}" for reason in refusal.reasons]
    if latest is None:
        lines.append("gate: no reading has had a reason yet")
    else:
        time_s, verdict = latest
        label = "warning" if verdict.fault_class is None else verdict.fault_class.value
        lines.append(f"gate, latest reading with reasons (t = {time_s:.2f} s, {label}):")
        lines += [f"  - {reason}" for reason in verdict.reasons]
    return "\n".join(lines)


def duration_cycles(duration_s: float) -> int:
    """Return how many readings a run of ``duration_s`` seconds takes, at least one.

    Raises
    ------
    TypeError
        If ``duration_s`` is not a real number (a bool included).
    ValueError
        If it is not finite and positive, or so long that its cycle count is not finite.
    """
    duration_s = checked_real("duration_s", duration_s, positive=True)
    # 1e308 s is finite, but divided by the 0.02 s period it overflows to inf, which
    # round() cannot take (sci-review MINOR 1).
    n_cycles = duration_s / CONTROL_PERIOD_S
    if not math.isfinite(n_cycles):
        raise ValueError(f"duration_s {duration_s!r} s is too long: its cycle count is not finite")
    return max(1, round(n_cycles))


def run_mirror(
    read_state: Callable[[], JointState],
    limits: RobotLimits,
    *,
    show: Callable[[np.ndarray], None],
    report: Callable[[str], None],
    clock: Callable[[], float],
    wait_until: Callable[[float], None],
    duration_s: float | None = None,
) -> MirrorSummary:
    """Read, judge, draw and report the arm until the duration ends or Ctrl-C (D1-D4).

    Parameters
    ----------
    read_state : callable
        The backend's ``read_state``; the mirror is given nothing else of the arm (D1).
    limits : RobotLimits
        The limits, from ``load_limits``.
    show : callable
        Draws a pose, (6,) in rad; called every 5th cycle with each finite reading.
    report : callable
        Receives the text of each report, once a second.
    clock : callable
        Host monotonic time, in s; the same clock as the readings' ``read_time_s``.
    wait_until : callable
        Returns at or after the clock time it is given; it must sleep, not spin.
    duration_s : float or None
        How long to run, in s, rounded to whole cycles by ``duration_cycles``; None runs
        until Ctrl-C.

    Returns
    -------
    MirrorSummary
        What the run counted.

    Raises
    ------
    ArmBackendError
        From ``read_state``: the arm cannot be read, so the view must not look live.
    TypeError, ValueError
        If an argument is malformed (pre-check note 3).
    """
    for name, value in (
        ("read_state", read_state),
        ("show", show),
        ("report", report),
        ("clock", clock),
        ("wait_until", wait_until),
    ):
        if not callable(value):
            raise TypeError(f"{name} must be callable, got {value!r}")
    judge = MirrorJudge(limits)
    n_cycles = None if duration_s is None else duration_cycles(duration_s)

    cycle = overruns = untrusted = not_drawn = with_reasons = 0
    latest: tuple[float, Verdict] | None = None  # the latest reading that had reasons
    t0_s = clock()
    try:
        while n_cycles is None or cycle < n_cycles:
            # A fixed schedule. A late cycle is counted but the schedule is not moved:
            # catching up only re-reads frames already judged, since a frame whose
            # sequence number was seen is not judged again (D3).
            start_s = t0_s + cycle * CONTROL_PERIOD_S
            wait_until(start_s)
            if clock() - start_s > CONTROL_PERIOD_S:
                overruns += 1
            state = read_state()
            verdict = judge.judge(state)
            # Counted as soon as it is judged, so a Ctrl-C inside show() or report()
            # cannot leave a judged reading out of the summary (sci-review MINOR 3).
            if not verdict.trusted:
                untrusted += 1
            if verdict.reasons:
                with_reasons += 1
                latest = (state.read_time_s - t0_s, verdict)
            cycle += 1

            # The first reading is drawn, then every 5th.
            if (cycle - 1) % _DRAW_EVERY_CYCLES == 0:
                if np.all(np.isfinite(state.q_rad)):
                    show(state.q_rad)
                else:
                    not_drawn += 1
            if cycle % _REPORT_EVERY_CYCLES == 0:
                status = "trusted" if verdict.trusted else "not trusted"
                counts = (
                    f"t = {state.read_time_s - t0_s:.1f} s | gate: {status} | cycles {cycle} "
                    f"| overruns {overruns} | consensus restarts {judge.restarts} "
                    f"| untrusted readings {untrusted} "
                    f"| readings with reasons since the last report {with_reasons}"
                )
                report(_report_text(state, limits, judge.bad_frames, counts, latest))
                with_reasons = 0
    except KeyboardInterrupt:
        pass  # nothing to stop: the mirror only reads

    bad_frames = judge.bad_frames
    bad_frames.flags.writeable = False
    return MirrorSummary(cycle, overruns, judge.restarts, untrusted, not_drawn, bad_frames)


def preview_pose(q_rad: np.ndarray, limits: RobotLimits) -> tuple[str, ...]:
    """Report the gate's checks of a pose and of its path to the park pose (D6, Gate 2).

    Parameters
    ----------
    q_rad : np.ndarray
        The pose, (6,), in rad.
    limits : RobotLimits
        The limits, from ``load_limits``.

    Returns
    -------
    tuple of str
        One line per check, followed by every reason of a refusal.
    """
    q = checked_joint_array("q_rad", q_rad, finite=True)
    lines = []
    try:
        check_target(q, limits)
        lines.append("pose: passes check_target")
    except SafetyViolation as refusal:
        lines.append("pose: refused by check_target:")
        lines += [f"  - {reason}" for reason in refusal.reasons]

    # The safe park's own check (08b R2): every waypoint of the move to the park pose.
    q_path, dq_path = min_jerk_trajectory(q, limits.park_pose_rad, limits)
    path = f"path to the park pose ({len(q_path)} waypoints)"
    try:
        check_path(q, np.zeros(N_JOINTS), q_path, dq_path, CONTROL_PERIOD_S, limits)
        lines.append(f"{path}: passes check_path")
    except SafetyViolation as refusal:
        lines.append(f"{path}: refused by check_path:")
        lines += [f"  - {reason}" for reason in refusal.reasons]
    return tuple(lines)


def full_model_q(model: pin.Model, q_rad: np.ndarray) -> np.ndarray:
    """Place the six joint angles in the full URDF model, the fingers where model.py locks them.

    Parameters
    ----------
    model : pin.Model
        The full URDF model, fingers included.
    q_rad : np.ndarray
        Angles of joints 1-6, (6,), in rad.

    Returns
    -------
    np.ndarray
        The model's configuration, (model.nq,): the fingers at Pinocchio's neutral (0 m).
    """
    q = checked_joint_array("q_rad", q_rad, finite=True)
    q_full = pin.neutral(model)
    for k, name in enumerate(JOINT_NAMES):
        # Pinocchio returns an out-of-range id for a missing name instead of raising, and
        # gives a "continuous" joint two values, so both are checked (pre-check note 2).
        if not model.existJointName(name):
            raise ValueError(f"the model has no joint named {name!r}")
        joint = model.joints[model.getJointId(name)]
        if joint.nq != 1:
            raise ValueError(f"{name} has {joint.nq} configuration values, expected 1")
        q_full[joint.idx_q] = q[k]
    return q_full


def draw_limits(viewer: meshcat.Visualizer, limits: RobotLimits) -> None:
    """Draw the task-space and arm-clearance limits once, under ``limits/`` (R3).

    A visual aid only: ``check_target`` and ``check_path`` decide. Each shape is its own
    node, so MeshCat's scene tree can hide it.

    Parameters
    ----------
    viewer : meshcat.Visualizer
        The viewer to draw in; its world frame is the base frame ``base_link``.
    limits : RobotLimits
        The limits, from ``load_limits``.
    """
    x0, x1 = limits.task_space_x_min_m, limits.task_space_x_max_m
    y0, y1 = limits.task_space_y_min_m, limits.task_space_y_max_m
    z0, z1 = limits.task_space_z_min_m, limits.task_space_z_max_m

    def material(color: int) -> mg.MeshLambertMaterial:
        return mg.MeshLambertMaterial(color=color, opacity=0.15)

    box = viewer["limits/task_space_box"]
    box.set_object(mg.Box([x1 - x0, y1 - y0, z1 - z0]), material(0x3070FF))
    box.set_transform(mt.translation_matrix([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]))

    # The reach and the keep-out bound the tool's distance from the base's z axis over
    # the tool's height range. MeshCat's cylinders stand along y; a quarter turn about x
    # stands them along z.
    upright = mt.translation_matrix([0.0, 0.0, (z0 + z1) / 2]) @ mt.rotation_matrix(
        math.pi / 2, [1.0, 0.0, 0.0]
    )
    for name, radius_m, color in (
        ("task_space_reach", limits.task_space_reach_max_m, 0x30C060),
        ("task_space_base_keepout", limits.task_space_base_keepout_radius_m, 0xFF3030),
    ):
        cylinder = viewer[f"limits/{name}"]
        cylinder.set_object(mg.Cylinder(z1 - z0, radius_m), material(color))
        cylinder.set_transform(upright)

    # Joints 3-6 stay above this height; the plate covers the reach.
    width_m = 2 * limits.task_space_reach_max_m
    floor = viewer["limits/arm_clearance_floor"]
    floor.set_object(mg.Box([width_m, width_m, _FLOOR_THICKNESS_M]), material(0xFF9020))
    floor.set_transform(mt.translation_matrix([0.0, 0.0, limits.arm_clearance_joint_z_min_m]))


class MeshcatArmView:
    """The arm drawn in MeshCat from the gate's URDF model, with its meshes (D5).

    Parameters
    ----------
    mesh_dir : Path
        The meshes folder, ``data/robot_model/rebot_b601_rs/meshes``.
    limits : RobotLimits or None
        If given, the limits are drawn around the arm (R3).

    Raises
    ------
    FileNotFoundError
        If ``mesh_dir`` is not a folder, or a mesh the URDF names is not in it; both are
        checked before any viewer starts.
    """

    def __init__(self, mesh_dir: Path, limits: RobotLimits | None = None) -> None:
        if not isinstance(mesh_dir, Path):
            raise TypeError(f"mesh_dir must be a Path, got {type(mesh_dir).__name__}")
        if not mesh_dir.is_dir():
            raise FileNotFoundError(
                f"no meshes folder at {mesh_dir}; data/README.md says how to fetch the meshes"
            )
        # The URDF names its meshes "../meshes/...", and Pinocchio looks for them in each
        # package directory, so the meshes folder itself resolves them (09 section 2).
        try:
            model, visual_model = pin.buildModelsFromUrdf(
                str(URDF_PATH),
                package_dirs=[str(mesh_dir)],
                geometry_types=pin.GeometryType.VISUAL,
            )
        except ValueError as error:
            # Pinocchio raises ValueError for a mesh it cannot find, as in a partial copy
            # of the folder (sci-review MINOR 2). Its own message is kept.
            raise FileNotFoundError(
                f"the meshes folder {mesh_dir} is incomplete ({error}); "
                "data/README.md says how to fetch the meshes"
            ) from error
        if not model.existFrame(TCP_FRAME):
            raise ValueError(f"the model has no frame named {TCP_FRAME!r}")
        full_model_q(model, np.zeros(N_JOINTS))  # checks the joint names before drawing

        self._model = model
        self._viz = MeshcatVisualizer(model, None, visual_model)
        self._viz.initViewer(open=False)
        self._viz.loadViewerModel()
        self._viz.displayFrames(True, frame_ids=[model.getFrameId(TCP_FRAME)])
        if limits is not None:
            draw_limits(self._viz.viewer, limits)

    def show(self, q_rad: np.ndarray) -> None:
        """Draw the arm at q, (6,) in rad."""
        self._viz.display(full_model_q(self._model, q_rad))
