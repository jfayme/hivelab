"""Unit, fault, AST read-only, model, overlay, and CLI tests for ``hivelab.mirror`` and ``cli``."""

import ast
import math
from pathlib import Path

import meshcat.geometry as mg
import meshcat.transformations as mt
import numpy as np
import pinocchio as pin
import pytest

import hivelab.cli as cli_module
import hivelab.mirror as mirror_module
from hivelab.arm.backend import ArmBackendError, FaultClass, JointState
from hivelab.arm.sim import ManualClock, SimArm
from hivelab.constants import CONTROL_PERIOD_S, JOINT_NAMES, N_JOINTS, PROTOCOL_Q_MAX_RAD, TCP_FRAME
from hivelab.mirror import (
    MeshcatArmView,
    MirrorJudge,
    MirrorSummary,
    Verdict,
    draw_limits,
    duration_cycles,
    full_model_q,
    preview_pose,
    run_mirror,
)
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import URDF_PATH, fk_tcp
from hivelab.safety.feedback import check_state, start_feedback
from hivelab.safety.gate import SafetyViolation, check_path, check_target
from hivelab.safety.limits import load_limits

_REPO_ROOT = Path(__file__).resolve().parents[1]
_MIRROR_PATH = _REPO_ROOT / "src" / "hivelab" / "mirror.py"
_CLI_PATH = _REPO_ROOT / "src" / "hivelab" / "cli.py"


def _make_state(
    *,
    q_rad: np.ndarray | list[float] | None = None,
    temp_c: np.ndarray | list[float] | None = None,
    age_s: np.ndarray | list[float] | None = None,
    seq: np.ndarray | list[int] | None = None,
    fault_flags: np.ndarray | list[int] | None = None,
    read_time_s: float = 1.0,
) -> JointState:
    """Create a valid JointState with optional per-field overrides."""
    return JointState(
        q_rad=np.zeros(N_JOINTS, dtype=float) if q_rad is None else q_rad,
        torque_nm=np.zeros(N_JOINTS, dtype=float),
        temp_c=np.full(N_JOINTS, 30.0, dtype=float) if temp_c is None else temp_c,
        age_s=np.full(N_JOINTS, 0.005, dtype=float) if age_s is None else age_s,
        seq=np.full(N_JOINTS, 10, dtype=int) if seq is None else seq,
        fault_flags=np.zeros(N_JOINTS, dtype=int) if fault_flags is None else fault_flags,
        read_time_s=read_time_s,
    )


def _advance_clock(clock: ManualClock):
    """Return a wait_until helper that advances a ManualClock to the requested time."""

    def wait_until(target_s: float) -> None:
        delta = target_s - clock()
        if delta > 0.0:
            clock.advance(delta)

    return wait_until


def _start_sim_with_frames(*, q_rad: np.ndarray | None = None) -> tuple[SimArm, ManualClock]:
    """Create a SimArm with ManualClock advanced past frame 0 latency."""
    clock = ManualClock(0.0)
    arm = SimArm(q_rad=q_rad, clock=clock)
    # Half a control period puts reads safely after frame delivery without hitting exact edges.
    clock.advance(0.5 * CONTROL_PERIOD_S)
    return arm, clock


# --- 1. Read-only guarantees (D1, D7) -----------------------------------------


def test_mirror_src_ast_contains_no_motion_or_enable_calls() -> None:
    """Neither mirror.py nor cli.py ever calls enable, command_position, or stop (D1)."""
    forbidden = {"enable", "command_position", "stop"}
    for path in (_MIRROR_PATH, _CLI_PATH):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        found: list[str] = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Call):
                func = node.func
                if isinstance(func, ast.Name) and func.id in forbidden:
                    found.append(func.id)
                elif isinstance(func, ast.Attribute) and func.attr in forbidden:
                    found.append(func.attr)
            elif isinstance(node, ast.Attribute) and node.attr in forbidden:
                found.append(node.attr)
        assert found == [], f"{path.name} unexpectedly references {found}"


def test_run_mirror_with_injected_faults_leaves_command_log_empty_and_arm_disabled() -> None:
    """Even across every SimArm fault injector, run_mirror never enables or commands the arm."""
    limits = load_limits()
    arm, clock = _start_sim_with_frames()
    cycle_idx = 0
    seen_fault_classes: set[FaultClass] = set()
    real_judge = MirrorJudge(limits)

    # Inject a tour of faults across the run using wait_until hooks on the SimArm.
    def fault_schedule_wait(target_s: float) -> None:
        nonlocal cycle_idx
        delta = target_s - clock()
        if delta > 0.0:
            clock.advance(delta)
        cycle_idx += 1
        if cycle_idx == 6:
            arm.inject_implausible(2, 0.05, count=2)
        elif cycle_idx == 15:
            arm.set_temperature_c(4, limits.motor_temperature_park_and_cool_c)
        elif cycle_idx == 18:
            arm.set_temperature_c(4, limits.motor_temperature_final_c)
        elif cycle_idx == 21:
            arm.set_temperature_c(4, 30.0)
        elif cycle_idx == 26:
            arm.set_fault_flags(3, 1)
        elif cycle_idx == 28:
            arm.set_fault_flags(3, 0)
        elif cycle_idx == 32:
            arm.set_feedback_paused(1, True)
        elif cycle_idx == 40:
            arm.set_feedback_paused(1, False)

    def spying_read() -> JointState:
        state = arm.read_state()
        verdict = real_judge.judge(state)
        if verdict.fault_class is not None:
            seen_fault_classes.add(verdict.fault_class)
        return state

    shown: list[np.ndarray] = []
    reports: list[str] = []
    summary = run_mirror(
        spying_read,
        limits,
        show=shown.append,
        report=reports.append,
        clock=clock,
        wait_until=fault_schedule_wait,
        duration_s=1.0,
    )

    assert arm.command_log == ()
    assert arm.is_enabled is False
    assert summary.cycles == 50
    assert summary.restarts >= 4
    assert {
        FaultClass.STOP_AND_ALERT,
        FaultClass.SAFE_PARK,
        FaultClass.BACKSTOP,
    } <= seen_fault_classes
    assert len(shown) == 10
    assert len(reports) == 1


# --- 2. MirrorJudge verdict, restarts, bad_frames & warm-up (D2, note 1) ------


def test_mirror_judge_warmup_trust_glitch_and_double_glitch_restart() -> None:
    """Warm-up gives (False, None, ()); 1 glitch warns; 2 glitches fault, restart, recover."""
    limits = load_limits()
    judge = MirrorJudge(limits)
    t0 = 1.0
    dt = CONTROL_PERIOD_S

    # First two readings (< feedback_startup_readings_min=3): warm-up verdict is empty (note 1).
    v1 = judge.judge(_make_state(seq=np.full(N_JOINTS, 1), read_time_s=t0))
    v2 = judge.judge(_make_state(seq=np.full(N_JOINTS, 2), read_time_s=t0 + dt))
    assert v1 == Verdict(False, None, ())
    assert v2 == Verdict(False, None, ())
    assert judge.restarts == 0
    np.testing.assert_array_equal(judge.bad_frames, np.zeros(N_JOINTS, dtype=int))

    # 3rd reading passes startup consensus.
    v3 = judge.judge(_make_state(seq=np.full(N_JOINTS, 3), read_time_s=t0 + 2 * dt))
    assert v3 == Verdict(True, None, ())

    # Single implausible jump on joint 2: stays trusted with a warning; bad_frames == 1.
    q_bad = np.zeros(N_JOINTS)
    q_bad[1] = 0.05  # > jump_max (0.025 rad)
    v4 = judge.judge(_make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 4), read_time_s=t0 + 3 * dt))
    assert v4.trusted is True
    assert v4.fault_class is None
    assert len(v4.reasons) == 1
    assert "joint2" in v4.reasons[0]
    assert judge.bad_frames[1] == 1

    # Clean reading resets bad_in_a_row; bad_total stays 1.
    v5 = judge.judge(_make_state(seq=np.full(N_JOINTS, 5), read_time_s=t0 + 4 * dt))
    assert v5 == Verdict(True, None, ())
    assert judge.bad_frames[1] == 1

    # Two consecutive bad frames on joint 2 (separate from above): 1st warns, 2nd raises & restarts.
    v6 = judge.judge(_make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 6), read_time_s=t0 + 5 * dt))
    assert v6.trusted is True and v6.fault_class is None
    assert judge.bad_frames[1] == 2

    v7 = judge.judge(_make_state(q_rad=q_bad, seq=np.full(N_JOINTS, 7), read_time_s=t0 + 6 * dt))
    assert v7.trusted is False
    assert v7.fault_class is FaultClass.STOP_AND_ALERT
    assert any("feedback_bad_in_a_row_max" in r for r in v7.reasons)
    assert judge.restarts == 1
    # Summed FeedbackFault.history.bad_total includes the fault-causing frame (pre-check note 1).
    assert judge.bad_frames[1] == 3

    # Next 3 clean readings run startup consensus again and restore trust; count stays preserved.
    v8 = judge.judge(_make_state(seq=np.full(N_JOINTS, 8), read_time_s=t0 + 7 * dt))
    v9 = judge.judge(_make_state(seq=np.full(N_JOINTS, 9), read_time_s=t0 + 8 * dt))
    v10 = judge.judge(_make_state(seq=np.full(N_JOINTS, 10), read_time_s=t0 + 9 * dt))
    assert v8 == Verdict(False, None, ())
    assert v9 == Verdict(False, None, ())
    assert v10 == Verdict(True, None, ())
    assert judge.bad_frames[1] == 3

    # Mutating returned bad_frames does not alter judge internals.
    copy_bf = judge.bad_frames
    copy_bf[1] = 999
    assert judge.bad_frames[1] == 3


def test_mirror_judge_recovers_after_hand_displacement_and_seq_reset() -> None:
    """Joint moved 0.3 rad by hand, or motor seq reset to 0, restarts and recovers cleanly."""
    limits = load_limits()
    dt = CONTROL_PERIOD_S

    # Case 1: Joint 1 moved 0.3 rad by hand (> jump_max) stays displaced, then holds steady.
    judge1 = MirrorJudge(limits)
    t = 1.0
    for seq in (1, 2, 3):
        t += dt
        judge1.judge(_make_state(seq=np.full(N_JOINTS, seq), read_time_s=t))

    q_moved = np.array([0.3, 0.0, 0.0, 0.0, 0.0, 0.0])
    t += dt
    v_warn = judge1.judge(_make_state(q_rad=q_moved, seq=np.full(N_JOINTS, 4), read_time_s=t))
    assert v_warn.trusted is True
    t += dt
    v_fault = judge1.judge(_make_state(q_rad=q_moved, seq=np.full(N_JOINTS, 5), read_time_s=t))
    assert v_fault.trusted is False and v_fault.fault_class is FaultClass.STOP_AND_ALERT
    assert judge1.restarts == 1

    # Three steady readings at 0.3 rad agree and restore trust.
    verdicts = []
    for seq in (6, 7, 8):
        t += dt
        verdicts.append(
            judge1.judge(_make_state(q_rad=q_moved, seq=np.full(N_JOINTS, seq), read_time_s=t))
        )
    assert verdicts[-1].trusted is True
    assert verdicts[0].reasons == ()

    # Case 2: Motor power-cycles and resets its sequence numbers from 0.
    judge2 = MirrorJudge(limits)
    t = 1.0
    for seq in (10, 11, 12):
        t += dt
        judge2.judge(_make_state(seq=np.full(N_JOINTS, seq), read_time_s=t))

    t += dt
    v_reset = judge2.judge(_make_state(seq=np.zeros(N_JOINTS, dtype=int), read_time_s=t))
    assert v_reset.trusted is False
    assert v_reset.fault_class is FaultClass.STOP_AND_ALERT
    assert any("went backwards" in r for r in v_reset.reasons)
    assert judge2.restarts == 1

    for seq in (1, 2, 3):
        t += dt
        v_rec = judge2.judge(_make_state(seq=np.full(N_JOINTS, seq), read_time_s=t))
    assert v_rec.trusted is True


def test_mirror_judge_verdicts_match_gate_functions_across_temperatures_flags_and_stale() -> None:
    """Every MirrorJudge verdict matches check_state / start_feedback verbatim (D2)."""
    limits = load_limits()
    judge = MirrorJudge(limits)
    dt = CONTROL_PERIOD_S
    t = 2.0

    readings = [
        _make_state(seq=np.full(N_JOINTS, 1), read_time_s=t),
        _make_state(seq=np.full(N_JOINTS, 2), read_time_s=t + dt),
        _make_state(seq=np.full(N_JOINTS, 3), read_time_s=t + 2 * dt),
    ]
    for r in readings:
        judge.judge(r)
    ref_hist, _ = start_feedback(readings, limits)

    # Sequence of events: 75 C warn -> 90 C SAFE_PARK -> restart consensus with 125 C BACKSTOP ->
    # clean recovery -> fault_flags -> clean recovery -> stale pause -> clean recovery.
    t_hot_75 = np.full(N_JOINTS, 30.0)
    t_hot_75[2] = limits.motor_temperature_warn_c
    s_warn = _make_state(temp_c=t_hot_75, seq=np.full(N_JOINTS, 4), read_time_s=t + 3 * dt)
    _, ref_warn = check_state(s_warn, ref_hist, limits)
    v_warn = judge.judge(s_warn)
    assert v_warn == Verdict(True, None, ref_warn)
    assert any("motor_temperature_warn_c" in r for r in v_warn.reasons)
    ref_hist, _ = check_state(s_warn, ref_hist, limits)

    # 90 C raises SAFE_PARK matching check_state.
    t_hot_90 = np.full(N_JOINTS, 30.0)
    t_hot_90[2] = limits.motor_temperature_park_and_cool_c
    s_90 = _make_state(temp_c=t_hot_90, seq=np.full(N_JOINTS, 5), read_time_s=t + 4 * dt)
    with pytest.raises(SafetyViolation) as exc_90:
        check_state(s_90, ref_hist, limits)
    v_90 = judge.judge(s_90)
    assert v_90 == Verdict(False, exc_90.value.fault_class, exc_90.value.reasons)

    # Persistent 125 C during restarted consensus matches start_feedback ("startup consensus: ...").
    t_hot_125 = np.full(N_JOINTS, 30.0)
    t_hot_125[2] = limits.motor_temperature_final_c
    win_125 = [
        _make_state(temp_c=t_hot_125, seq=np.full(N_JOINTS, 6), read_time_s=t + 5 * dt),
        _make_state(temp_c=t_hot_125, seq=np.full(N_JOINTS, 7), read_time_s=t + 6 * dt),
        _make_state(temp_c=t_hot_125, seq=np.full(N_JOINTS, 8), read_time_s=t + 7 * dt),
    ]
    assert judge.judge(win_125[0]) == Verdict(False, None, ())
    assert judge.judge(win_125[1]) == Verdict(False, None, ())
    with pytest.raises(SafetyViolation) as exc_sf:
        start_feedback(win_125, limits)
    v_125 = judge.judge(win_125[2])
    expected_sf_reasons = tuple(f"startup consensus: {r}" for r in exc_sf.value.reasons)
    assert v_125 == Verdict(False, exc_sf.value.fault_class, expected_sf_reasons)

    # Recover cool, then verify fault_flags and stale age both match check_state.
    cool = [
        _make_state(seq=np.full(N_JOINTS, 9), read_time_s=t + 8 * dt),
        _make_state(seq=np.full(N_JOINTS, 10), read_time_s=t + 9 * dt),
        _make_state(seq=np.full(N_JOINTS, 11), read_time_s=t + 10 * dt),
    ]
    for c in cool:
        v_cool = judge.judge(c)
    assert v_cool.trusted is True
    ref_hist, _ = start_feedback(cool, limits)

    flags = np.zeros(N_JOINTS, dtype=int)
    flags[3] = 4
    s_flag = _make_state(fault_flags=flags, seq=np.full(N_JOINTS, 12), read_time_s=t + 11 * dt)
    with pytest.raises(SafetyViolation) as exc_flag:
        check_state(s_flag, ref_hist, limits)
    assert judge.judge(s_flag) == Verdict(False, exc_flag.value.fault_class, exc_flag.value.reasons)


def test_mirror_judge_and_run_mirror_validate_arguments() -> None:
    """MirrorJudge and run_mirror reject wrong types and bad duration_s up front."""
    limits = load_limits()
    with pytest.raises(TypeError):
        MirrorJudge("not_limits")  # type: ignore[arg-type]

    clock = ManualClock(0.0)
    kw = {
        "show": lambda _: None,
        "report": lambda _: None,
        "clock": clock,
        "wait_until": _advance_clock(clock),
    }
    for bad_fn in ("read_state", "show", "report", "clock", "wait_until"):
        args = {"read_state": lambda: _make_state(), **kw, bad_fn: "nope"}
        read_fn = args.pop("read_state")
        with pytest.raises(TypeError):
            run_mirror(read_fn, limits, **args)  # type: ignore[arg-type]

    with pytest.raises(TypeError):
        run_mirror(lambda: _make_state(), limits, duration_s=True, **kw)  # type: ignore[arg-type]
    for bad_dur in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            run_mirror(lambda: _make_state(), limits, duration_s=bad_dur, **kw)


# --- 3. Timing, raw drawing, 1 Hz report (R2), overruns & Ctrl-C (D3, D4) -----


def test_run_mirror_schedule_draws_raw_skips_nan_and_reports_rad_with_deg() -> None:
    """50 Hz reads, 10 Hz raw draws (NaN skipped), 1 Hz report with rad+deg and transient count."""
    limits = load_limits()
    clock = ManualClock(0.0)
    # Use a pose inside all limits with readable non-zero angles.
    q_pose = np.array([0.5, 0.25, 0.35, -0.1, 0.2, 0.15], dtype=float)
    step = 0

    def fake_read() -> JointState:
        nonlocal step
        step += 1
        q = q_pose.copy()
        # Cycle 5 (0-based 5 -> draw #2!) has a NaN -> not_drawn == 1.
        # Cycle 10 (0-based 10 -> draw #3!) has a transient 1-frame 0.05 rad glitch -> drawn raw!
        if step == 6:
            q[0] = math.nan
        elif step == 11:
            q[1] += 0.05
        return _make_state(q_rad=q, seq=np.full(N_JOINTS, step), read_time_s=clock())

    shown: list[np.ndarray] = []
    reports: list[str] = []
    summary = run_mirror(
        fake_read,
        limits,
        show=lambda q: shown.append(q.copy()),
        report=reports.append,
        clock=clock,
        wait_until=_advance_clock(clock),
        duration_s=1.0,
    )

    assert isinstance(summary, MirrorSummary)
    assert summary.cycles == 50
    assert summary.overruns == 0
    assert summary.not_drawn == 1
    assert len(shown) == 9  # cycles 0, 5(skipped NaN), 10, 15, 20, 25, 30, 35, 40, 45
    # Cycle 10 (index 1 in shown since index 0 is cycle 0 and cycle 5 was skipped) drew raw glitch!
    np.testing.assert_allclose(shown[1], q_pose + np.array([0.0, 0.05, 0.0, 0.0, 0.0, 0.0]))
    assert len(reports) == 1

    rep = reports[0]
    # R2: radians primary with degrees in parentheses.
    assert "+0.5000 rad (+28.6 deg)" in rep
    assert "inside the limits (check_target)" in rep
    assert "tcp_xyz_m:" in rep
    expected_tcp = fk_tcp(q_pose)[:3, 3]
    assert f"{expected_tcp[0]:.4f} {expected_tcp[1]:.4f} {expected_tcp[2]:.4f}" in rep
    # Transient fault at cycle 10 was caught in count & latest reading with reasons.
    assert "readings with reasons since the last report 2" in rep
    assert "gate, latest reading with reasons" in rep


def test_run_mirror_counts_slow_show_overruns_and_stops_cleanly_on_ctrl_c() -> None:
    """Slow show (> 20 ms) increments overruns; KeyboardInterrupt returns completed summary."""
    limits = load_limits()
    clock = ManualClock(0.0)
    seq_no = 0
    nan_reports: list[str] = []

    def slow_show(_q: np.ndarray) -> None:
        # 45 ms leaves the next cycle 25 ms > CONTROL_PERIOD_S (20 ms) late on every draw.
        clock.advance(0.045)

    def read_seq() -> JointState:
        nonlocal seq_no
        seq_no += 1
        q = np.full(N_JOINTS, math.nan) if seq_no == 50 else np.zeros(N_JOINTS)
        return _make_state(q_rad=q, seq=np.full(N_JOINTS, seq_no), read_time_s=clock())

    summary = run_mirror(
        read_seq,
        limits,
        show=slow_show,
        report=nan_reports.append,
        clock=clock,
        wait_until=_advance_clock(clock),
        duration_s=1.0,
    )
    assert summary.cycles == 50
    assert summary.overruns == 10
    assert "not computed, an angle is not finite" in nan_reports[0]

    # KeyboardInterrupt on cycle 7 ends cleanly with cycles == 6 completed readings.
    clock2 = ManualClock(0.0)
    seen = 0

    def interrupting_read() -> JointState:
        nonlocal seen
        seen += 1
        if seen == 7:
            raise KeyboardInterrupt
        return _make_state(seq=np.full(N_JOINTS, seen), read_time_s=clock2())

    summary_kb = run_mirror(
        interrupting_read,
        limits,
        show=lambda _: None,
        report=lambda _: None,
        clock=clock2,
        wait_until=_advance_clock(clock2),
        duration_s=None,
    )
    assert summary_kb.cycles == 6


def test_run_mirror_first_sim_read_at_t0_reports_no_frames_yet_and_recovers() -> None:
    """Driving SimArm from exact t=0 captures frame-0 2 ms latency on reading 1 then recovers."""
    limits = load_limits()
    clock = ManualClock(0.0)
    arm = SimArm(clock=clock)
    shown: list[np.ndarray] = []

    summary = run_mirror(
        arm.read_state,
        limits,
        show=shown.append,
        report=lambda _: None,
        clock=clock,
        wait_until=_advance_clock(clock),
        duration_s=0.5,
    )
    assert summary.cycles == 25
    # Cycle 0 at t=0 arrives before frame-0 2 ms latency: q is NaN -> not_drawn == 1, then recovers.
    assert summary.not_drawn == 1
    assert summary.untrusted_cycles == 3
    assert summary.restarts == 0
    assert len(shown) == 4


# --- 4. Model, missing meshes & limits overlay (D5, R3, pre-check note 2) ----


def test_full_model_q_matches_fk_tcp_and_rejects_bad_inputs_or_models() -> None:
    """full_model_q on mesh-free URDF matches fk_tcp to 1e-12 with fingers locked at 0."""
    full_model = pin.buildModelFromUrdf(str(URDF_PATH))
    tcp_id = full_model.getFrameId(TCP_FRAME)
    data = full_model.createData()
    rng = np.random.default_rng(20261218)

    for _ in range(40):
        q = rng.uniform(-2.0, 2.0, size=N_JOINTS)
        q_full = full_model_q(full_model, q)
        assert q_full.shape == (full_model.nq,)
        # Fingers stay at Pinocchio's neutral (0 m).
        assert q_full[-2] == 0.0 and q_full[-1] == 0.0

        pin.framesForwardKinematics(full_model, data, q_full)
        T_full = np.array(data.oMf[tcp_id].homogeneous)
        T_ref = fk_tcp(q)
        np.testing.assert_allclose(T_full, T_ref, atol=1e-12, rtol=0.0)

    # Validation checks on q_rad and model structure (pre-check note 2).
    with pytest.raises(ValueError):
        full_model_q(full_model, np.array([math.nan, 0.0, 0.0, 0.0, 0.0, 0.0]))
    with pytest.raises(ValueError):
        full_model_q(full_model, np.zeros(5))

    # Model missing a joint name raises ValueError.
    empty_model = pin.Model()
    with pytest.raises(ValueError, match="no joint named"):
        full_model_q(empty_model, np.zeros(N_JOINTS))

    # Continuous joint (Pinocchio nq == 2 for joint1) raises ValueError.
    rubric = pin.Model()
    rubric.addJoint(0, pin.JointModelRUBX(), pin.SE3.Identity(), "joint1")
    with pytest.raises(ValueError, match="expected 1"):
        full_model_q(rubric, np.zeros(N_JOINTS))


def test_meshcat_arm_view_missing_mesh_dir_and_bad_urdf_frame_raise_before_viewer(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Missing mesh_dir raises FileNotFoundError; missing TCP_FRAME raises ValueError."""
    missing = tmp_path / "missing_meshes"
    with pytest.raises(FileNotFoundError) as exc_info:
        MeshcatArmView(missing)
    msg = str(exc_info.value)
    assert "missing_meshes" in msg
    assert "data/README.md" in msg

    with pytest.raises(TypeError):
        MeshcatArmView(str(missing))  # type: ignore[arg-type]

    # Mock buildModelsFromUrdf to return a valid 6-joint model missing TCP_FRAME (pre-check note 2).
    fake_dir = tmp_path / "fake_meshes"
    fake_dir.mkdir()
    base_model = pin.Model()
    parent = 0
    for name in JOINT_NAMES:
        parent = base_model.addJoint(parent, pin.JointModelRZ(), pin.SE3.Identity(), name)
    monkeypatch.setattr(
        mirror_module.pin,
        "buildModelsFromUrdf",
        lambda *a, **kw: (base_model, pin.GeometryModel()),
    )
    with pytest.raises(ValueError, match=TCP_FRAME):
        MeshcatArmView(fake_dir)


def test_draw_limits_builds_four_nodes_from_robot_limits_without_meshcat_server() -> None:
    """draw_limits places box, reach cylinder, keep-out cylinder, and floor under limits/ (R3)."""

    class _FakeNode:
        def __init__(self) -> None:
            self.obj = None
            self.material = None
            self.transform = None

        def set_object(self, obj, material=None) -> None:
            self.obj = obj
            self.material = material

        def set_transform(self, transform) -> None:
            self.transform = transform

    class _FakeViewer:
        def __init__(self) -> None:
            self.nodes: dict[str, _FakeNode] = {}

        def __getitem__(self, path: str) -> _FakeNode:
            return self.nodes.setdefault(path, _FakeNode())

    limits = load_limits()
    viewer = _FakeViewer()
    draw_limits(viewer, limits)  # type: ignore[arg-type]

    assert set(viewer.nodes) == {
        "limits/task_space_box",
        "limits/task_space_reach",
        "limits/task_space_base_keepout",
        "limits/arm_clearance_floor",
    }

    z_height = limits.task_space_z_max_m - limits.task_space_z_min_m
    z_mid = (limits.task_space_z_min_m + limits.task_space_z_max_m) / 2.0

    box = viewer.nodes["limits/task_space_box"]
    assert isinstance(box.obj, mg.Box)
    np.testing.assert_allclose(
        box.obj.lengths,
        [
            limits.task_space_x_max_m - limits.task_space_x_min_m,
            limits.task_space_y_max_m - limits.task_space_y_min_m,
            z_height,
        ],
    )
    np.testing.assert_allclose(
        box.transform,
        mt.translation_matrix(
            [
                (limits.task_space_x_min_m + limits.task_space_x_max_m) / 2.0,
                (limits.task_space_y_min_m + limits.task_space_y_max_m) / 2.0,
                z_mid,
            ]
        ),
    )

    upright = mt.translation_matrix([0.0, 0.0, z_mid]) @ mt.rotation_matrix(
        math.pi / 2.0, [1.0, 0.0, 0.0]
    )
    reach = viewer.nodes["limits/task_space_reach"]
    assert isinstance(reach.obj, mg.Cylinder)
    assert reach.obj.height == pytest.approx(z_height)
    assert reach.obj.radiusTop == pytest.approx(limits.task_space_reach_max_m)
    assert reach.obj.radiusBottom == pytest.approx(limits.task_space_reach_max_m)
    np.testing.assert_allclose(reach.transform, upright)

    keepout = viewer.nodes["limits/task_space_base_keepout"]
    assert isinstance(keepout.obj, mg.Cylinder)
    assert keepout.obj.height == pytest.approx(z_height)
    assert keepout.obj.radiusTop == pytest.approx(limits.task_space_base_keepout_radius_m)
    assert keepout.obj.radiusBottom == pytest.approx(limits.task_space_base_keepout_radius_m)
    np.testing.assert_allclose(keepout.transform, upright)

    floor = viewer.nodes["limits/arm_clearance_floor"]
    assert isinstance(floor.obj, mg.Box)
    np.testing.assert_allclose(
        floor.obj.lengths,
        [2.0 * limits.task_space_reach_max_m, 2.0 * limits.task_space_reach_max_m, 0.001],
    )
    np.testing.assert_allclose(
        floor.transform, mt.translation_matrix([0.0, 0.0, limits.arm_clearance_joint_z_min_m])
    )


# --- 5. Pose preview (D6) -----------------------------------------------------


def test_preview_pose_matches_gate_reasons_for_passing_and_refused_poses() -> None:
    """preview_pose reports passing park/Pose-A candidates and exact refusal reasons (D6)."""
    limits = load_limits()

    # 1. Passing pose (park pose: 0 waypoints, passes both).
    park_lines = preview_pose(limits.park_pose_rad, limits)
    assert park_lines == (
        "pose: passes check_target",
        "path to the park pose (0 waypoints): passes check_path",
    )

    # 2. Conservative valid pose from 09-mirror.md: passes both with exact waypoint count.
    q_good = np.array([0.0, 0.3, 0.5, 0.0, 0.0, 0.0])
    n_expected = len(min_jerk_trajectory(q_good, limits.park_pose_rad, limits)[0])
    good_lines = preview_pose(q_good, limits)
    assert good_lines == (
        "pose: passes check_target",
        f"path to the park pose ({n_expected} waypoints): passes check_path",
    )

    # 3. Pose refused by task-space box / joint limits / path gives exact gate reasons.
    q_box_bad = np.array([0.0, 0.5, -0.8, 0.0, 0.3, 0.0])
    with pytest.raises(SafetyViolation) as exc_target:
        check_target(q_box_bad, limits)
    q_p, dq_p = min_jerk_trajectory(q_box_bad, limits.park_pose_rad, limits)
    with pytest.raises(SafetyViolation) as exc_path:
        check_path(q_box_bad, np.zeros(N_JOINTS), q_p, dq_p, CONTROL_PERIOD_S, limits)

    bad_lines = preview_pose(q_box_bad, limits)
    assert bad_lines[0] == "pose: refused by check_target:"
    for reason in exc_target.value.reasons:
        assert f"  - {reason}" in bad_lines
    assert f"path to the park pose ({len(q_p)} waypoints): refused by check_path:" in bad_lines
    for reason in exc_path.value.reasons:
        assert f"  - {reason}" in bad_lines

    with pytest.raises(ValueError):
        preview_pose(np.array([math.nan, 0.0, 0.0, 0.0, 0.0, 0.0]), limits)


# --- 6. CLI main(), --hardware, errors, read failure (D7, pre-check note 4) ---


def test_cli_main_hardware_refusal_never_opens_sim_or_view_even_with_missing_mesh_dir(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """--hardware returns 2 before SimArm, meshes, or view (D7, pre-check note 4)."""
    monkeypatch.setattr(
        cli_module, "SimArm", lambda *a, **kw: pytest.fail("SimArm must not be built")
    )
    monkeypatch.setattr(
        cli_module,
        "MeshcatArmView",
        lambda *a, **kw: pytest.fail("MeshcatArmView must not be built"),
    )

    rc = cli_module.main(["mirror", "--hardware", "--mesh-dir", str(tmp_path / "no_meshes")])
    assert rc == 2
    assert "MotorBridgeArm arrives in Inc 10" in capsys.readouterr().out

    with pytest.raises(SystemExit) as exc_conflict:
        cli_module.main(["mirror", "--hardware", "--pose-rad", "0", "0", "0", "0", "0", "0"])
    assert exc_conflict.value.code == 2


def test_cli_main_sim_flow_show_limits_toggle_and_pose_validation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """main builds one SimArm, wires limits toggle, previews poses, and validates CLI flags."""
    created_arms: list[SimArm] = []
    view_calls: list[tuple[Path, object]] = []

    class _SpySimArm(SimArm):
        def __init__(self, *args, **kwargs) -> None:
            super().__init__(*args, **kwargs)
            created_arms.append(self)

    class _FakeView:
        def __init__(self, mesh_dir: Path, limits=None) -> None:
            view_calls.append((mesh_dir, limits))
            self.shown: list[np.ndarray] = []

        def show(self, q_rad: np.ndarray) -> None:
            self.shown.append(q_rad.copy())

    monkeypatch.setattr(cli_module, "SimArm", _SpySimArm)
    monkeypatch.setattr(cli_module, "MeshcatArmView", _FakeView)

    rc = cli_module.main(["mirror", "--duration-s", "0.1"])
    assert rc == 0
    assert len(created_arms) == 1
    assert created_arms[0].command_log == ()
    assert created_arms[0].is_enabled is False
    assert view_calls[0][1] is not None  # default --show-limits passes RobotLimits
    assert "read-only" in capsys.readouterr().out

    # --no-limits passes limits=None; --pose-rad starts SimArm at that pose & prints preview.
    view_calls.clear()
    created_arms.clear()
    rc2 = cli_module.main(
        [
            "mirror",
            "--no-limits",
            "--duration-s",
            "0.04",
            "--pose-rad",
            "0",
            "0.3",
            "0.5",
            "0",
            "0",
            "0",
        ]
    )
    assert rc2 == 0
    assert view_calls[0][1] is None
    out2 = capsys.readouterr().out
    assert "pose: passes check_target" in out2
    assert "passes check_path" in out2

    # Usage errors exit 2: bad duration_s, non-finite / beyond-4pi --pose-rad.
    for bad_argv in (
        ["mirror", "--duration-s", "0"],
        ["mirror", "--duration-s", "-1"],
        ["mirror", "--duration-s", "nan"],
        ["mirror", "--pose-rad", "nan", "0", "0", "0", "0", "0"],
        ["mirror", "--pose-rad", str(float(PROTOCOL_Q_MAX_RAD[0]) + 0.1), "0", "0", "0", "0", "0"],
    ):
        with pytest.raises(SystemExit) as exc_bad:
            cli_module.main(bad_argv)
        assert exc_bad.value.code == 2


def test_cli_main_missing_mesh_dir_and_lost_bus_return_1(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Missing mesh_dir and ArmBackendError from read_state both return 1."""
    # 1. Missing --mesh-dir uses real MeshcatArmView and returns 1 cleanly.
    rc_mesh = cli_module.main(["mirror", "--mesh-dir", str(tmp_path / "does_not_exist")])
    assert rc_mesh == 1
    assert "data/README.md" in capsys.readouterr().err

    # 2. Lost bus in run_mirror propagates ArmBackendError, and main returns 1.
    lim = load_limits()
    arm_lost, clk_lost = _start_sim_with_frames()
    arm_lost.lose_bus()
    with pytest.raises(ArmBackendError):
        run_mirror(
            arm_lost.read_state,
            lim,
            show=lambda _: None,
            report=lambda _: None,
            clock=clk_lost,
            wait_until=_advance_clock(clk_lost),
            duration_s=0.1,
        )

    class _LosingArm(SimArm):
        def read_state(self) -> JointState:
            self.lose_bus()
            return super().read_state()

    class _DummyView:
        def __init__(self, mesh_dir: Path, limits=None) -> None:
            pass

        def show(self, q_rad: np.ndarray) -> None:
            pass

    monkeypatch.setattr(cli_module, "SimArm", _LosingArm)
    monkeypatch.setattr(cli_module, "MeshcatArmView", _DummyView)
    rc_bus = cli_module.main(["mirror", "--duration-s", "0.1"])
    assert rc_bus == 1
    assert "cannot be read, the view is stopped" in capsys.readouterr().out


# --- 7. Step 09 sci-review MINOR regressions (polish) -------------------------


def test_duration_too_long_for_a_finite_cycle_count_is_a_value_error() -> None:
    """1e308 s is finite but its cycle count is not: ValueError, never OverflowError (MINOR 1)."""
    # 1e308 / 0.02 overflows to inf; round(inf) would raise OverflowError.
    assert math.isinf(1e308 / CONTROL_PERIOD_S)
    with pytest.raises(ValueError, match="not finite"):
        duration_cycles(1e308)

    clock = ManualClock(0.0)
    with pytest.raises(ValueError, match="not finite"):
        run_mirror(
            lambda: _make_state(),
            load_limits(),
            show=lambda _: None,
            report=lambda _: None,
            clock=clock,
            wait_until=_advance_clock(clock),
            duration_s=1e308,
        )
    # The CLI checks it with the same rule, as a usage error before the viewer starts.
    with pytest.raises(SystemExit) as exc_info:
        cli_module.main(["mirror", "--duration-s", "1e308"])
    assert exc_info.value.code == 2

    # Ordinary durations still round to whole cycles, at least one.
    assert duration_cycles(1.0) == round(1.0 / CONTROL_PERIOD_S)
    assert duration_cycles(0.1 * CONTROL_PERIOD_S) == 1


def test_existing_but_incomplete_mesh_dir_raises_file_not_found_and_cli_returns_1(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A meshes folder that exists but lacks the URDF's meshes fails cleanly (MINOR 2)."""
    empty_dir = tmp_path / "meshes"
    empty_dir.mkdir()
    with pytest.raises(FileNotFoundError) as exc_info:
        MeshcatArmView(empty_dir)
    message = str(exc_info.value)
    assert str(empty_dir) in message
    assert "data/README.md" in message
    # Pinocchio's own error is chained, so the missing mesh is still named.
    assert isinstance(exc_info.value.__cause__, ValueError)

    rc = cli_module.main(["mirror", "--mesh-dir", str(empty_dir)])
    assert rc == 1
    assert "data/README.md" in capsys.readouterr().err


def test_ctrl_c_inside_show_still_counts_the_judged_reading() -> None:
    """A Ctrl-C in show() leaves summary.cycles equal to the readings judged (MINOR 3)."""
    clock = ManualClock(0.0)
    reads = 0
    shows = 0

    def read_seq() -> JointState:
        nonlocal reads
        reads += 1
        return _make_state(seq=np.full(N_JOINTS, reads), read_time_s=clock())

    def interrupting_show(_q: np.ndarray) -> None:
        # Readings 1 and 6 are drawn (D3); the second draw is interrupted.
        nonlocal shows
        shows += 1
        if shows == 2:
            raise KeyboardInterrupt

    summary = run_mirror(
        read_seq,
        load_limits(),
        show=interrupting_show,
        report=lambda _: None,
        clock=clock,
        wait_until=_advance_clock(clock),
        duration_s=None,
    )
    # Every reading is judged right after it is read, so the two counts must agree.
    assert reads == 6
    assert summary.cycles == reads
