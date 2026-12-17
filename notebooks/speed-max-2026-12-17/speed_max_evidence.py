"""Evidence for the feedback,speed_max value (question 10 of docs/plans/foundation.md).

Run in the hivelab environment: python speed_max_evidence.py (no arguments, seed 7).

A. Lower bound: the measured speed of correct moves. Planned min-jerk moves streamed on
   SimArm; measured speed per new frame = dq / d(frame time), frame time = read_time - age.
   Then the same frames passed through motorbridge's 16-bit decode, plus assumed jitter on
   the frame times. SimArm cannot overshoot (first-order lag), so overshoot is not covered.
B. Upper bound: a fall under gravity. For poses that pass check_target, one joint loses
   torque while the others hold: alpha = g_i / M_ii (Pinocchio, no rotor inertia, no
   friction, no payload: an upper bound on alpha). From rest, the time until each check
   fires and how far the tool has moved by then.
"""

import itertools

import numpy as np
import pinocchio as pin

from hivelab.arm.sim import ManualClock, SimArm
from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS, PROTOCOL_Q_MAX_RAD
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import _load_model, fk_tcp, gravity_torque_nm
from hivelab.safety.gate import SafetyViolation, check_target
from hivelab.safety.limits import load_limits

limits = load_limits()
rng = np.random.default_rng(7)
low, high = limits.joint_position_min_rad, limits.joint_position_max_rad
DT = CONTROL_PERIOD_S


def passing_poses(n_tries: int) -> np.ndarray:
    """Random poses within the joint ranges that pass check_target."""
    poses = []
    for _ in range(n_tries):
        q = rng.uniform(low, high)
        try:
            check_target(q, limits)
        except SafetyViolation:
            continue
        poses.append(q)
    return np.array(poses)


def wire_q(values: np.ndarray) -> np.ndarray:
    """Encode to the status frame's u16 and decode as motorbridge does (float32)."""
    raw = np.clip(np.rint((values / PROTOCOL_Q_MAX_RAD + 1.0) * 0x7FFF), 0, 0xFFFF)
    decoded = (raw.astype(np.float32) / np.float32(0x7FFF) - np.float32(1.0)) * np.float32(
        PROTOCOL_Q_MAX_RAD
    )
    return decoded.astype(np.float64)


# --- A. Measured speed of correct moves ------------------------------------------------
poses = passing_poses(6000)
print(f"{len(poses)} of 6000 random poses pass check_target")
clock = ManualClock(0.0)
arm = SimArm(clock=clock)
clock.advance(0.5 * DT)
start = arm.read_state()
q_cmd = start.q_rad.copy()
arm.enable(gravity_torque_nm(q_cmd))
frame_q, frame_t, cmd_dq = [], [], []
last_seq = None
for goal in poses[:25]:
    q_way, dq_way = min_jerk_trajectory(q_cmd, goal, limits)
    hold = int(1.0 / DT)
    q_way = np.vstack([q_way, np.repeat(goal[None], hold, axis=0)])
    dq_way = np.vstack([dq_way, np.zeros((hold, N_JOINTS))])
    for q_wp, dq_wp in zip(q_way, dq_way, strict=True):
        arm.command_position(q_wp, dq_wp, gravity_torque_nm(q_wp))
        clock.advance(DT)
        state = arm.read_state()
        if last_seq is not None and np.any(state.seq == last_seq):
            raise RuntimeError("expected a new frame on every read")
        last_seq = state.seq.copy()
        frame_q.append(state.q_rad.copy())
        frame_t.append(state.read_time_s - state.age_s)
        cmd_dq.append(dq_wp)
    q_cmd = goal
frame_q, frame_t, cmd_dq = np.array(frame_q), np.array(frame_t), np.array(cmd_dq)
print(
    f"A. {len(frame_q)} frames over 25 moves; commanded peak |dq| {np.abs(cmd_dq).max():.4f} rad/s"
)


def measured_speed(q: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Finite-difference speed between successive frames, per joint, rad/s."""
    return np.abs(np.diff(q, axis=0) / np.diff(t, axis=0))


cases = {"SimArm, exact": (frame_q, frame_t)}
q_wire = wire_q(frame_q)
cases["+ 16-bit decode"] = (q_wire, frame_t)
for jitter_s in (0.0003, 0.001):
    t_jit = frame_t + rng.normal(0.0, jitter_s, frame_t.shape)
    cases[f"+ decode + frame-time jitter sd {jitter_s * 1e3:.1f} ms"] = (q_wire, t_jit)
for name, (q, t) in cases.items():
    v = measured_speed(q, t)
    print(f"   {name:42s} p99.9 {np.percentile(v, 99.9):.3f}, max {v.max():.3f} rad/s")

# --- B. A fall under gravity, one joint losing torque -----------------------------------
model, _ = _load_model()
data = model.createData()
alpha = np.empty((len(poses), N_JOINTS))
for n, q in enumerate(poses):
    mass = pin.crba(model, data, q)
    g = gravity_torque_nm(q)
    alpha[n] = -g / np.diag(mass)  # q_ddot of joint i alone, others held
worst = np.argmax(np.abs(alpha), axis=0)
print("\nB. Worst fall acceleration over passing poses (no rotor inertia, no friction):")
for i in range(N_JOINTS):
    print(
        f"   joint{i + 1}: max |alpha| {np.abs(alpha[:, i]).max():8.1f} rad/s^2, "
        f"median {np.median(np.abs(alpha[:, i])):7.1f}"
    )

jump_speed = limits.feedback_jump_max_rad / DT
err_max, grace = limits.tracking_joint_error_max_rad, limits.tracking_grace_s


def tool_shift_m(q: np.ndarray, i: int, angle: float) -> float:
    """How far the tool point moves when joint i turns by angle (rad)."""
    q2 = q.copy()
    q2[i] += angle
    return float(np.linalg.norm(fk_tcp(q2)[:3, 3] - fk_tcp(q)[:3, 3]))


# A fall from rest, joint i alone, constant alpha. The measured speed is the mean over the
# last frame interval (half a frame behind the true speed), and the next frame can come up to
# one interval later: + 1.5 frames. A check that needs a second bad frame adds one more:
# + 2.5 frames (the jump check always; the speed check when an overspeed frame is "bad").
def first_check_s(a: float, speed_max: float | None, speed_frames: float) -> float:
    """Time from the start of the fall until the first check fires, in s."""
    times = [jump_speed / a + 2.5 * DT, np.sqrt(2 * err_max / a) + grace]
    if speed_max is not None:
        times.append(speed_max / a + speed_frames * DT)
    return min(times)


candidates = [None, 0.45, 0.5, 0.6, 0.8, 1.0]
rules = {
    "the first overspeed frame stops the arm": 1.5,
    "an overspeed frame is bad, the second in a row stops the arm": 2.5,
}
for (rule, speed_frames), slow_down in itertools.product(rules.items(), (1, 4)):
    print(
        f"\n   Falls {slow_down}x slower than modelled, {rule}: worst tool shift over the "
        "passing poses (joints 2-5) before the first check fires"
    )
    for v in candidates:
        worst_shift, worst_case = 0.0, None
        for n, q in enumerate(poses):
            for i in (1, 2, 3, 4):
                a = abs(alpha[n, i]) / slow_down
                if a == 0.0:
                    continue
                t = first_check_s(a, v, speed_frames)
                shift = tool_shift_m(q, i, np.sign(alpha[n, i]) * 0.5 * a * t * t)
                if shift > worst_shift:
                    worst_shift, worst_case = shift, (i + 1, t, 0.5 * a * t * t, a)
        joint, t, angle, a = worst_case
        label = "no speed watch" if v is None else f"speed_max {v} rad/s"
        print(
            f"   {label:20s} {worst_shift * 1e3:5.0f} mm  (joint{joint}, alpha {a:5.1f} rad/s^2, "
            f"caught after {t * 1e3:4.0f} ms, {angle:.3f} rad)"
        )
