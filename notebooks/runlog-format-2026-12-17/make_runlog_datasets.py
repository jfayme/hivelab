"""Build three 1-hour, 50 Hz run-log datasets for the run-log format benchmark.

best:      SimArm as it reports today (smooth float64, constant temperature and age).
realistic: the same motion with sensor noise, passed through motorbridge's RobStride status
           decoding (16-bit integers decoded in float32, refs/code/motorbridge
           motor_vendors/robstride/src/protocol.rs decode_status_frame), widened to float64;
           host timing jitter on read_time_s and age_s. The noise sizes are assumptions.
random:    every float column uniform random (the worst case for compression).

Motion: random min-jerk moves inside the joint ranges, each followed by a hold of 2-20 s.

Run: python make_runlog_datasets.py <dataset_dir> <robot_limits.csv>
"""

import sys
from pathlib import Path

import numpy as np

from hivelab.arm.sim import ManualClock, SimArm
from hivelab.constants import (
    CONTROL_PERIOD_S,
    N_JOINTS,
    PROTOCOL_Q_MAX_RAD,
    PROTOCOL_TAU_MAX_NM,
)
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.robot.model import gravity_torque_nm
from hivelab.safety.limits import load_limits

OUT = Path(sys.argv[1])
LIMITS = load_limits(sys.argv[2])
CYCLES = 3600 * 50  # one hour at 50 Hz
rng = np.random.default_rng(0)

# --- 1. Simulate: plan moves and holds, stream them, read every cycle -----------------
# Goals stay within half of each joint's range around its centre, so no move nears a limit.
low = LIMITS.joint_position_min_rad
high = LIMITS.joint_position_max_rad
centre, half = (low + high) / 2, (high - low) / 2
q_cmd = np.zeros(N_JOINTS)
plan_q, plan_dq = [], []
while sum(len(part) for part in plan_q) < CYCLES:
    goal = centre + 0.5 * half * rng.uniform(-1, 1, N_JOINTS)
    q_way, dq_way = min_jerk_trajectory(q_cmd, goal, LIMITS)
    hold = int(rng.uniform(2, 20) / CONTROL_PERIOD_S)
    plan_q += [q_way, np.repeat(goal[None], hold, axis=0)]
    plan_dq += [dq_way, np.zeros((hold, N_JOINTS))]
    q_cmd = goal
cmd_q = np.concatenate(plan_q)[:CYCLES]
cmd_dq = np.concatenate(plan_dq)[:CYCLES]
cmd_tau = np.array([gravity_torque_nm(q) for q in cmd_q])
moving = np.any(cmd_dq != 0, axis=1).mean()

# Start half a frame off the 20 ms grid, as a real loop would not be aligned with the motors.
clock = ManualClock()
sim = SimArm(clock=clock)
clock.advance(CONTROL_PERIOD_S / 2)
sim.enable(gravity_torque_nm(np.zeros(N_JOINTS)))
fields = {name: np.empty((CYCLES, N_JOINTS)) for name in ("q", "torque", "temp", "age")}
seq = np.empty((CYCLES, N_JOINTS), dtype=np.int64)
flags = np.empty((CYCLES, N_JOINTS), dtype=np.int64)
read_time = np.empty(CYCLES)
for k in range(CYCLES):
    clock.advance(CONTROL_PERIOD_S)
    state = sim.read_state()
    fields["q"][k], fields["torque"][k] = state.q_rad, state.torque_nm
    fields["temp"][k], fields["age"][k] = state.temp_c, state.age_s
    seq[k], flags[k], read_time[k] = state.seq, state.fault_flags, state.read_time_s
    sim.command_position(cmd_q[k], cmd_dq[k], cmd_tau[k])
send_time = read_time + 0.001


def save(name, q, torque, temp, age, read_t, send_t, c_q, c_dq, c_tau) -> None:
    """Write one dataset as the columns of the readings and commands tables."""
    np.savez(
        OUT / f"{name}.npz",
        cycle=np.arange(CYCLES),
        read_time_s=read_t,
        q=q,
        torque=torque,
        temp=temp,
        age=age,
        seq=seq,
        flags=flags,
        send_time_s=send_t,
        cmd_q=c_q,
        cmd_dq=c_dq,
        cmd_tau=c_tau,
    )


OUT.mkdir(parents=True, exist_ok=True)
save(
    "best",
    fields["q"],
    fields["torque"],
    fields["temp"],
    fields["age"],
    read_time,
    send_time,
    cmd_q,
    cmd_dq,
    cmd_tau,
)


# --- 2. Realistic: noise, then motorbridge's 16-bit decode in float32 -------------------
# The status frame carries each value as a 16-bit integer; decoding it in float32 and
# widening to float64 leaves few distinct values, which compress better than smooth floats.
def wire(values: np.ndarray, max_abs: np.ndarray | float) -> np.ndarray:
    """Encode to the status frame's u16 and decode as motorbridge does (float32)."""
    max32 = np.asarray(max_abs, dtype=np.float32)
    raw = np.clip(np.rint((values / max_abs + 1.0) * 0x7FFF), 0, 0xFFFF).astype(np.uint16)
    decoded = (raw.astype(np.float32) / np.float32(0x7FFF) - np.float32(1.0)) * max32
    return decoded.astype(np.float64)


# Assumed noise: 1 LSB on position, 0.05 N·m on torque, 0.05 °C on temperature (which also
# drifts from 25 to 45 °C over the hour), frame age uniform over one 20 ms period, 0.3 ms
# jitter on the host's read time.
lsb_q = PROTOCOL_Q_MAX_RAD / 0x7FFF
q_real = wire(fields["q"] + rng.normal(0, 1, fields["q"].shape) * lsb_q, PROTOCOL_Q_MAX_RAD)
tau_real = wire(fields["torque"] + rng.normal(0, 0.05, fields["torque"].shape), PROTOCOL_TAU_MAX_NM)
hours = np.arange(CYCLES)[:, None] / CYCLES
temp_true = 25.0 + 20.0 * hours + rng.normal(0, 0.05, (CYCLES, N_JOINTS))
temp_tenths = np.rint(temp_true * 10).astype(np.uint16).astype(np.float32)
temp_real = (temp_tenths * np.float32(0.1)).astype(np.float64)
age_real = rng.uniform(0.0005, 0.0205, (CYCLES, N_JOINTS))
read_real = read_time + rng.normal(0, 0.0003, CYCLES)
send_real = read_real + 0.001 + rng.uniform(0, 0.0005, CYCLES)
save(
    "realistic",
    q_real,
    tau_real,
    temp_real,
    age_real,
    read_real,
    send_real,
    cmd_q,
    cmd_dq,
    cmd_tau,
)


# --- 3. Random: every float column uniform -----------------------------------------------
def uniform_values(shape: tuple[int, ...] | int) -> np.ndarray:
    """Uniform random values in [-1, 1): incompressible floats."""
    return rng.uniform(-1, 1, shape)


per_joint = (CYCLES, N_JOINTS)
save(
    "random",
    uniform_values(per_joint),
    uniform_values(per_joint),
    uniform_values(per_joint),
    uniform_values(per_joint),
    uniform_values(CYCLES),
    uniform_values(CYCLES),
    uniform_values(per_joint),
    uniform_values(per_joint),
    uniform_values(per_joint),
)
print(
    f"{CYCLES} cycles per dataset; commanded motion {100 * moving:.0f}% of cycles; "
    f"realistic q step {lsb_q[0]:.3e} rad"
)
