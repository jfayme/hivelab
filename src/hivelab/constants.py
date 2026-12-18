"""Fixed station, hardware, and physical constants for the B601-RS workstation.

This module is the single source of truth for Bucket 2 of the project's three-bucket
constants rule (``AGENTS.md``):

- Bucket 1 (human-decided safety limits and bench measurements) lives exclusively in
  ``tests/known_answers/*.csv``.
- Bucket 2 (fixed station, hardware, and physical constants) lives exclusively here.
- Bucket 3 (pure mathematical identities and algorithm-local numerical guards) stays
  private inside the module that implements its formula.

This module imports only the Python standard library and NumPy so every other module in
``hivelab`` can import from it with zero circular dependencies. All units are SI.
"""

import math

import numpy as np

# Number of revolute joints on the Seeed reBot B601-RS arm (joints 1-6; the 1-motor
# gripper is excluded from M1; AGENTS.md).
N_JOINTS = 6

# URDF joint names in kinematic chain order from base to wrist, and the URDF tool frame
# (Seeed-Projects/reBot-DevArm, ReBot_Arm_RS.urdf at commit 7faab15; SOURCE.md).
JOINT_NAMES: tuple[str, ...] = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
TCP_FRAME = "gripper_end"

# Pinocchio's default gravitational acceleration (Model.gravity981), in m/s^2.
# tests/known_answers/robot_gravity.csv was computed with 9.81 m/s^2; using standard
# gravity (9.80665) shifts the zero-pose joint 3 torque to 6.978 N*m, outside its
# 0.001 N*m known-answer tolerance.
GRAVITY_M_S2 = 9.81

# 50 Hz MIT streaming control period, in s (ADR-0006 design constant, decided 2026-12-14).
CONTROL_PERIOD_S = 0.02

# Commit period of the run log's writer thread, in s: it commits the queued rows once per
# period, so a crash or a power cut loses at most about this much of the log (sub-plan 05b,
# D11 Option A, approved 2026-12-17 as R7; sub-plan 08a, D2).
RUNLOG_COMMIT_PERIOD_S = 1.0

# Growth of the run log while the arm is streaming, in bytes per s: 85 MB per hour (one
# reading and one command per 50 Hz cycle; SQLite stores each number in 8 bytes). Measured
# 84.5 MB per hour in notebooks/runlog-format-2026-12-17/README.md (Option A) and used in
# the free-disk check approved as sub-plan 08a R5 (5 GB + 85 MB per planned hour; 08b D11).
RUNLOG_BYTES_PER_S = 85e6 / 3600

# First joint (1-based joint number: joint3..joint6, so 0-based index FLOOR_FIRST_JOINT - 1)
# checked against arm_clearance_joint_z_min_m. Joint 1 turns about the vertical z axis, so
# the origins of joints 1 and 2 have fixed height on the base (ReBot_Arm_RS.urdf; 2026-12-14
# limits analysis).
FLOOR_FIRST_JOINT = 3

# RobStride wire-encoding bounds from motorbridge 0.6.1 (refs/code/motorbridge@7aabc98,
# motor_vendors/robstride/src/motor.rs): RS06 on joints 1-3, RS00 on joints 4-6. These
# are CAN-packet encoding ceilings, not safety limits (which live in robot_limits.csv);
# motorbridge clamps silently beyond them, so every backend refuses out-of-range values
# before they can reach the wire.
PROTOCOL_Q_MAX_RAD = np.full(N_JOINTS, 4.0 * math.pi, dtype=np.float64)
PROTOCOL_DQ_MAX_RAD_S = np.array([50.0, 50.0, 50.0, 33.0, 33.0, 33.0], dtype=np.float64)
PROTOCOL_TAU_MAX_NM = np.array([36.0, 36.0, 36.0, 14.0, 14.0, 14.0], dtype=np.float64)
for _protocol_bound in (PROTOCOL_Q_MAX_RAD, PROTOCOL_DQ_MAX_RAD_S, PROTOCOL_TAU_MAX_NM):
    _protocol_bound.flags.writeable = False
