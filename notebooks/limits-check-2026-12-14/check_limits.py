"""Cross-check the decided robot limits against the URDF geometry, masses and collision meshes.

Usage: python check_limits.py <urdf> <mesh_dir>
"""

import sys

import numpy as np
from arm_model import (
    FF_CAP_NM,
    JOINT_NAMES,
    KP_NM_RAD,
    Q_MAX_RAD,
    Q_MIN_RAD,
    ArmModel,
    passes,
)

arm = ArmModel(sys.argv[1])
collision_points = arm.collision_points_m(sys.argv[2])
print(f"total mass {arm.total_mass_kg:.4f} kg")

# 1. Zero pose: joint positions, and the gravity torques Seeed publishes.
joint_origins, tool = arm.joint_points_m(np.zeros(6))
print("zero pose joint origins (x, y, z) m:")
for name, p in zip(JOINT_NAMES, joint_origins, strict=True):
    print(f"  {name}: {p.round(3)}  radius {np.hypot(p[0], p[1]):.3f}")
print(f"  tcp: {tool.round(3)}  radius {np.hypot(tool[0], tool[1]):.3f}")
print(
    "zero pose gravity torque (N*m):",
    arm.gravity_torque_nm(np.zeros(6)).round(3),
    " DigitalTwin README: J2 1.023, J3 6.981, J4 1.877",
)

# 2. Random poses within the joint ranges that pass the decided checks.
rng = np.random.default_rng(0)
n_try, ok = 6000, []
for _ in range(n_try):
    q = rng.uniform(Q_MIN_RAD, Q_MAX_RAD)
    if passes(arm, q):
        ok.append(q)
ok = np.array(ok)
print(f"\nrandom poses passing the decided checks: {len(ok)} of {n_try}")

# Gravity torque against the feed-forward caps, and the sag the position term would need.
tau = np.array([arm.gravity_torque_nm(q) for q in ok])
print(
    "max |gravity torque| over passing poses (N*m):",
    np.abs(tau).max(0).round(2),
    " cap:",
    FF_CAP_NM,
)
over = (np.abs(tau) > FF_CAP_NM).any(1)
print(f"poses where the feed-forward cap would bind: {over.sum()} of {len(ok)}")
sag_rad = np.clip(np.abs(tau) - FF_CAP_NM, 0, None) / KP_NM_RAD
print("worst residual sag if the cap binds, (|tau| - cap)/kp, rad:", sag_rad.max(0).round(4))

# Lowest point of the arm's body, from the collision meshes.
body_min = np.array([arm.lowest_body_point_m(q, collision_points) for q in ok])
print(
    f"lowest arm-body point (collision meshes) over passing poses: min {body_min.min():.3f} m, "
    f"below 0 (table) in {np.sum(body_min < 0)} of {len(ok)}, "
    f"below 0.02 m in {np.sum(body_min < 0.02)}"
)

# 3. Tool speed if every joint moves at the cap: exact maximum over the 64 sign patterns.
speeds = np.array([arm.tool_speed_max_m_s(q) for q in ok[:400]])
print(
    f"tool speed with all joints at 0.35 rad/s (400 poses): median {np.median(speeds):.2f}, "
    f"max {speeds.max():.2f} m/s; above 0.25 in {np.mean(speeds > 0.25):.0%}"
)
