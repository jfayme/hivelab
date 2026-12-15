"""Check whether direct joint-space moves from passing poses to the park pose stay in the limits.

Usage: python park_path.py <urdf> <mesh_dir>
Min-jerk timing only rescales time along the straight line in joint space, so checking the line
is enough. The park pose is all joints at 0 rad.
"""

import sys

import numpy as np
from arm_model import (
    BOX_M,
    JOINT_FLOOR_M,
    KEEPOUT_M,
    Q_MAX_RAD,
    Q_MIN_RAD,
    REACH_M,
    ArmModel,
    passes,
)

arm = ArmModel(sys.argv[1])
collision_points = arm.collision_points_m(sys.argv[2])

rng = np.random.default_rng(7)
starts = []
while len(starts) < 1000:
    q = rng.uniform(Q_MIN_RAD, Q_MAX_RAD)
    if passes(arm, q):
        starts.append(q)
starts = np.array(starts)
s_grid = np.linspace(0, 1, 41)


def first_breach(q_rad):
    """Return which decided check a failing pose breaks first."""
    joint_origins, tool = arm.joint_points_m(q_rad)
    radius = np.hypot(tool[0], tool[1])
    if not BOX_M["z"][0] <= tool[2] <= BOX_M["z"][1]:
        return "tool box z"
    in_x = BOX_M["x"][0] <= tool[0] <= BOX_M["x"][1]
    in_y = BOX_M["y"][0] <= tool[1] <= BOX_M["y"][1]
    if not (in_x and in_y):
        return "tool box x/y"
    if not KEEPOUT_M <= radius <= REACH_M:
        return "keep-out or reach"
    if joint_origins[2:, 2].min() < JOINT_FLOOR_M:
        return "joint floor"
    return "unknown"


# 1. Gate checks along each path (tool box, reach, keep-out, joint floor), at 41 points.
breaches = {"tool box z": 0, "tool box x/y": 0, "keep-out or reach": 0, "joint floor": 0}
n_fail = 0
for q0 in starts:
    for s in s_grid:
        q = (1 - s) * q0
        if not passes(arm, q):
            n_fail += 1
            breaches[first_breach(q)] += 1
            break
print(
    f"paths leaving the gate's limits somewhere: {n_fail} of {len(starts)}  "
    f"(first breach: {breaches})"
)

# 2. Table contact along the path, from the collision meshes (first 300 paths, 21 points each).
lowest = np.array(
    [
        min(arm.lowest_body_point_m((1 - s) * q0, collision_points) for s in s_grid[::2])
        for q0 in starts[:300]
    ]
)
print(
    f"lowest arm point along 300 park paths: min {lowest.min():.3f} m, "
    f"below 0 (table) in {np.sum(lowest < 0)}, below 0.02 m in {np.sum(lowest < 0.02)}"
)
