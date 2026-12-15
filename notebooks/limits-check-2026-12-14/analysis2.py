"""Data for the limits-check explainer: J2 torque, lift height, tool speed, body clearance.

Usage: python analysis2.py <urdf> <mesh_dir> <out_json>
"""

import json
import sys

import numpy as np
from arm_model import JOINT_FLOOR_M, Q_MAX_RAD, Q_MIN_RAD, ArmModel, passes

arm = ArmModel(sys.argv[1])
mesh_dir, out_path = sys.argv[2], sys.argv[3]
rng = np.random.default_rng(7)

# Sample poses inside the joint ranges; keep those passing the decided checks.
passing = []
for _ in range(40000):
    q = rng.uniform(Q_MIN_RAD, Q_MAX_RAD)
    if passes(arm, q):
        passing.append(q)
passing = np.array(passing)
tau = np.array([arm.gravity_torque_nm(q) for q in passing])
radius = np.array([np.hypot(*arm.joint_points_m(q)[1][:2]) for q in passing])
print(f"passing poses: {len(passing)} of 40000; max |tau2| {np.abs(tau[:, 1]).max():.2f} N*m")

# Refine the worst J2 case by a local random search from the 20 worst samples, inside the checks.
best_q, best_tau = None, 0.0
for q0 in passing[np.argsort(-np.abs(tau[:, 1]))[:20]]:
    q, t = q0.copy(), abs(arm.gravity_torque_nm(q0)[1])
    step = 0.05
    for _ in range(400):
        candidate = np.clip(q + rng.normal(0, step, 6), Q_MIN_RAD, Q_MAX_RAD)
        if passes(arm, candidate):
            t_candidate = abs(arm.gravity_torque_nm(candidate)[1])
            if t_candidate > t:
                q, t = candidate, t_candidate
        step *= 0.995
    if t > best_tau:
        best_q, best_tau = q, t
worst_tool = arm.joint_points_m(best_q)[1]
print(f"refined worst |tau2| {best_tau:.2f} N*m at q {best_q.round(3)}, tcp {worst_tool.round(3)}")

# J2 torque against tool radius: upper envelope per 2 cm bin, and where the caps bind.
bins = np.arange(0.16, 0.54, 0.02)
envelope = []
for lo in bins:
    in_bin = (radius >= lo) & (radius < lo + 0.02)
    envelope.append(float(np.abs(tau[in_bin, 1]).max()) if in_bin.any() else None)
print(
    "J2 torque envelope by tool radius:",
    [
        (round(b, 2), None if e is None else round(e, 1))
        for b, e in zip(bins, envelope, strict=True)
    ],
)
over12 = np.abs(tau[:, 1]) > 12
print(
    f"cap 12 binds in {over12.sum()} of {len(passing)} ({over12.mean():.1%}); "
    f"smallest radius where it binds: {radius[over12].min():.3f} m"
)
over11 = np.abs(tau[:, 1]) > 11
print(
    f"above RS06 rated 11 N*m in {over11.mean():.1%}; smallest radius {radius[over11].min():.3f} m"
)

# Highest tool point reachable per radius (any orientation), with the J3-J6 floor respected.
z_max = {}
for _ in range(60000):
    q = rng.uniform(Q_MIN_RAD, Q_MAX_RAD)
    joint_origins, tool = arm.joint_points_m(q)
    if joint_origins[2:, 2].min() < JOINT_FLOOR_M:
        continue
    r = np.hypot(tool[0], tool[1])
    b = round(float(np.floor(r / 0.02) * 0.02), 2)
    z_max[b] = max(z_max.get(b, -1), float(tool[2]))
z_env = sorted((b, z) for b, z in z_max.items() if 0.14 <= b <= 0.54)
print("highest tool z by radius:", [(b, round(z, 3)) for b, z in z_env])

# Tool speed when every joint runs at its cap (exact maximum over sign patterns), 600 poses.
speeds = np.array([arm.tool_speed_max_m_s(q) for q in passing[:600]])

# Lowest arm-body point over 1,500 passing poses (collision meshes).
collision_points = arm.collision_points_m(mesh_dir)
body = np.array([arm.lowest_body_point_m(q, collision_points) for q in passing[:1500]])
print(
    f"body min z over 1500: min {body.min():.3f}, p1 {np.percentile(body, 1):.3f}, "
    f"below 0.02 in {np.sum(body < 0.02)}"
)

zero_joints, zero_tool = arm.joint_points_m(np.zeros(6))
results = {
    "n_passing": int(len(passing)),
    "tau2_radius": [
        [round(float(r), 4), round(float(abs(t)), 3)]
        for r, t in zip(radius[:2500], tau[:2500, 1], strict=True)
    ],
    "tau2_worst": round(best_tau, 2),
    "tau2_worst_tcp": worst_tool.round(3).tolist(),
    "tau_max_abs": np.abs(tau).max(0).round(2).tolist(),
    "frac_over12": float(over12.mean()),
    "min_radius_over12": float(radius[over12].min()),
    "frac_over11": float(over11.mean()),
    "z_env": z_env,
    "speeds": speeds.round(3).tolist(),
    "body_min": body.round(4).tolist(),
    "zero_joint_xyz": zero_joints.round(3).tolist(),
    "zero_tcp": zero_tool.round(3).tolist(),
    "zero_tau": arm.gravity_torque_nm(np.zeros(6)).round(3).tolist(),
}
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(results, f)
print("written", out_path)
