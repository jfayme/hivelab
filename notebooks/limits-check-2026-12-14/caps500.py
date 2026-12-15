"""Feed-forward caps that cover a design payload at every passing pose, with a model margin.

Usage: python caps500.py <urdf>
Samples like payload.py, then refines each joint's worst pose with a local search.
"""

import sys

import numpy as np
from arm_model import KP_NM_RAD, Q_MAX_RAD, Q_MIN_RAD, ArmModel, passes

LOAD_KG, MARGIN = 0.5, 1.1

arm = ArmModel(sys.argv[1])


def need_nm(q_rad, i):
    """Return |arm + payload| gravity torque on joint i at pose q_rad, N*m."""
    return abs(arm.gravity_torque_nm(q_rad)[i] + LOAD_KG * arm.payload_lever_nm_kg(q_rad)[i])


# Same sampling as payload.py.
rng = np.random.default_rng(7)
poses = []
for _ in range(40000):
    q = rng.uniform(Q_MIN_RAD, Q_MAX_RAD)
    if passes(arm, q):
        poses.append(q)
poses = np.array(poses)
tau = np.array([arm.gravity_torque_nm(q) for q in poses])
lever = np.array([arm.payload_lever_nm_kg(q) for q in poses])
print(f"{len(poses)} passing poses; max |lever| per joint (N*m/kg):", np.abs(lever).max(0).round(2))

# Worst sampled pose per joint, then a local random search that stays inside the passing set.
rng_search = np.random.default_rng(11)
total = np.abs(tau + LOAD_KG * lever)
for i in range(6):
    best_q = poses[total[:, i].argmax()]
    best = need_nm(best_q, i)
    for step in (0.05, 0.02, 0.005):
        for _ in range(300):
            q = np.clip(best_q + rng_search.normal(0, step, 6), Q_MIN_RAD, Q_MAX_RAD)
            if passes(arm, q) and need_nm(q, i) > best:
                best_q, best = q, need_nm(q, i)
    arm_only = abs(arm.gravity_torque_nm(best_q)[i])
    print(
        f"joint{i + 1}: worst arm+{LOAD_KG} kg = {best:.2f} N*m "
        f"(sampled {total[:, i].max():.2f}; arm alone there {arm_only:.2f}); "
        f"cap x{MARGIN} = {MARGIN * best:.2f}; tool at {arm.joint_points_m(best_q)[1].round(3)}"
    )
sag_rad = LOAD_KG * np.abs(lever).max(0) / KP_NM_RAD
print("unmodelled 0.5 kg sag at worst lever, rad:", sag_rad.round(4))
