"""Payload the arm can hold at its worst pose, per joint, for several torque budgets.

Usage: python payload.py <urdf>
The payload is a point mass at gripper_end (assumption: the vial centre is at the tool point).
"""

import sys

import numpy as np
from arm_model import KP_NM_RAD, Q_MAX_RAD, Q_MIN_RAD, ArmModel, passes


def max_payload_kg(tau_nm, lever_nm_kg, budget_nm):
    """Return the largest payload keeping |tau + m * lever| <= budget per joint (inf: no lever)."""
    m = np.full(6, np.inf)
    for i in range(6):
        if abs(lever_nm_kg[i]) < 1e-9:
            continue
        if lever_nm_kg[i] > 0:
            bound = budget_nm[i] - tau_nm[i]
        else:
            bound = -budget_nm[i] - tau_nm[i]
        m[i] = max(bound / lever_nm_kg[i], 0.0)
    return m


arm = ArmModel(sys.argv[1])

# Same sampling as the explainer: uniform in the joint ranges, keep poses passing every check.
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

budgets_nm = {
    "cap now 12/12/12/4/4/4": np.array([12, 12, 12, 4, 4, 4.0]),
    "J2 16, rest as now": np.array([12, 16, 12, 4, 4, 4.0]),
    "all 25": np.full(6, 25.0),
    "rated 11/11/11/5/5/5": np.array([11, 11, 11, 5, 5, 5.0]),
    "peak 36/36/36/14/14/14": np.array([36, 36, 36, 14, 14, 14.0]),
}
for label, budget in budgets_nm.items():
    m = np.array([max_payload_kg(t, lv, budget) for t, lv in zip(tau, lever, strict=True)])
    worst = m.min(0)
    shown = np.where(np.isinf(worst), np.nan, worst).round(2)
    print(
        f"{label:26s} worst-pose payload per joint (kg):",
        shown,
        f" -> arm limit {np.nanmin(worst):.2f} kg (joint {np.nanargmin(worst) + 1})",
    )

# Unmodelled payload: the position term alone holds it, so sag = m * lever / kp must stay
# under the 0.01 rad settle tolerance.
# J1 and J6 carry no torque from a load at the tool (lever 0 up to rounding): no limit there.
lever_max = np.abs(lever).max(0)
has_lever = lever_max > 1e-9
m_sag = np.full(6, np.inf)
m_sag[has_lever] = 0.01 * KP_NM_RAD[has_lever] / lever_max[has_lever]
print("unmodelled payload for 0.01 rad sag at worst pose (kg; inf = no lever):", m_sag.round(3))
