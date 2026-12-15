# Limits check, 2026-12-14

Exploration scripts behind the numbers in `docs/plans/foundation.md` section 6 (joint-2 gravity cap, M1 park rule, keep-out on the tool only, joint floor, tool-speed timing). Written by Claude and run on 2026-12-14. They are kept here so those numbers can be reproduced. Nothing imports them. Step 1 of `foundation.md` re-does the model part properly in `src/` with Pinocchio and tests.

## Inputs (not in git)

- URDF: `Rebot_Arm_description/RS/` `ReBot_Arm_RS.urdf` from https://github.com/Seeed-Projects/reBot-DevArm at commit `7faab15`. sha256 `537a2f5a4ba71eeefe49f09fb9f56379f63635f44835147a4e44da3cac944425`, byte-identical to `reBotArm_control_py@f49e6b6` (masses re-measured 2026-11-23).
- Meshes: the collision STLs from the same commit, in `data/robot_model/rebot_b601_rs/meshes/` (see `data/README.md`).

## Run

From this folder, in the `hivelab` environment (numpy only):

```
python check_limits.py <urdf> <mesh_dir>               # zero-pose checks, random poses, sag, body clearance, tool speed
python analysis2.py <urdf> <mesh_dir> limits_data.json # data for the Lavish explainer
python payload.py <urdf>                               # payload capacity per joint at the worst pose
python caps500.py <urdf>                               # caps for a 0.5 kg design payload
python park_path.py <urdf> <mesh_dir>                  # direct joint paths to the park pose
```

The model, the limits and the checks live in `arm_model.py`; the five scripts import it, so keep the files together. Restructured on 2026-12-15 from the scripts run on 2026-12-14 (which shared code through `exec`), so the repo's lint passes; the outputs were re-run and are identical.

## What each number comes from

| Number in `foundation.md` | Script | Seed |
|---|---|---|
| Zero-pose gravity torques J2 1.023, J3 6.981, J4 1.877 N·m reproduced | `check_limits.py` | none |
| 7,450 of 40,000 random poses pass every check; J2 needs up to 14.21 N·m (refined by local search); 3.2% of poses above 12 N·m, 6.3% above 11 N·m | `analysis2.py` | 7 |
| Lowest arm-body point 0.017 m over 1,500 passing poses; tool speed above 0.25 m/s in 99% of 600 poses with every joint at 0.35 rad/s; highest reachable tool z ≥ 0.70 m at every radius | `analysis2.py` | 7 |
| Worst holding torque per joint (J3 7.29, J4 1.91, J5 0.60, J6 0.04 N·m); unmodelled payload about 0.14 kg for 0.01 rad sag | `payload.py` | 7 |
| 0.5 kg design payload: J2 16.8 N·m worst, others covered by current caps | `caps500.py` | 7, then 11 |
| 855 of 1,000 direct park paths pass the gate; closest approach to the table 0.011 m over 300 paths | `park_path.py` | 7 |

## Assumptions and limits

- **Not Pinocchio.** Forward kinematics and gravity torque are a separate numpy implementation read from the URDF, checked only against Seeed's zero-pose torques.
- **Gravity** g = 9.81 m/s², as Pinocchio's default (`Model.gravity981`).
- **Limits are hard-coded**, as of 2026-12-14, before the joint-2 cap decision. For example, `FF_CAP` is 12 N·m on J2 (now 16 in `robot_limits.csv`). Results that use the cap are reported against both values.
- **Worst cases come from random sampling**, plus a small local search, so the true maxima may be a few % higher.
- **No payload** except in `payload.py` and `caps500.py`, where the load is a point mass at `gripper_end`.
- **Heights** are from the bottom face of `base_link`, so the table is at z = 0 only if the base sits directly on it.
- **Not checked:** self-collision, and the gripper fingers' opening.
