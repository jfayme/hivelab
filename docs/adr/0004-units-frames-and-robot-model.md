# ADR-0004: Units, frames, and robot model

**Status:** Accepted (2026-12-15)

## Context

Seeed's software mixes degrees and radians: `motorbridge` operates in radians, while the LeRobot plugin operates in degrees and flips the signs of joints 3-5 in its action space. Three URDF copies exist across Seeed's repositories (`reBot-DevArm`, `reBotArm_control_py`, and `00-arm-rs_asm-v3.urdf` in the LeRobot plugin). All three share identical joint origins and axes, differing only in gripper joints and inertials. `reBot-DevArm`'s `ReBot_Arm_RS.urdf` (commit `7faab15`, CERN-OHL-W-2.0, byte-identical to Seeed's SDK copy) contains masses re-measured on a real RS arm on 2026-11-23 (6.55 kg total), and its zero-pose gravity torques (J2 1.023, J3 6.981, J4 1.877 N·m) were independently reproduced on 2026-12-14.

## Options considered

- **SI inside, `T_a_b` transforms, DevArm URDF at `7faab15`, meshes in `data/`:** One unambiguous internal unit system and a verified, licensed URDF with measured masses.
- **Degrees inside:** Rejected — mixing degrees and radians across internal code is error-prone.
- **LeRobot's bundled URDF copy:** Rejected in favour of DevArm's URDF with re-measured masses and explicit CERN-OHL-W-2.0 licence.

## Decision

We use **SI units throughout all internal code** (rad, rad/s, m, m/s, s, N·m, kg; chemistry uses µL, mol/L, °C), with units encoded in variable names and degrees converted in one place at the edges only (WP2 LeRobot adapter and human-facing output). Homogeneous transforms follow **`T_a_b`** (4×4 metres, pose of frame `b` in frame `a`), with URDF `base_link` as the base frame and `gripper_end` as the tool frame. We vendor `ReBot_Arm_RS.urdf` from `Seeed-Projects/reBot-DevArm` at commit **`7faab15`** in `src/hivelab/assets/` alongside `SOURCE.md` (URL, commit, SHA-256) and the CERN-OHL-W-2.0 licence text, and keep mesh files in `data/` (not in git).

## Consequences

- Prevents unit and frame mismatches across kinematics, gravity torque calculations, trajectory planning, and safety checks.
- Pinocchio loads the URDF without meshes for fast, headless offline calculations; visual meshes stay outside git in `data/`.
- Trade-off: degree conversion is required at the WP2 LeRobot boundary and in human-facing CLI formatting.
