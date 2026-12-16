# Step 02: Robot model

- **Master plan:** `../foundation.md` (Inc 2)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 60-90 min (build about 60 min, tests about 30 min)

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file, `./progress.md`, `../foundation.md` section 3 (one kinematic model; gravity model) and Inc 2, `tests/known_answers/robot_gravity.csv`, `tests/known_answers/robot_geometry.csv`, `data/README.md` (notes), `refs/code/reBot-DevArm/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf`.
- **Prompts, in order** (you paste each to the named model):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/02-robot-model.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/02-robot-model.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/02-robot-model.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 02 of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Give the code one trusted kinematic and gravity model of the arm (tool pose, joint origins and gravity torques for any six joint angles), which the limits loader, the safety gate (Inc 5) and the gravity feed-forward (Inc 8a) all use.

## 2. Known Answers Needed
- Builds on: Inc 1 (`0dff0d7`): `pinocchio` 3.9.0 imports in `D:\Conda\envs\hivelab` with Smart App Control off; `src/hivelab/` holds only `__init__.py`.
- `tests/known_answers/robot_gravity.csv`: zero-pose gravity torques J2 1.023, J3 6.981, J4 1.877 N·m, tolerance 0.001 (Yang-Ci/ReBot_Arm_DigitalTwin_RS@f1b95a6). Pinocchio on the copied URDF gives 1.0229, 6.9806 and 1.8773 with g = 9.81 m/s² (Claude, scratch check, 2026-12-16), so the test can pass; with 9.80665, J3 gives 6.9782 and would fail.
- `tests/known_answers/robot_geometry.csv`: **no tool-point (TCP) rows yet.** The FK known-answer test reads them when they exist and is skipped until then, with the reason in the pytest output. **Your decision before approval: TCP rows now, or at Gate 3?** Without them, FK has no independent check until Gate 3.
  - (a) **Now** (recommended, at least the zero pose): add rows in the template's format (input `pose_A q=[0,0,0,0,0,0]` in rad; quantities `tcp_x`, `tcp_y`, `tcp_z` in m), hand-calculated from the URDF chain or measured on the arm with a ruler (±5 mm is enough), with tolerance and source. Even one pose catches a wrong frame or a wrong joint sign.
  - (b) **At Gate 3**, as `foundation.md` section 6 plans: measured on the arm; the test stays skipped until then.
- Source file: `ReBot_Arm_RS.urdf` from Seeed-Projects/reBot-DevArm at `7faab1530837914ad58af5a159111f7781a6a2c5`, path `Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf`, sha256 `537a2f5a4ba71eeefe49f09fb9f56379f63635f44835147a4e44da3cac944425`, licence CERN-OHL-W-2.0 (repo root `LICENSE`).

## 3. Design Decisions and Scope

Files:
- `src/hivelab/assets/rebot_b601_rs/ReBot_Arm_RS.urdf`: byte-identical copy (no edits, so the sha256 matches upstream). Meshes stay in `data/` (`data/README.md`).
- `src/hivelab/assets/rebot_b601_rs/LICENSE`: verbatim copy of reBot-DevArm's `LICENSE` (CERN-OHL-W-2.0). Not counted in the line budget.
- `src/hivelab/assets/rebot_b601_rs/SOURCE.md`: URL, commit, upstream path, sha256, licence, date copied, and "unmodified".
- `src/hivelab/robot/__init__.py` (empty) and `src/hivelab/robot/model.py` (about 90 lines).
- `pyproject.toml`: `[tool.setuptools.package-data] hivelab = ["assets/**/*"]`, so a non-editable install ships the URDF.

Public interface of `hivelab.robot.model` (SI units, base frame = URDF `base_link`):
```python
JOINT_NAMES: tuple[str, ...] = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
TCP_FRAME: str = "gripper_end"
GRAVITY_M_S2: float = 9.81  # Pinocchio's default Model.gravity981; the known-answer torques use it
URDF_PATH: pathlib.Path      # the copied URDF, found through importlib.resources

def fk_tcp(q_rad: np.ndarray) -> np.ndarray:            # (6,) rad -> (4, 4) T_base_tcp, metres
def joint_origins_m(q_rad: np.ndarray) -> np.ndarray:   # (6,) rad -> (6, 3) origins of joints 1-6 in base_link, m
def gravity_torque_nm(q_rad: np.ndarray) -> np.ndarray: # (6,) rad -> (6,) N·m, Pinocchio g(q): torque each motor applies to hold the arm
```

Decisions:
- **Six joints by locking the fingers** (`pinocchio.buildReducedModel`, finger joints fixed at 0 m) rather than padding an 8-value configuration at every call (as `rebot-phone-teleop@7ffc65c` `kinematics.py` does). The functions then take and return six values with no index mapping. Locking keeps the fingers' mass in the model (total 6.5503 kg either way), and the finger opening changes no gravity torque, because the two fingers move symmetrically (scratch check: identical g(q) at 0 and 0.05 m, at the zero pose and at a bent pose). No separate mass test or public mass helper: the gravity known-answer test already catches lost finger mass, because without it the zero-pose torques shift by 0.23 (J2), 0.49 (J3) and 0.24 N·m (J4), hundreds of times the 0.001 tolerance (scratch check, 2026-12-16).
- **Gravity set explicitly** to `[0, 0, -GRAVITY_M_S2]` on the model, even though Pinocchio's default is the same, so a change of library default cannot shift the torques silently.
- **Model built once, lazily** (`functools.cache` on a private loader), with a fresh `pinocchio.Data` per call. Building per call would re-parse the URDF; one shared `Data` would break if the gate later runs in another thread. A new `Data` costs microseconds; at 50 Hz it is negligible.
- **Fail loudly on the model:** the loader raises if `gripper_end` or any of `joint1`-`joint6` is missing. Pinocchio does not do this itself: `getFrameId` on a missing name returns an out-of-range index without an error (scratch check). It also raises if the reduced model does not have exactly 6 joints.
- **Input check, not limit check:** each function raises `ValueError` unless `q_rad` has shape (6,) and every value is finite. Joint ranges are the safety gate's job (Inc 5), so the model computes for any finite angle.
- **NumPy out, not Pinocchio types:** `fk_tcp` returns a plain (4, 4) array, so the rest of the code never imports Pinocchio. Returned arrays are new copies.

## 4. Steps (10-25 min Each)
1. **Copy the asset** (Claude): URDF, `LICENSE`, `SOURCE.md`; confirm the copy's sha256 equals the one above; add the package-data line.
2. **Write `model.py`** (Claude): constants, the cached loader with the existence checks, the input check, the three functions, NumPy-style docstrings with units.
3. **Tests** (Gemini), in `tests/test_robot_model.py`; expected values only from `tests/known_answers/`:
   - `gravity_torque_nm(zeros(6))` matches every row of `robot_gravity.csv` within its tolerance; the test docstring names `GRAVITY_M_S2` = 9.81 and its source.
   - Vertical axis, zero torque: J1's torque is 0 within 1e-9 N·m for random q (hypothesis; joint 1 has `rpy="0 0 0"`, so its axis is exactly vertical). J5's is 0 within 1e-4 N·m at the zero pose: the URDF writes −π/2 as `-1.5708` on joints 2 and 5, which tilts J5's axis by about 7e-6 rad and leaves a real 4.3e-6 N·m.
   - Gravity does not depend on joint 1: changing only q1 leaves all six torques unchanged.
   - FK rotation is a rotation: for random q, `R.T @ R` is the identity, `det(R)` is +1, and the last row is `[0, 0, 0, 1]`.
   - Joint 1 turns the tool about the base z axis: changing only q1 keeps the tool's height and its horizontal distance from the base axis.
   - Rigid tool: the distance from joint 6's origin to the tool point is the same for random q.
   - `joint_origins_m` returns (6, 3), finite; row `origins[k-1]` is joint k (0-indexed rows, joint 1 first).
   - Joint order, every row: for random q, changing only q_k (k = 1..6) leaves the origins of joints 1..k unchanged (within 1e-12 m) and moves each origin of joints k+1..6 by more than 1e-6 m (none after q6). A shifted row (for example the base included as row 0) or a scrambled order breaks this pattern.
   - Rigid links: for random q, the distance between consecutive origins `origins[i+1] - origins[i]` (i = 0..4) is the same as at the zero pose, and greater than 0.
   - The copied URDF's sha256 equals the one in `SOURCE.md`.
   - Bad input raises `ValueError` in all three functions: shape (5,), (6, 1), NaN, inf.
   - FK known answers: for each TCP row in `robot_geometry.csv` (input `pose_X q=[q1,...,q6]` in rad; quantities `tcp_x`, `tcp_y`, `tcp_z` in m), `fk_tcp` matches within the row's tolerance. With no TCP rows, `pytest.skip("robot_geometry.csv has no TCP rows yet (added at Gate 3)")`.

**How we prove it works:** `pytest tests/test_robot_model.py -q` (all pass; at most the FK known-answer test skipped, with its reason shown), then `pytest -q -m "not slow and not hardware"`, `ruff check .`, `ruff format --check .`, and pre-commit on the staged files.

## 5. Science-Critical
Yes. Gravity feed-forward torques go to the motors (Inc 8a) and are checked against `gravity_ff_max`; the tool pose and joint origins feed the workspace box, reach, keep-out and moving-joint floor checks (Inc 5). A wrong frame, sign or constant here would pass every later check while being wrong. Branch `sci-foundation`.

**Pre-check** (2026-12-16, Gemini, `sci-review` sub-plan mode):

| Severity | Section | Issue | Why it matters | Suggested fix |
|---|---|---|---|---|
| MAJOR | §4 (Tests) | `joint_origins_m` is tested only for shape `(6, 3)`, finiteness, and joint 6 (`row 6`); rows 0–4 (joints 1–5) have no correctness or ordering test. | `joint_origins_m` feeds Inc 5's moving-joint floor check on joints 3–6. An off-by-one error (e.g. including `universe` as row 0) or scrambled joint order in rows 0–4 could pass all listed tests while checking the wrong links against the table. | Add rigid-body invariants covering every row: `joint_origins_m(q)[0]` (joint 1) stays constant for random `q`, and each consecutive inter-joint distance `\|\|o_{i+1} - o_i\|\|` (`i = 0..4`) stays constant and > 0 for random `q`. Clarify "row 6" as 0-indexed `origins[5]`. |
| MINOR | §4 (Tests) | J5's zero-pose zero-torque test gives no tolerance next to J1's `1e-9 N·m`. | `ReBot_Arm_RS.urdf` stores `rpy="-1.5708 0 0"` (4 decimals, not `-π/2`) on both `joint2` and `joint5`, leaving a `7.35e-6 rad` tilt from exact vertical at `q = 0` and a real non-zero J5 torque of ~5e-6 N·m. Reusing J1's `1e-9 N·m` tolerance will fail a correct model and trigger a `BLOCKED` bounce in Mode 4. | State J5's zero-pose tolerance explicitly (e.g. `1e-4 N·m`, citing the URDF's 4-decimal `-1.5708` rounding); keep `1e-9 N·m` for J1 (`rpy="0 0 0"`). |
| MINOR | §3 & §4 | §4 tests that the reduced model's total mass equals the full URDF's, but §3 keeps the cached model loader private and unnamed in the public interface. | Forces the tester (other model) to guess or couple to an undocumented private helper name. | Expose a small read-only helper/constant (e.g. `total_mass_kg() -> float`) in §3, or name the test-accessible helper explicitly. |
| MINOR | §6 (Risks) | Line 82 says "Closed by the TCP rows (section 7)". | Stale cross-reference: TCP rows are in §2; §7 is `Questions for Claude`. | Change `(section 7)` to `(section 2)`. |

**Verdict: FIX FIRST** — Verified against `robot_gravity.csv`, `robot_geometry.csv`, `foundation_robot_geometry_TEMPLATE.csv`, and `ReBot_Arm_RS.urdf` (SHA-256 `537a2f5a...` and total mass `6.5503 kg` match; no invented values, units and fail-closed checks are clean, URDF limits are not used, scope fits one session). Fix the 1 MAJOR and 3 MINOR items above before human approval.

**Claude's response** (2026-12-16; each claim checked on the URDF with Pinocchio first):
- MAJOR, joint origins: applied, with a stronger check than suggested. A new §4 test covers every row: changing only q_k leaves joints 1..k fixed and moves joints k+1..6. Scratch check: exactly that pattern for all six joints. It catches a shifted row or a scrambled order, which a constant-distance test alone would miss for a shifted row. The suggested consecutive-distance test is added too, and rows are stated as 0-indexed (`origins[k-1]` is joint k).
- MINOR, J5 tolerance: applied (1e-4 N·m, with the reason). Confirmed: J5's zero-pose torque is 4.3e-6 N·m; J1's is 3e-21.
- MINOR, mass test: resolved differently. The mass test is removed instead of adding a public helper used only by a test. The gravity known-answer test already fails if the finger mass is lost (shifts of 0.23-0.49 N·m against a 0.001 tolerance); reason added to §3.
- MINOR, stale reference: fixed (§6 now says section 2).

**Re-check** (2026-12-16, Gemini, `sci-review` sub-plan mode, verifying commit `198c258`):

| Severity | Section | Issue | Why it matters | Suggested fix |
|---|---|---|---|---|
| — | All | All 4 findings from `5f2b935` closed (joint-order + consecutive-distance invariants cover every row of `joint_origins_m`, 0-indexed; J5 tolerance `1e-4 N·m` stated with URDF rounding reason; mass test cleanly dropped in favour of the gravity known-answer test; §6 reference fixed to §2). | No remaining scientific, unit, limit, fail-closed, test, or scope gaps. (Implementation note for tester: perturb `q_k` by a fixed non-zero step such as `0.2 rad` in the joint-order test rather than a shrinking random delta.) | None. |

**Verdict: PASS** — Ready for human review and approval (including your §2 decision on TCP rows in `robot_geometry.csv`: now vs. Gate 3).

## 6. Risks
- **A wrong tool frame loads silently.** wrc found that Seeed's SDK can load a different URDF than the one passed in; Pinocchio returns an out-of-range frame index for a missing name. Covered by the sha256 test, the existence checks, and loading only `URDF_PATH`.
- **Model and tests agree but both are wrong.** Only the gravity test has an independent known answer today; the FK tests are invariants from the same URDF. A wrong joint offset or sign in the URDF itself would pass them. Closed by the TCP rows (section 2), the MeshCat check (Inc 9), and the measured TCP at Gate 3.
- **Gravity convention.** `robot_gravity.csv` defines the sign as Pinocchio's g(q) (torque the motor applies to hold the arm). The motor-side sign is applied later, through `motor_to_urdf_sign`, not here.
- **Payload not modelled** (`foundation.md` section 6): up to about 0.14 kg at the tool in M1.
- **Stop conditions:** the copied file's sha256 differs from the one above; Pinocchio's zero-pose torques fall outside the CSV tolerance; the reduced model does not have six joints.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
