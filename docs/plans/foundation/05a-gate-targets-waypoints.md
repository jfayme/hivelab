# Step 05a: Safety gate, targets and waypoints

- **Master plan:** `../foundation.md` (Inc 5, first half; Gate 1, H2)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 75-90 min (build about 45 min, tests about 40 min)

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file, `./progress.md`, `../foundation.md` section 6 (workspace, moving-joint floor, gravity caps, joint speed and acceleration, tool speed, park in M1) and Inc 5, 6, 8a and 8b; `passes()` in `notebooks/limits-check-2026-12-14/arm_model.py` (the definitions the limit values were decided with); `src/hivelab/safety/limits.py`; `src/hivelab/robot/model.py`; `FaultClass` in `src/hivelab/arm/backend.py`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/05a-gate-targets-waypoints.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/05a-gate-targets-waypoints.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/05a-gate-targets-waypoints.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 05a of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Build the first half of the safety gate. It refuses any target pose or commanded waypoint that breaks a limit in `robot_limits.csv` before it can reach a motor. Then Inc 6 can prove that its waypoints pass, and Inc 8a can check every waypoint before moving.

## 2. Known Answers Needed
- Builds on:
  - Inc 2: `fk_tcp`, `joint_origins_m` and `gravity_torque_nm` in `hivelab.robot.model` (`2a57317`, input checks `bae2e95`).
  - Inc 3: `FaultClass` (`c7a6431`), with `REFUSED` added for this step in `bc70f78` (D2).
  - Inc 4: `RobotLimits` and `load_limits` (`7e91db1`, `d6b93e9`).
- Every limit comes from `robot_limits.csv` through `load_limits`; no limit is typed into a test. A test that needs a boundary builds it from the loaded limits, or moves one limit with `dataclasses.replace` (allowed in tests; Inc 4 risks).
- Checked by the planner on 2026-12-16 (test inputs, not reference values):
  - At the zero pose, the tool point is at (0.3017, 0, 0.2177) m, radius 0.3017 m; the origins of joints 3-6 are 0.145-0.266 m up; gravity is within every cap. So the zero pose passes every check.
  - Poses exist that pass every check on the tool point while joint 4's origin is below 0.08 m: 216 of 200,000 uniform samples inside the joint ranges (NumPy `default_rng(0)`).
- Question 10 is not needed here; it belongs to `check_state` (step 5b). You chose option (b) on 2026-12-16: a separate `feedback,speed_max` row, whose value you add to `robot_limits.csv` before 5b.

## 3. Design Decisions and Scope

Files:
- `src/hivelab/safety/gate.py` (about 220 lines with docstrings; Inc 4 showed earlier estimates were low).
- `docs/plans/foundation.md`: the Inc 5 card is split into 5a and 5b (D1); the Inc 6 card names `tool_speed_m_s` (same commit).

Public interface of `hivelab.safety.gate` (SI units; per-joint arrays (6,), joints 1-6):
```python
class SafetyViolation(Exception):
    reasons: tuple[str, ...]  # one line per broken check, naming the limit field and both values
    fault_class: FaultClass  # REFUSED for every refusal in 5a (D2)
    # An empty `reasons` raises ValueError: a violation must say why (pre-check note 3).


def check_target(q_rad: np.ndarray, limits: RobotLimits) -> None: ...


def check_waypoint(
    q_prev_rad: np.ndarray,
    dq_prev_rad_s: np.ndarray,
    q_next_rad: np.ndarray,
    dq_next_rad_s: np.ndarray,
    dt_s: float,
    limits: RobotLimits,
) -> None: ...


def tool_speed_m_s(q_prev_rad: np.ndarray, q_next_rad: np.ndarray, dt_s: float) -> float: ...
```

`check_target(q)` raises one `SafetyViolation` listing every check that fails:
- joint ranges: `position_min_rad <= q <= position_max_rad` on each joint;
- the tool point (origin of `gripper_end`) inside the box: x, y and z each between its min and max;
- the tool radius `hypot(x, y)` from `base_link`'s z axis: `base_keepout_radius <= radius <= reach_max`;
- the origins of joints 3-6: `z >= workspace_joint_z_min_m`;
- the gravity feed-forward at q: `|g(q)| <= gravity_ff_max_nm` on each joint.

`check_waypoint` raises one `SafetyViolation` listing every failure of:
- every check of `check_target` on `q_next`, merged into the same error through a shared private helper, so a target failure never hides a speed failure (pre-check note 3);
- the commanded speed, `|dq_next| <= velocity_max` on each joint;
- the step speed, `|q_next - q_prev| / dt <= velocity_max` on each joint, which catches a position jump whose `dq` says 0;
- the acceleration, `|dq_next - dq_prev| / dt <= acceleration_max` on each joint;
- the tool speed, `tool_speed_m_s(q_prev, q_next, dt) <= tcp_speed_max`.

Decisions (approved by you on 2026-12-16; you changed D2 from `STOP_AND_ALERT` to a new class, `REFUSED`):
- **D1. Split Inc 5 into 5a (this step) and 5b (`check_state`).** Inc 5 as written is about 400 lines of safety logic plus its tests, far beyond one session: Inc 4's loader alone came to 375 lines. The two halves share only `SafetyViolation`. `check_state` needs question 10 and 5a does not, so 5a can be built now. 5b keeps the card's `check_state` list and tests. The roadmap goes from 14 to 15 increments. Rejected: one oversized step, which would put 400+ lines in front of one review.
- **D2. Every refusal in 5a has the fault class `REFUSED`** (your decision, 2026-12-16; added to `FaultClass` in `bc70f78`, ADR-0006 amended). When the gate refuses, none of the command has been sent: nothing moves, the session keeps its state (IDLE or HOLDING), reports every reason and accepts the next command. `STOP_AND_ALERT` stays for faults during motion, where a human must look before anything moves again. Rejected: `STOP_AND_ALERT` for refusals (the first proposal), which would make every refused target wait for a human although nothing moved. Inc 8a also re-checks each waypoint while streaming; a failure there comes after a pass, so `move_joints` escalates it to `STOP_AND_ALERT` (proposed in the Inc 8a card, to confirm in its sub-plan). The gate itself always says `REFUSED`: it cannot know whether the arm is moving.
- **D3. The definitions of the limits analysis (2026-12-14).** Radius means distance from `base_link`'s z axis (`hypot` of the tool's x and y); every bound is inclusive; the joint floor applies to the origins of joints 3-6 (`passes()` in `arm_model.py`). So the decided values keep the meaning they were chosen with: the gravity envelope (14.2 N·m on J2) and the park-path result (855 of 1,000) were computed this way. Joint 1's axis is about 1 mm from `base_link`'s z axis (Inc 2), and the limits were set with the base axis. Rejected: measuring from joint 1's axis, a different definition from the one the values were decided with.
- **D4. Tool speed is the chord speed:** the distance between consecutive tool points divided by dt. Inc 6 times its moves with this same function, so a planned trajectory passes by construction. Inside a 20 ms interval the true speed exceeds the chord speed by a relative κ²s²/24, for a path of curvature κ and a step s. At 0.25 m/s (s = 5 mm) on a path curving no tighter than a 5 cm radius, that is under 0.05%. Rejected: the Jacobian speed at each waypoint, which needs a new model function that Inc 6 would also have to use.
- **D5. Malformed input is a bug; a bad value is a refusal.** A wrong shape, a bool or non-numeric array, or a `dt_s` that is not a finite positive number raises `ValueError` or `TypeError`: a bug in the caller, not a question of limits. NaN or inf in `q` or `dq` raises `SafetyViolation` (`REFUSED`), so a numeric blow-up upstream is refused like any other bad value (the card's "NaN raises"). Applying the pre-check notes: finiteness is checked before any model function is called, so NaN never reaches Pinocchio (note 1); a `dt_s` that is a bool or not a real number raises `TypeError`, one that is not finite and positive raises `ValueError` (note 2); `tool_speed_m_s`, which takes no limits, raises `ValueError` on non-finite input, like the model functions (note 1).

Other decisions:
- **Pure functions, limits passed in.** No module state and no cached limits (Inc 4): every call names the `RobotLimits` it checks against, so a test or the session can never be checked against a stale file.
- **Every broken check in one error.** `reasons` lists each one, naming the CSV field, for example `joint2 q 3.0000 rad is above position_max_rad 2.9671`. Tests and logs can tell which check fired, even when one pose breaks several.
- **Never clamps, never adds a tolerance.** Each bound is applied exactly as written in the file.
- **Inputs are never modified.** The functions read their arrays and return nothing.

## 4. Steps (10-25 min Each)
1. **Write `gate.py`** (Claude): `SafetyViolation`, the input checks of D5, `check_target`, `tool_speed_m_s`, `check_waypoint`, NumPy-style docstrings with units.
2. **Align `foundation.md`** (Claude): the Inc 5 card becomes 5a (this step, with D2-D4) and 5b (`check_state` and its tests, needing question 10); the Inc 6 card says the tool-speed duration uses `tool_speed_m_s`.
3. **Tests** (Gemini), in `tests/test_gate.py`. Limits come only from `load_limits()`; moved limits come from `dataclasses.replace`.
   - The zero pose passes `check_target` with the real limits.
   - Joint ranges: q exactly at `position_min_rad` or `position_max_rad` on one joint has no joint-range reason; 1e-9 rad beyond does, with `REFUSED` and a reason naming the field. Match the joint-range reason only, because the tool checks may also fire at such poses.
   - Tool box, radius and gravity caps: with one limit moved (via `replace`) to the zero pose's own value, computed in the test with the model, the zero pose passes; moved 1e-9 further, it is refused with a reason naming that field.
   - A pose found by the seeded search of section 2 (tool passes every tool check, joint 4's origin below the floor) is refused with a reason naming `workspace_joint_z_min_m`.
   - `check_waypoint`: a hold (same q, zero dq) passes. Commanded speed, step speed, acceleration and tool speed each pass just inside their limit and are refused just outside, built from `dt_s = 0.02` and the loaded caps (`tcp_speed_max_m_s` moved with `replace` where one joint at its cap cannot reach it).
   - `tool_speed_m_s`: turning joint 1 alone by θ over dt gives 2·r·sin(θ/2)/dt, with r the tool's horizontal distance from joint 1's axis (`joint_origins_m(q)[0]`), to 1e-9 m/s.
   - Two broken checks give two reasons in one error, including a target check and a speed check broken by the same waypoint; `SafetyViolation` with no reasons raises `ValueError`.
   - NaN or inf in q or dq raises `SafetyViolation`; a wrong shape raises `ValueError`; a bool array raises `TypeError`; `dt_s` of 0, -0.02, NaN or inf raises `ValueError`; `dt_s` of `True` or a string raises `TypeError`; `tool_speed_m_s` with NaN in q raises `ValueError`.
   - `FaultClass` lists exactly four classes (`bc70f78` updated `tests/test_backend_contract.py` for your decision; confirm it).
   - The input arrays are unchanged after each call.

**How we prove it works:** `pytest tests/test_gate.py -q` (all pass), then `pytest -q -m "not slow and not hardware"`, `ruff check .`, `ruff format --check .` (it also formats the Python block in this file), and pre-commit on the staged files.

## 5. Science-Critical
Yes. These checks decide which targets and waypoints may reach the motors: joint ranges, workspace, moving-joint floor, gravity caps, joint and tool speeds (AGENTS.md: motion limits, speeds and workspace bounds are sci-). A wrong comparison, a wrong axis or a lost reason would let a forbidden move through, or hide why it was stopped. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-16, `sci-review` sub-plan mode):

Verified D3 directly against `passes()` in `notebooks/limits-check-2026-12-14/arm_model.py` (lines 208–213: `hypot(x, y)` from `base_link` z axis, inclusive bounds, `joint_origins[2:, 2]` for joints 3–6), verified D4's chord-speed curvature bound ($\kappa^2 s^2 / 24 = 0.0417\% < 0.05\%$ at $v = 0.25\text{ m/s}$, $\Delta t = 0.02\text{ s}$, $R = 0.05\text{ m}$), and verified every limit comes from `RobotLimits` / `tests/known_answers/robot_limits.csv` with SI units in all signatures.

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 (D5, line 79) & §4 (line 98) | It is not stated whether `tool_speed_m_s(q_prev_rad, q_next_rad, dt_s)` raises `ValueError` (via `fk_tcp`) or `SafetyViolation` on `NaN`/`inf` in `q`; also `check_target`/`check_waypoint` must check finiteness before calling `hivelab.robot.model` helpers. | Without checking finiteness first, `fk_tcp`/`joint_origins_m`/`gravity_torque_nm` would raise `ValueError` instead of `SafetyViolation` on `NaN`/`inf`, breaking D5; and builder/tester should agree on `tool_speed_m_s`'s exception type. | Check finiteness in `check_target`/`check_waypoint` before calling model/tool-speed helpers (raising `SafetyViolation` on `NaN`/`inf`), and document that `tool_speed_m_s` (which takes no `limits`) raises `ValueError` on non-finite `q`, matching `hivelab.robot.model`. |
| MINOR | §3 (D5, line 79) & §4 (line 98) | `dt_s` is checked for being finite and positive, but `bool` (`True`/`False`) is not explicitly excluded. | In Python `isinstance(True, numbers.Real)`, `math.isfinite(True)`, and `True > 0` are all `True`, so `dt_s=True` would silently act as `dt_s = 1.0 s`. | Reject `bool` and non-real `dt_s` with `TypeError` (same pattern as `read_time_s` in `backend.py`), and test `dt_s=True` and a string in `tests/test_gate.py`. |
| MINOR | §3 (lines 39–41, 67–72) | Calling `check_target(q_next)` directly inside `check_waypoint` would raise early and drop speed/acceleration/tool-speed violations when both fire together; `SafetyViolation` also does not state behaviour on an empty `reasons` list. | Keeping "every broken check in one error" across `check_waypoint` requires merging target reasons with waypoint reasons; an empty `SafetyViolation` would hide why motion stopped. | Share a private `_target_reasons(q, limits)` helper so `check_waypoint` merges all target and waypoint reasons into one `SafetyViolation`, and reject empty `reasons` in `SafetyViolation.__init__`. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 3 MINOR — D1–D5 are scientifically sound; ready for human approval.)*

## 6. Risks
- **A definition that differs from the analysis or from Inc 6.** Covered by D3, which uses the analysis's definitions, and D4, where Inc 6 uses the same tool-speed function.
- **Only the tool point and the joint origins are checked.** Links between them, the gripper fingers and any payload are not (section 6: self-collision and labware need the whole-arm check, WP1d). M1 keeps the table clear.
- **The model.** The gate is only as right as the URDF: the TCP is measured at Gate 3, and the gravity cap uses the empty-arm model (M1 stays under 0.14 kg at the tool).
- **Floating point at a bound.** A trajectory ending exactly on a limit passes; one computed 1e-15 beyond it is refused, which fails closed. Inc 6 rounds its duration up, so planned waypoints keep a margin.
- **Stop conditions:** resolved on 2026-12-16 (D1 approved; D2 changed to `REFUSED`).

## 7. Questions for Claude
(Left empty; the implementer fills it.)
