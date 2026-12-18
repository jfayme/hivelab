# Step 03: Backend contract

- **Master plan:** `../foundation.md` (Inc 3; Gate 1, H3)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 45-60 min (build about 35 min, tests about 25 min)

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file, `./progress.md`, `../foundation.md` section 4 (architecture), section 6 (plausibility, fault response, safe path to park) and Inc 3, 5, 7, 8a, 10, 11; `tests/known_answers/robot_limits.csv` (row `fault,stop_behaviour`); `src/hivelab/robot/model.py` (style and input checks).
- **Prompts, in order** (you paste each to the named model):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/03-backend-contract.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/03-backend-contract.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/03-backend-contract.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 03 of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Fix, before any backend exists, the one interface every arm backend (`SimArm` in Inc 7, `MotorBridgeArm` in Inc 10-11) must offer and every caller (gate, `move_joints`, session, mirror) relies on: what a reading contains, how a command is sent, and what each stop and fault class means.

## 2. Known Answers Needed
- Builds on: Inc 2 (`2a57317`, tests `00f5975`): `hivelab.robot.model` exists; `src/hivelab/arm/` does not exist yet.
- `tests/known_answers/robot_limits.csv`, row `fault,stop_behaviour`: value `hold`, allowed values in its unit column `hold|damp|torque_off` (your decision 2026-12-14). The `StopBehaviour` values must be exactly that set, so Inc 4 can map the CSV string to the enum with no translation table.
- No numeric quantity is computed in this step, so no other reference value is needed.

## 3. Design Decisions and Scope

Files:
- `src/hivelab/arm/__init__.py` (empty) and `src/hivelab/arm/backend.py` (about 120 lines).
- `docs/plans/foundation.md`: the Inc 3, 5, 10 and 11 wording brought in line with D1-D4 below (a few lines; same commit).

Public interface of `hivelab.arm.backend` (SI units; every per-joint array is joints 1-6 in the URDF convention, signs and offsets already applied by the backend):
```python
N_JOINTS: int = 6  # joints 1-6 of the B601-RS; the gripper is not part of M1


@dataclass(frozen=True, eq=False)
class JointState:
    q_rad: np.ndarray  # (6,) float, joint angles
    torque_nm: np.ndarray  # (6,) float, torque reported by each motor
    temp_c: np.ndarray  # (6,) float, temperature reported by each motor (t_mos)
    age_s: np.ndarray  # (6,) float, time since each motor's last status frame, at read_time_s
    seq: np.ndarray  # (6,) int, each motor's status-frame sequence number
    fault_flags: np.ndarray  # (6,) int, each motor's fault bits; 0 means no fault reported
    read_time_s: float  # host monotonic time (time.monotonic()) when the reading was taken


class StopBehaviour(Enum):  # values match robot_limits.csv `fault,stop_behaviour`
    HOLD = "hold"
    DAMP = "damp"
    TORQUE_OFF = "torque_off"


class FaultClass(Enum):  # named by what the session does (renamed from A and B on 2026-12-16)
    SAFE_PARK = "safe_park"  # 90 °C with fresh feedback, no tracking or motor fault: safe park, then torque off, LATCHED
    STOP_AND_ALERT = "stop_and_alert"  # tracking error or collision, stale or corrupt feedback, motor fault: hold and alert; never move automatically
    BACKSTOP = "backstop"  # 125 °C or a failed safe park: torque off, LATCHED


@runtime_checkable
class ArmBackend(Protocol):
    def read_state(self) -> JointState: ...
    def enable(self, tau_ff_nm: np.ndarray) -> None: ...
    def command_position(
        self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray
    ) -> None: ...
    def stop(self, behaviour: StopBehaviour) -> None: ...
```

Each method's docstring states the contract both backends must keep:
- `read_state()`: the latest reading; never blocks waiting for a new frame, and never raises on a bad or stale value: stale feedback is returned with its `age_s` for the gate to judge (and for `hivelab mirror` to show). A motor that has never sent a status frame reports `age_s = inf`, `q_rad`, `torque_nm` and `temp_c` = NaN, `seq = -1` and `fault_flags = 0`; never an age of 0. Raises only if the backend cannot read at all (bus closed or unreadable).
- `enable(tau_ff_nm)`: switches the motors on without a jump, holding the measured pose with the given feed-forward (gravity at the measured pose, computed by the caller and checked against `gravity_ff_max` by the gate; D4). Raises on refusal and never leaves the arm partly enabled. Raises `RuntimeError` if already enabled; raises `ValueError` on a wrong shape, a non-finite value or a value outside the motor's protocol range, and never clamps (the re-check's build note).
- `command_position(q_rad, dq_rad_s, tau_ff_nm)`: one 50 Hz command, each (6,), in rad, rad/s and N·m. Raises `RuntimeError` if the motors are not enabled (never enables them, never ignores the call); raises `ValueError` on a wrong shape, a non-finite value or a value outside the motor's protocol range; never clamps.
- `stop(behaviour)`: `HOLD` keeps the motors enabled at the last commanded position with a zero velocity target and the last commanded feed-forward (after `enable()` with no command yet: the enable pose and the enable feed-forward); `DAMP` sets the position gain to 0 and keeps the damping, so the arm sinks slowly; `TORQUE_OFF` switches the motors off (joints 2-3 drop unless folded; accepted 2026-12-14). `HOLD` and `DAMP` never enable a disabled arm: on disabled motors they raise `RuntimeError`, so the caller knows the arm is not holding. `TORQUE_OFF` is allowed in every state and idempotent; it raises only if the command cannot be sent, so the caller knows to use the E-stop.

Decisions that change the Inc 3 card of `foundation.md` (D1-D3 approved by you on 2026-12-16, as recommended; D4 approved by you on 2026-12-16 with the sub-plan):
- **D1. No `dq_rad_s` in `JointState`; add `read_time_s`.** The card puts a backend-computed speed in the reading. But the gate (Inc 5) must compute measured speed itself: from the last *good* reading, over the true time between the two frames, skipping a bad one (section 6). The backend cannot know which readings the gate rejects, so its speed would spike on exactly the bad reading the gate skips (0.0425 rad in 20 ms reads as 2.1 rad/s), and the same calculation would live in `SimArm`, `MotorBridgeArm` and the gate. One place, the gate, is simpler and cannot disagree with itself. For that the gate needs each frame's time: `read_time_s - age_s[i]`, hence the new field. The motor's own speed field stays unused (section 3). Rejected: keeping `dq_rad_s` as a display value, because it would differ from the speed the gate acts on.
- **D2. A third fault class, `BACKSTOP`.** Section 6 gives three responses: safe park (`SAFE_PARK`), hold and alert (`STOP_AND_ALERT`), and the backstop (125 °C, failed park: torque off, LATCHED). The gate must name each violation's class (Inc 5), and a 125 °C reading fits neither of the first two. With the class carrying the response, the session (Inc 8b) maps class to action without parsing reason strings. The physical E-stop is not a class: it cuts power outside the software, which then sees stale feedback. Rejected: two classes plus a special case for 125 °C in the session. Renamed by you on 2026-12-16, after the build: the members were `A` and `B` (Class A and Class B in section 6), which meant nothing where they are used and suggested a ranking.
- **D3. No `disable()`; `stop(StopBehaviour.TORQUE_OFF)` is the one way to switch off.** Both would send the same motor command; two names for one action invite them to drift apart. Rejected: keeping both, as the card lists.
- **D4. `enable()` takes the feed-forward to hold with** (raised by the pre-check; rationale corrected by you on 2026-12-16). At the folded park pose the arm is stacked mechanically and cannot sag, so the park pose itself does not need it (the first version of this rationale wrongly claimed a 0.07 rad sag on J3 there). It is needed for three other cases. (1) Enabling away from the stacked rest pose: with no feed-forward the arm sags by g/kp until the first command, up to 14.2 N·m on J2 inside the workspace (`foundation.md` section 6), so 0.14 rad at kp = 100 N·m/rad, fourteen times the 0.01 rad settle tolerance. That is the jump `enable()` must avoid. (2) Holding before the first command: `stop(HOLD)` keeps the enable feed-forward. (3) The bring-up sign check (Inc 13) passes 0, 50 or 100% of g(q). The backend has no model (it must not import Pinocchio), so the caller computes g(q) at the measured pose with `hivelab.robot.model`, the gate checks it against `gravity_ff_max`, and `enable` sends it with the first target. Rejected: enabling with zero feed-forward and correcting on the first command (the sag happens in between); giving the backend its own model (two gravity calculations, one unchecked by the gate).

Other decisions:
- **Read-only arrays, copied in.** A frozen dataclass stops reassigning a field but not `state.q_rad[0] = 5`. `__post_init__` therefore stores a copy of each array (`np.array(..., copy=True)`) and marks it read-only, so neither the caller's array nor the reading can change the other. Rejected: tuples, which lose NumPy arithmetic in the gate.
- **Structure checked, values not.** `JointState` raises `ValueError` on a wrong shape. It raises `TypeError` on a non-integer `seq` or `fault_flags` (a float sequence number would be truncated silently) and on a bool, string or other non-numeric array in a float field (NumPy would quietly turn `True` into 1.0 rad). Bool is rejected in the integer fields too (NumPy does not count it as an integer type). In the array fields it accepts NaN, inf and any magnitude: a bad reading must reach the gate to be counted, not crash the read (card, Inc 3).
- **`read_time_s` is checked.** It comes from the host clock, not a motor, so a bad value is a backend bug that would make every frame time NaN: it must be a finite real number (`TypeError` for bool or non-numbers, `ValueError` for NaN or inf) and is stored as `float`.
- **`eq=False`:** NumPy arrays have no single truth value, so dataclass equality would raise; readings are compared field by field where needed.
- **`runtime_checkable` Protocol,** so Inc 7 and Inc 10 can assert `isinstance(SimArm(...), ArmBackend)`. It checks that the methods exist, not their behaviour; behaviour is each backend's tests.
- **No new exception classes here.** `SafetyViolation` arrives with the gate (Inc 5), the refusal paths with the backends.

## 4. Steps (10-25 min Each)
1. **Write `backend.py`** (Claude): `N_JOINTS`, `JointState` with `__post_init__`, `StopBehaviour`, `FaultClass`, `ArmBackend`, NumPy-style docstrings with units and the contract text above.
2. **Align `foundation.md`** (Claude): Inc 3 field list, classes and methods (D1-D4); Inc 5 `check_state` uses `read_time_s - age_s` for frame times; Inc 10 drops "speed from successive angles", and its test "a stale snapshot raises" becomes "a stale snapshot is returned with its age, and an unseen motor reads `age_s = inf`"; Inc 11 `enable()` sends the caller's gravity feed-forward with the measured pose.
3. **Tests** (Gemini), in `tests/test_backend_contract.py`; expected values only from `tests/known_answers/`:
   - A valid `JointState` builds from lists or arrays; float fields come back as float64, `seq` and `fault_flags` as integer arrays, each shape (6,).
   - Each array field refuses shapes (5,), (7,) and (6, 1) with `ValueError`; a float `seq` or `fault_flags` raises `TypeError`.
   - NaN, inf and very large values are accepted in every float array field (the gate judges them).
   - A bool array in any array field, and a string array in a float field, raise `TypeError`.
   - `read_time_s`: a NaN or inf raises `ValueError`; `True` or a string raises `TypeError`; an int is accepted and stored as `float`.
   - Cannot be modified: reassigning a field raises `dataclasses.FrozenInstanceError`; writing an element of any array field raises `ValueError`.
   - Copied in: changing the caller's array after construction leaves the reading unchanged, and the caller's array stays writable.
   - `StopBehaviour` values equal the allowed set in the unit column of `fault,stop_behaviour` in `robot_limits.csv`, and the row's value parses (`StopBehaviour("hold")`).
   - `FaultClass` has exactly SAFE_PARK, STOP_AND_ALERT and BACKSTOP.
   - A small test class with all four methods is an `ArmBackend`; one missing `stop` is not.
   - The method rules above (calls on disabled motors, unseen motors, idempotent `TORQUE_OFF`) need a backend; `SimArm`'s tests (Inc 7) and `MotorBridgeArm`'s (Inc 10-11) check them against this text.

**How we prove it works:** `pytest tests/test_backend_contract.py -q` (all pass), then `pytest -q -m "not slow and not hardware"`, `ruff check .`, `ruff format --check .`, and pre-commit on the staged files.

## 5. Science-Critical
Yes. The contract fixes the stop behaviours and fault classes that decide whether the arm holds, parks or switches off (AGENTS.md: stop behaviour is sci-), and the fields the gate's feedback checks read. A wrong meaning here would be built into both backends and the session. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-16, `sci-review` sub-plan mode):

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MAJOR | §3 (`ArmBackend` contract, lines 63-67) | Four fail-closed edge cases are unspecified in the method contracts: (1) calling `command_position()` while disabled (before `enable()` or after `stop(TORQUE_OFF)`); (2) calling `stop(HOLD)` or `stop(DAMP)` while already disabled, and idempotency of `stop(TORQUE_OFF)`; (3) what `tau_ff_nm` `stop(HOLD)` sends if called after `enable()` before any `command_position()` (dropping feed-forward to 0 N·m on an outstretched arm would cause immediate sag); (4) what `read_state()` puts in `age_s` / `q_rad` for a motor that has never sent a status frame yet. | Inc 3 is the single contract shared by `SimArm` (Gemini, Inc 7), `MotorBridgeArm` (Claude, Inc 10-11), and `ArmController` (Inc 8b). Leaving disabled-state calls or unseen-motor fields unspecified invites silent divergence (e.g., `age_s = 0.0` looking fresh, `stop(HOLD)` re-enabling a disabled arm, or `command_position()` silently ignored). | State explicitly in the docstrings: `command_position()` raises `RuntimeError` if not enabled and `ValueError` if a value exceeds motor protocol ranges; `stop(HOLD)`/`stop(DAMP)` never enable a disabled arm (raise or no-op — pick one) and `stop(TORQUE_OFF)` is idempotent; clarify what feed-forward `enable()` / pre-command `stop(HOLD)` holds; state that an unseen motor reports `age_s = inf` (and `q_rad = nan`), never `0.0`. |
| MINOR | §3 (lines 43, 76) & §4 (line 87) | `read_time_s` (added by D1) has no validation rule in §3 and no test in §4; §4 says "NaN, inf and very large values are accepted in every float field", leaving ambiguous whether `read_time_s` is included. | `read_time_s` comes from the host monotonic clock (`time.monotonic()`), not a noisy motor frame. A non-finite, boolean, or non-scalar `read_time_s` is a backend bug that would silently turn `read_time_s - age_s[i]` into `NaN` for all six joints. | State in §3 that `read_time_s` must be a finite real number (rejecting `bool`, `NaN`, `inf` with `TypeError`/`ValueError` and storing `float`), and add a matching test bullet in §4. |
| MINOR | §3 (line 64) & §4 (step 2) vs `foundation.md` Inc 10 | `03-backend-contract.md` says `read_state()` "never raises on a bad value (the gate judges it)", whereas `foundation.md` Inc 10 Tests (line 277) still says "a stale snapshot raises". | Staleness (`feedback,age_max`) belongs in the safety gate (`robot_limits.csv`), not the backend; raising in `read_state()` on stale feedback would contradict this contract and prevent `hivelab mirror` from displaying feedback age. | In §4 step 2 (which already aligns `foundation.md` Inc 10), update line 277 so stale snapshots are returned with their `age_s` for the gate to judge, and `read_state()` raises only when the backend cannot read at all (e.g., bus closed or unreadable). |
| MINOR | §3 (line 76) & §4 (line 86) | Boolean arrays are not explicitly excluded when checking integer (`seq`, `fault_flags`) and float fields. | In Python `bool` subclasses `int`, and `np.asarray(x, dtype=float)` silently coerces `[True, False, ...]` to `1.0`/`0.0`, masking caller type bugs. | Explicitly reject `bool` arrays in `__post_init__` (using `np.issubdtype(arr.dtype, np.integer)` for integer fields and rejecting `np.bool_` / non-numeric dtypes for float fields) and test it in §4. |

**Verdict: FIX FIRST** *(0 BLOCKER, 1 MAJOR, 3 MINOR — D1, D2 and D3 are scientifically sound; fix the contract gaps above before asking the human to approve.)*

**Claude's response** (2026-12-16):
- MAJOR, four edge cases: applied in the `ArmBackend` contract (§3). (1) `command_position` on disabled motors raises `RuntimeError`. (2) `HOLD` and `DAMP` on disabled motors raise `RuntimeError` (chosen over a no-op, which would let the caller believe the arm is holding); `TORQUE_OFF` works in every state, is idempotent, and raises only if it cannot be sent. (3) Exposed a real gap: `enable()` had no feed-forward, a 0.07 rad sag at park on J3. New decision D4: `enable(tau_ff_nm)`, with the gravity computed by the caller and checked by the gate; `HOLD` before any command keeps the enable pose and enable feed-forward. (4) An unseen motor reports `age_s = inf`, NaN values, `seq = -1`, `fault_flags = 0`.
- MINOR, `read_time_s`: applied (finite real number, `TypeError`/`ValueError`, stored as float) with test bullets.
- MINOR, Inc 10 "a stale snapshot raises": applied in §4 step 2's alignment list (stale returned with its age; unseen motor `age_s = inf`).
- MINOR, bool arrays: applied (bool and non-numeric rejected with `TypeError` in every array field) with a test bullet.

**Re-check** (Gemini, 2026-12-16, verifying commit `86b78ee`):
- All 1 MAJOR and 3 MINOR findings above are verified resolved in §3 and §4.
- New decision **D4** (`enable(tau_ff_nm)`) is scientifically sound: J3's 6.981 N·m zero-pose torque matches `tests/known_answers/robot_gravity.csv`, `kp = 100 N·m/rad` and `settle,joint_error_max = 0.01 rad` match `tests/known_answers/robot_limits.csv`, and keeping gravity computation + `gravity_ff_max` checking on the caller/gate side preserves the single-gate architecture.
- One build-time note (non-blocking): in `enable(tau_ff_nm)`'s docstring in `backend.py`, state the same shape `(6,)`, finite, and motor protocol range `ValueError` (never clamping) check that `command_position` states.
- **Verdict: PASS** *(ready for human approval of the sub-plan and D4).*

## 6. Risks
- **A mutable reading.** If an array inside `JointState` stayed writable, a caller could change a reading after the gate checked it. Covered by the read-only and copy tests.
- **Silent truncation.** A float sequence number cast to int would hide a backwards or repeated sequence. Covered by the `TypeError` rule.
- **Convention drift between backends.** The URDF convention, units and stop meanings live only in these docstrings; `SimArm` and `MotorBridgeArm` must follow them. Inc 7 and Inc 10-11 tests check behaviour against this text.
- **D1 moves work to Inc 5.** The gate then owns measured speed entirely; Inc 5's tests (doubled interval after a skipped reading) already cover it.
- **Disabled-state rules untested until Inc 7.** Inc 3 has no backend, so a rule broken by `SimArm` or `MotorBridgeArm` shows only in their own tests; those must test every rule in `ArmBackend`'s docstrings.
- **Stop conditions:** you reject D4 (the step is rewritten without it first); the `fault,stop_behaviour` row's allowed values differ from `hold|damp|torque_off`.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
