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
- `docs/plans/foundation.md`: only if you approve decisions D1-D3 below, the Inc 3, Inc 5 and Inc 10 wording is brought in line (a few lines; same commit).

Public interface of `hivelab.arm.backend` (SI units; every per-joint array is joints 1-6 in the URDF convention, signs and offsets already applied by the backend):
```python
N_JOINTS: int = 6   # joints 1-6 of the B601-RS; the gripper is not part of M1

@dataclass(frozen=True, eq=False)
class JointState:
    q_rad: np.ndarray        # (6,) float, joint angles
    torque_nm: np.ndarray    # (6,) float, torque reported by each motor
    temp_c: np.ndarray       # (6,) float, temperature reported by each motor (t_mos)
    age_s: np.ndarray        # (6,) float, time since each motor's last status frame, at read_time_s
    seq: np.ndarray          # (6,) int, each motor's status-frame sequence number
    fault_flags: np.ndarray  # (6,) int, each motor's fault bits; 0 means no fault reported
    read_time_s: float       # host monotonic time (time.monotonic()) when the reading was taken

class StopBehaviour(Enum):   # values match robot_limits.csv `fault,stop_behaviour`
    HOLD = "hold"
    DAMP = "damp"
    TORQUE_OFF = "torque_off"

class FaultClass(Enum):
    A = "A"                  # 90 °C with fresh feedback, no tracking or motor fault: safe park, then torque off, LATCHED
    B = "B"                  # tracking error or collision, stale or corrupt feedback, motor fault: hold and alert; never move automatically
    BACKSTOP = "backstop"    # 125 °C or a failed safe park: torque off, LATCHED

@runtime_checkable
class ArmBackend(Protocol):
    def read_state(self) -> JointState: ...
    def enable(self) -> None: ...
    def command_position(self, q_rad: np.ndarray, dq_rad_s: np.ndarray, tau_ff_nm: np.ndarray) -> None: ...
    def stop(self, behaviour: StopBehaviour) -> None: ...
```

Each method's docstring states the contract both backends must keep:
- `read_state()`: the latest reading; never blocks waiting for a new frame and never raises on a bad value (the gate judges it). Raises only if the backend cannot read at all.
- `enable()`: switches the motors on without a jump, holding the measured pose; raises on refusal and never leaves the arm partly enabled.
- `command_position(q_rad, dq_rad_s, tau_ff_nm)`: one 50 Hz command, each (6,), in rad, rad/s and N·m. Raises `ValueError` on a wrong shape or a non-finite value; never clamps.
- `stop(behaviour)`: `HOLD` keeps the motors enabled at the last commanded position with a zero velocity target and the last gravity feed-forward (after `enable()` with no command yet, the enable pose); `DAMP` sets the position gain to 0 and keeps the damping, so the arm sinks slowly; `TORQUE_OFF` switches the motors off (joints 2-3 drop unless folded; accepted 2026-12-14).

Decisions **for your approval** (D1-D3 change the Inc 3 card of `foundation.md`):
- **D1. No `dq_rad_s` in `JointState`; add `read_time_s`.** The card puts a backend-computed speed in the reading. But the gate (Inc 5) must compute measured speed itself: from the last *good* reading, over the true time between the two frames, skipping a bad one (section 6). The backend cannot know which readings the gate rejects, so its speed would spike on exactly the bad reading the gate skips (0.0425 rad in 20 ms reads as 2.1 rad/s), and the same calculation would live in `SimArm`, `MotorBridgeArm` and the gate. One place, the gate, is simpler and cannot disagree with itself. For that the gate needs each frame's time: `read_time_s - age_s[i]`, hence the new field. The motor's own speed field stays unused (section 3). Rejected: keeping `dq_rad_s` as a display value, because it would differ from the speed the gate acts on.
- **D2. A third fault class, `BACKSTOP`.** Section 6 gives three responses: Class A (park), Class B (hold), and the backstop (125 °C, failed park: torque off, LATCHED). The gate must name each violation's class (Inc 5), and a 125 °C reading is neither A nor B. With the class carrying the response, the session (Inc 8b) maps class to action without parsing reason strings. The physical E-stop is not a class: it cuts power outside the software, which then sees stale feedback. Rejected: two classes plus a special case for 125 °C in the session.
- **D3. No `disable()`; `stop(StopBehaviour.TORQUE_OFF)` is the one way to switch off.** Both would send the same motor command; two names for one action invite them to drift apart. Rejected: keeping both, as the card lists.

Other decisions:
- **Read-only arrays, copied in.** A frozen dataclass stops reassigning a field but not `state.q_rad[0] = 5`. `__post_init__` therefore stores a copy of each array (`np.array(..., copy=True)`) and marks it read-only, so neither the caller's array nor the reading can change the other. Rejected: tuples, which lose NumPy arithmetic in the gate.
- **Structure checked, values not.** `JointState` raises `ValueError` on a wrong shape and `TypeError` on a non-integer `seq` or `fault_flags` (a float sequence number would be truncated silently). It accepts NaN, inf and any magnitude: a bad reading must reach the gate to be counted, not crash the read (card, Inc 3).
- **`eq=False`:** NumPy arrays have no single truth value, so dataclass equality would raise; readings are compared field by field where needed.
- **`runtime_checkable` Protocol,** so Inc 7 and Inc 10 can assert `isinstance(SimArm(...), ArmBackend)`. It checks that the methods exist, not their behaviour; behaviour is each backend's tests.
- **No new exception classes here.** `SafetyViolation` arrives with the gate (Inc 5), the refusal paths with the backends.

## 4. Steps (10-25 min Each)
1. **Write `backend.py`** (Claude): `N_JOINTS`, `JointState` with `__post_init__`, `StopBehaviour`, `FaultClass`, `ArmBackend`, NumPy-style docstrings with units and the contract text above.
2. **Align `foundation.md`** (Claude), only if D1-D3 are approved: Inc 3 field list and methods; Inc 5 `check_state` uses `read_time_s - age_s` for frame times; Inc 10 drops "speed from successive angles".
3. **Tests** (Gemini), in `tests/test_backend_contract.py`; expected values only from `tests/known_answers/`:
   - A valid `JointState` builds from lists or arrays; float fields come back as float64, `seq` and `fault_flags` as integer arrays, each shape (6,).
   - Each array field refuses shapes (5,), (7,) and (6, 1) with `ValueError`; a float `seq` or `fault_flags` raises `TypeError`.
   - NaN, inf and very large values are accepted in every float field (the gate judges them).
   - Cannot be modified: reassigning a field raises `dataclasses.FrozenInstanceError`; writing an element of any array field raises `ValueError`.
   - Copied in: changing the caller's array after construction leaves the reading unchanged, and the caller's array stays writable.
   - `StopBehaviour` values equal the allowed set in the unit column of `fault,stop_behaviour` in `robot_limits.csv`, and the row's value parses (`StopBehaviour("hold")`).
   - `FaultClass` has exactly A, B and BACKSTOP.
   - A small test class with all four methods is an `ArmBackend`; one missing `stop` is not.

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

## 6. Risks
- **A mutable reading.** If an array inside `JointState` stayed writable, a caller could change a reading after the gate checked it. Covered by the read-only and copy tests.
- **Silent truncation.** A float sequence number cast to int would hide a backwards or repeated sequence. Covered by the `TypeError` rule.
- **Convention drift between backends.** The URDF convention, units and stop meanings live only in these docstrings; `SimArm` and `MotorBridgeArm` must follow them. Inc 7 and Inc 10-11 tests check behaviour against this text.
- **D1 moves work to Inc 5.** The gate then owns measured speed entirely; Inc 5's tests (doubled interval after a skipped reading) already cover it.
- **Stop conditions:** you reject D1, D2 or D3 (the step is rewritten to the card first); the `fault,stop_behaviour` row's allowed values differ from `hold|damp|torque_off`.

## 7. Questions for Claude
(Left empty; the implementer fills it.)
