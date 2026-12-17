# Step 07: Simulated arm and fault injector

- **Master plan:** `../foundation.md` (Inc 7; Gate 1, H3)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 90 min (build about 50 min, tests about 45 min)

## 0. Handoff
- **Build:** `Gemini` (Orchestrator: Carbon planner, Hydrogen executor at High; a sci- step) · **Tests:** `Claude` (Opus, xhigh)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file, `./progress.md` (Inc 3 notes on the open exception types), `../foundation.md` section 3 (how motorbridge gets RobStride feedback) and section 6 (feedback age, plausibility, temperatures, fault response), Inc 7, 8a and 8b; `src/hivelab/arm/backend.py` (the contract SimArm keeps).
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/07-sim-arm.md with sci-review (sub-plan mode).`
  2. To Gemini (Orchestrator, Carbon planner), after your approval: `Build docs/plans/foundation/07-sim-arm.md following plan-roadmap Mode 4.`
  3. To Claude: `Test docs/plans/foundation/07-sim-arm.md following plan-roadmap Mode 4 (tests).`
  4. To Claude: `Run sci-review on step 07 of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Build a simulated arm that keeps the `ArmBackend` contract and can inject each fault of section 6 on demand, so that `move_joints` (Inc 8a) and the session (Inc 8b) can be tested and drilled on every fault before Gate 2, with no hardware.

## 2. Known Answers Needed
- No new reference values. The sim is a test double: none of its parameters is a safety limit, and none is read from `robot_limits.csv`.
- Tracking between commands uses the exact solution of a first-order lag, q(t) = q_cmd + (q0 − q_cmd)·exp(−t/τ), so tests can compare with the formula to 1e-12.
- Motor protocol ranges (D6), from motorbridge 0.6.1 (`refs/code/motorbridge`, commit `7aabc98`), `motor_vendors/robstride/src/motor.rs`: `rs-06` pmax 4π rad, vmax 50 rad/s, tmax 36 N·m; `rs-00` pmax 4π rad, vmax 33 rad/s, tmax 14 N·m. Its CHANGELOG records the correction of `rs-00` vmax from 50 to 33 and the alignment of the `rs-00` and `rs-06` torque limits with the vendor's values. RS06 drives joints 1-3 and RS00 joints 4-6 (AGENTS.md). These ranges come from motorbridge's source, not from a RobStride manual.

## 3. Design Decisions and Scope

Files: `src/hivelab/arm/backend.py` (D5, D6: about 40 changed lines), `src/hivelab/arm/sim.py` (new, about 250 lines with docstrings), the Inc 7 card in `../foundation.md`.

Public interface (SI units; joints 1-6; arrays shape (6,)):
```python
# backend.py
class ArmBackendError(Exception): ...  # the backend could not read, enable or send


PROTOCOL_Q_MAX_RAD: np.ndarray  # 4π on every joint, read-only
PROTOCOL_DQ_MAX_RAD_S: np.ndarray  # 50, 50, 50, 33, 33, 33, read-only
PROTOCOL_TAU_MAX_NM: np.ndarray  # 36, 36, 36, 14, 14, 14, read-only


# sim.py
class ManualClock:  # a clock that moves only when a test advances it
    def __init__(self, start_s: float = 0.0) -> None: ...
    def __call__(self) -> float: ...
    def advance(self, dt_s: float) -> None: ...  # finite and >= 0, else ValueError


@dataclass(frozen=True, eq=False)
class SimCommand:  # one call the sim accepted
    time_s: float
    kind: Literal["enable", "command", "stop"]
    q_rad: np.ndarray | None  # enable and HOLD: the held pose; None for DAMP, TORQUE_OFF
    dq_rad_s: np.ndarray | None
    tau_ff_nm: np.ndarray | None
    behaviour: StopBehaviour | None  # only for "stop"


class SimArm:  # keeps ArmBackend: read_state, enable, command_position, stop
    def __init__(
        self,
        q_rad: np.ndarray | None = None,  # start pose; default zeros, the folded park pose
        *,
        clock: Callable[[], float] = time.monotonic,
        time_constant_s: float = 0.05,
        frame_period_s: float = 0.02,
        latency_s: float = 0.002,
        temp_c: float = 25.0,
    ) -> None: ...

    # For tests (not in ArmBackend): command_log -> tuple[SimCommand, ...],
    # is_enabled -> bool, true_q_rad -> read-only copy of the simulated angles.
    def set_temperature_c(self, joint: int, temp_c: float) -> None: ...
    def inject_implausible(self, joint: int, offset_rad: float, count: int = 1) -> None: ...
    def set_fault_flags(self, joint: int, flags: int) -> None: ...
    def set_jammed(self, joint: int, jammed: bool) -> None: ...
    def set_feedback_paused(self, joint: int, paused: bool) -> None: ...
    def refuse_next_enable(self) -> None: ...
    def lose_bus(self) -> None: ...
```

Decisions (**for your approval**):
- **D1. Time comes from an injected clock, and the sim advances only when it is called.** Every public call first reads `clock()` and brings the simulated arm and its frames up to that time, then acts. With `ManualClock`, a test (or an Inc 8b drill of a 60 s hold) runs in milliseconds and gives the same result every run. `hivelab mirror` uses the default `time.monotonic`. A clock that goes backwards raises `RuntimeError`. Inc 8a and 8b must take their time from the same clock as the sim. Rejected: a `step(dt)` method, which `ArmBackend` does not have, so Inc 8a's loop could not run unchanged on the sim; a background thread, which makes tests depend on timing.
- **D2. Tracking is a first-order lag toward the last commanded angle, the same time constant τ for all joints (default 0.05 s).** While enabled, each joint relaxes toward its commanded angle, integrated exactly between events. The commanded speed and feed-forward are logged but do not drive the motion. With τ = 0.05 s, a joint at the 0.35 rad/s cap lags by at most τ·v = 0.0175 rad. In a planner check (a 1 rad min-jerk move at the speed cap, streamed at 50 Hz, read once per cycle), the simulated angle lagged the command by at most 0.014 rad and the reported angle by at most 0.021 rad (frame and latency delay added), below the 0.10 rad tracking limit. So Inc 8a's tracking check sees a small, nonzero error. This is not a model of the real arm: τ is a sim setting, and the real tracking is measured in Inc 13. Rejected: a second-order model with inertia and the CSV gains. The arm's inertia has not been identified, so that model would look more accurate than it is.
- **D3. Status frames on a fixed grid, with latency.** Every motor sends a frame at t0 + k·`frame_period_s` (k = 0, 1, 2, ...; t0 is the clock at construction; times by multiplication, never by repeated addition). Each frame samples the simulated state at its sample time and arrives `latency_s` later. `read_state()` returns, per motor, the newest frame that arrived strictly before the read, so `age_s` is always > 0. `seq` counts the frames received from that motor, from 0. A motor with no frame yet reads the contract's unseen values (age inf, NaN, `seq` −1, flags 0). Frames also flow with torque off, as with active report on (section 3). Reported torque is the last commanded feed-forward while enabled, 0 otherwise. Rejected: one fresh frame per `read_state()` call. The age would always be the latency and `seq` would count reads, so the gate's "no new reading" rule and its frame-time speed (Inc 5b) would never be exercised.
- **D4. Fault injection, joints numbered 1-6 as in the CSV and the gate's messages.** A temperature, fault flag, implausible offset or feedback pause applies to the frames sampled after the call. A jam applies to the simulated joint at once: it stops moving whatever it is commanded, and its frames show it. `inject_implausible` adds `offset_rad` to that motor's next `count` frames (NaN gives a non-finite reading; the 2026-12-11 glitch is 0.0425 rad). A reader that skips a frame can miss an injected one, as on the bus: tests read once per frame period. A paused motor sends no frames, so its `seq` stops and its age grows; on resume, `seq` continues from the last value + 1. `refuse_next_enable` makes the next `enable()` raise `ArmBackendError` with no motor enabled and nothing logged; the one after works. **Beyond the card:** `lose_bus` (the USB adapter unplugged): from then on every `ArmBackend` method raises `ArmBackendError`, including `stop(TORQUE_OFF)`, and the arm keeps doing what it was last told. Without it, the contract's raise paths could not be tested (Inc 3 note).
- **D5. One exception type for a backend that cannot do what was asked.** `ArmBackendError(Exception)` in `backend.py`, named in the docstrings of all four methods: `read_state` cannot read the bus; `enable` is refused (no motor left enabled); a command or stop cannot be sent (for `TORQUE_OFF`, the caller then uses the E-stop). This closes the three exception types the Inc 3 contract left to the backends. `RuntimeError` keeps its contract meaning: a caller error (enable twice, command while disabled). Order of checks in every method: argument errors (`TypeError`, `ValueError`), then `RuntimeError`, then `ArmBackendError`. Rejected: `RuntimeError` for everything, because the Inc 8b session could not tell a refused enable from its own bug; one type per backend, because the session would have to know each backend.
- **D6. Protocol ranges as named constants in `backend.py`, checked by every backend.** `enable` and `command_position` raise `ValueError` for |q| > 4π, |dq| or |τ| beyond the joint's motor range (bounds inclusive), never clamping: motorbridge clamps silently beyond them (`protocol.rs`), so the backend must refuse first. They are encoding ranges, not safety limits: far above the CSV limits (0.35 rad/s, ≤ 16 N·m), so a value that reaches them means a bug upstream. The sim checks q directly; `MotorBridgeArm` (Inc 10) checks after its joint map. Rejected: CSV rows, because they are vendor protocol facts, not your safety decisions.
- **D7. What the sim leaves out** (each is checked on hardware at Gate 3 or Inc 13): gravity (`DAMP` and `TORQUE_OFF` freeze the joint instead of letting it sink or drop), inertia and overshoot, heating (temperature changes only when injected), torque from the position error (a jam does not raise torque), the 16-bit frame grid (3.835e-4 rad), per-motor frame phase, MIT reply frames, and a motor switching itself off on a fault.

Other rules: inputs are copied and never modified; `HOLD` holds the last commanded angle with zero speed and the last feed-forward (after `enable` with no command, the enable pose and feed-forward); the log records only calls the sim accepted, so a refused call leaves it unchanged; constructor and injection arguments are checked (joint outside 1-6, `count` < 1, τ or period ≤ 0, latency < 0, NaN settings: `ValueError`; bool or non-integer joint: `TypeError`).

## 4. Steps (10-25 min Each)
1. **Contract additions** (Gemini): `ArmBackendError`, the three protocol constants (read-only, with the source of section 2), the four docstrings (D5, D6).
2. **Sim core** (Gemini): `ManualClock`, `SimCommand`, the advance-to-now routine (D1-D3), `read_state`.
3. **Commands** (Gemini): `enable`, `command_position`, `stop`, the log and the test properties.
4. **Fault injection** (Gemini): the seven methods of D4; align the Inc 7 card in `../foundation.md` with D1-D7.
5. **Tests** (Claude): `tests/test_sim_arm.py`, and the D5-D6 additions in `tests/test_backend_contract.py`.
   - Contract: `isinstance(SimArm(), ArmBackend)`; unseen values before the first frame; `read_time_s` equals the clock; every age > 0; two reads within one period see the same `seq`, reads one period apart see it advance by 1.
   - Tracking (the card): reported q matches the D2 formula at each frame's sample time to 1e-12, including the latency; the sim converges to the commanded target; a planned move (`min_jerk_trajectory`) streamed at 50 Hz stays within the 0.10 rad tracking limit and settles within 0.01 rad.
   - `enable`, `command_position`, `stop`: every docstring rule of the contract; protocol bounds pass at the bound and fail just beyond, per motor type; a refused call leaves the state and the log unchanged.
   - Each fault shows up in `read_state()` (the card): 75, 90 and 125 °C on one joint only; one and two consecutive implausible readings, then clean frames; NaN; a fault flag; a jammed joint stays still while the others move; a paused motor's `seq` stops and its age passes `feedback,age_max`; a refused enable; a lost bus.

**How we prove it works:** `pytest tests/test_sim_arm.py tests/test_backend_contract.py -q`, then `pytest -q -m "not slow and not hardware"`, `ruff check .`, `ruff format --check .`, and pre-commit on the staged files.

## 5. Science-Critical
Yes. Every fault drill before Gate 2 runs on this sim. A sim that reports stale feedback as fresh, numbers frames wrongly or never shows an injected fault would let Inc 8a and 8b pass their drills with broken safety code. D6 sets the values a backend refuses. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-17, `sci-review` sub-plan mode):

Verified the motorbridge 0.6.1 protocol bounds (D6) directly against `refs/code/motorbridge` at commit `7aabc98` (`motor_vendors/robstride/src/motor.rs:18-77`: `rs-06` pmax $4\pi$, vmax $50\text{ rad/s}$, tmax $36\text{ N}\cdot\text{m}$ for joints 1–3; `rs-00` pmax $4\pi$, vmax $33\text{ rad/s}$, tmax $14\text{ N}\cdot\text{m}$ for joints 4–6), verified the exact first-order lag closed form $q(t) = q_{\text{cmd}} + (q_0 - q_{\text{cmd}})e^{-t/\tau}$ and steady-state ramp lag $\tau v = 0.05 \times 0.35 = 0.0175\text{ rad}$, confirmed no safety limits are invented or read from `robot_limits.csv`, confirmed SI units on all signatures and constants, and confirmed fail-closed error ordering (`TypeError`/`ValueError` → `RuntimeError` → `ArmBackendError`) with zero silent clamping.

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 (D1, D3, D4, lines 81–84) | Two timing edge cases in `_advance_to_now` are left implicit: (a) whether Frame `k = 0` at `t0` is sampled during `__init__` (`sample_time <= now`) or only once time advances past `t0` (`sample_time < now`), which affects fault injection called at `t = t0` right after construction; and (b) a command or fault arriving between a frame's sample time `t_sample` and its arrival time `t_sample + latency_s` must not retroactively alter that already-sampled in-flight frame. | Because Gemini builds `sim.py` and Claude writes `tests/test_sim_arm.py`, an unspecified `<=` vs `<` grid convention can cause a 1-frame mismatch on setup faults at `t0`; buffering in-flight frames sampled at `<= now` preserves true causal latency. | State the sampling boundary explicitly (recommended: sample frames at `t_sample < now` so setup faults injected at `t = t0` appear in Frame 0, and buffer any sampled frame whose `t_sample + latency_s >= now` in flight until `read_state()` sees `t_arrive < now`). |
| MINOR | §3 (D4, D5, D7, lines 51, 84–87) | Two state transitions are implicit: (a) whether `SimArm.enable(tau_ff_nm)` holds `true_q_rad` at enable time (safe even at `t = t0` before Frame 0 arrives or during an implausible reading) vs `read_state().q_rad`; and (b) after `stop(StopBehaviour.DAMP)`, `is_enabled` stays `True` (only `TORQUE_OFF` disables), reported `torque_nm` drops to `0`, and `stop()` rejects non-`StopBehaviour` with `TypeError`. | Keeps `SimArm` consistent with `ArmBackend`'s docstrings (`TORQUE_OFF` is the only disable) and prevents builder/tester disagreement on `enable()` at `t = t0` or `HOLD` after `DAMP`. | Document in `sim.py` (and `backend.py` for `stop`'s `TypeError`) that `SimArm.enable()` holds `true_q_rad`, `stop(DAMP)` keeps `is_enabled == True` with `torque_nm = 0` and frozen `true_q_rad`, and `stop(HOLD)` after `DAMP` holds the current `true_q_rad` with the last feed-forward (or 0 if cleared). |
| MINOR | §3 (D4, line 89) | Constructor and injector argument rules leave a few edge types unspecified: `SimArm(q_rad=...)` finiteness / protocol-range check via `checked_joint_array`; `inject_implausible` allowing `NaN`/`inf` for `offset_rad` (exception to "NaN settings: `ValueError`"); `set_fault_flags` requiring `int` (not `bool`); `set_jammed`/`set_feedback_paused` requiring `bool`; `ManualClock` rejecting `bool`/non-real (`TypeError`) and non-finite/`dt_s < 0` (`ValueError`). | Matches the repo's strict D5-style `TypeError` vs `ValueError` convention (`checked_joint_array`, no `bool`-as-`int` leakage) so builder and tester agree on every invalid-input test. | Apply `checked_joint_array` + finiteness (+ protocol range) to `SimArm(q_rad=...)`, allow `NaN`/finite `offset_rad` in `inject_implausible`, reject `bool` in `set_fault_flags` and `ManualClock`, and require `bool` in `set_jammed`/`set_feedback_paused`. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 3 MINOR — D1–D7 are scientifically sound and verified against `motorbridge@7aabc98`; ready for human approval.)*

## 6. Risks
- **Passing on the sim proves the logic, not the arm** (D2, D7). Tracking, settling and the drop on torque off are measured at Gate 3 and Inc 13.
- **Two clocks.** If Inc 8a times its loop with `time.monotonic` while the sim uses a `ManualClock`, ages and speeds are wrong without any error. Inc 8a's sub-plan must take the clock as an argument.
- **Missed frames.** A test that reads less often than once per frame can miss an injected bad reading and pass for the wrong reason.
- **Protocol ranges** are taken from motorbridge's source (D6), which corrected them before; they match its 0.6.1 encoding, the one that matters for clamping.
- **Stop conditions:** you reject D5 (the session then needs another way to tell a refused enable from a bug), or D2 (the tracking model then needs data we do not have before Inc 13).

## 7. Questions for Claude
(Left empty; the implementer fills it.)
