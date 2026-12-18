# Step 06: Trajectory

- **Master plan:** `../foundation.md` (Inc 6)
- **Progress and approval:** `./progress.md`
- **Estimated session:** 75-90 min (build about 40 min, tests about 45 min)

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file, `./progress.md`, `../foundation.md` section 6 (joint speed and acceleration, tool speed) and Inc 6 and 8a; `src/hivelab/safety/gate.py` (`check_waypoint`, `tool_speed_m_s`); `src/hivelab/safety/limits.py`.
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/06-trajectory.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/06-trajectory.md following plan-roadmap Mode 4.`
  3. To Gemini (Hydrogen at High): `Test docs/plans/foundation/06-trajectory.md following plan-roadmap Mode 4 (tests).`
  4. To Gemini (Neon at High): `Run sci-review on step 06 of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Plan the fastest smooth joint move from one pose to another that keeps every joint speed, joint acceleration and tool speed within `robot_limits.csv`. Its 50 Hz waypoints then pass the safety gate by construction, so Inc 8a can check them and stream them.

## 2. Known Answers Needed
- Builds on Inc 4 (`RobotLimits`: `velocity_max_rad_s`, `acceleration_max_rad_s2`, `tcp_speed_max_m_s`) and Inc 5a (`tool_speed_m_s`, `check_waypoint`; `6ff57a5`).
- No new reference values. The minimum-jerk profile is s(τ) = 10τ³ − 15τ⁴ + 6τ⁵ for τ = t/T in [0, 1] (Flash and Hogan 1985, *J. Neurosci.* 5(7):1688-1703). Its peaks follow from the polynomial: speed s′(1/2) = 15/8 = 1.875; acceleration |s″| = 10/√3 ≈ 5.7735 at τ = 1/2 ± √3/6. The card's 5.774 is this number rounded up.
- Checked by the planner on 2026-12-16 (facts for the design, not reference values), with the real limits (0.35 rad/s and 0.50 rad/s² on every joint, 0.25 m/s at the tool):
  - A move is acceleration-bound when its largest joint change is under (10/√3)·v²/((15/8)²·a) = 0.402 rad.
  - 200 moves between random poses that pass `check_target` (NumPy `default_rng(1)`): joint speed sets the duration in 199, the tool cap in 1; median 11.6 s, longest 22.9 s. Local moves of up to ±0.3 rad per joint: 99 of 100 acceleration-bound. Moves of up to ±1 rad: 94 velocity-bound, 2 acceleration-bound, 4 tool-bound.
  - On the tool-bound moves, the peak tool speed sampled every 0.2 ms exceeds the largest 20 ms chord speed by at most 2.75e-4 (0.03%), in a 1.8 s move.
  - 61 of the 200 straight joint paths left the workspace somewhere between two passing poses.
  - One `tool_speed_m_s` call costs about 106 µs on the Windows laptop.
- Correction to `foundation.md` section 6 (for your review): it says the tool cap "is the binding limit for most multi-joint moves", reasoning from every joint at 0.35 rad/s at once. In a synchronized straight-line move only the joint with the largest change reaches its cap, and the tool cap set the duration in 1-4% of moves. Step 2 below corrects the sentence if you agree.

## 3. Design Decisions and Scope

Files:
- `src/hivelab/motion/__init__.py` (empty) and `src/hivelab/motion/trajectory.py` (about 150-180 lines with docstrings).
- `docs/plans/foundation.md`: the Inc 6 card and the section 6 sentence above (same commit).

Public interface of `hivelab.motion.trajectory` (SI units; joints 1-6):
```python
CONTROL_PERIOD_S = 0.02  # 50 Hz streaming: ADR-0006 design constant, not a CSV row


def min_jerk_trajectory(
    q_start_rad: np.ndarray, q_goal_rad: np.ndarray, limits: RobotLimits
) -> tuple[np.ndarray, np.ndarray]: ...  # (q_rad, dq_rad_s), each (N, 6), read-only
```

Waypoint i (i = 1..N) is at t = i·dt: q_i = q_start + Δq·s(i/N) and dq_i = Δq·s′(i/N)/T, with T = N·dt. The start is not a waypoint: the arm is already there, and Inc 8a checks waypoint 1 against (q_start, 0).

Decisions (**for your approval**):
- **D1. Joint durations from the exact peaks, joint by joint.** N is the smallest whole number of cycles for which every joint k keeps (15/8)·|Δq_k|/T ≤ v_k and (10/√3)·|Δq_k|/T² ≤ a_k (with D3's guard). Each sampled value the gate checks is at most these peaks: the commanded speed is the profile at one instant, the step speed and the acceleration are averages over one cycle (mean-value theorem). So every waypoint passes the joint checks. Rejected: one speed for all joints, as in the prior art (`rebot-phone-teleop` `trajectory()`), which ignores per-joint caps; its 0.2 s minimum duration, which no limit asks for; and its sample spacing of duration/count, which is not exactly 20 ms.
- **D2. Tool duration from the gate's own check.** No formula gives the peak tool speed along a joint path. So, if the joint duration leaves any 20 ms chord speed (`tool_speed_m_s` between consecutive waypoints, from q_start on) above `tcp_speed_max_m_s`, N grows until none does. It first grows by the 1/T scaling the card describes (N × peak / cap), then one cycle at a time, and steps back while one cycle fewer would also pass. The planner compares exactly the numbers the gate will compute, so the waypoints pass the gate's tool check. Rejected: sub-sampling the path (for example every 4 ms) to approach the true peak. On the tool-bound moves the true peak was at most 0.03% above the 20 ms chord peak (section 2), the size D4 accepted in step 5a, and sub-sampling costs five to ten times more planning time.
- **D3. A floating-point guard of 1e-9 on the joint caps.** The joint peaks are planned at most cap × (1 − 1e-9): 3.5e-10 rad/s under 0.35 rad/s. Without it, a move whose peak lands exactly on a cap (for example a test built that way) could compute a sampled speed one rounding step above the inclusive bound, and Inc 8a would refuse a correct move. The guard only makes the move at most one cycle slower; no limit changes. The tool check needs no guard (D2 compares the gate's own numbers). Rejected: the planner calling `check_waypoint` and adding cycles until it passes, which never ends when the goal itself is out of limits.
- **D4. The planner plans; the gate refuses.** `min_jerk_trajectory` does not check targets or the workspace. Inc 8a runs `check_waypoint` on every waypoint before moving and refuses with `REFUSED`. The gate stays the only place that refuses a command. A straight joint path between two passing poses often leaves the workspace (61 of 200, section 2); that move is refused, and M1's test moves are chosen inside the workspace (IK and path planning come after M1). Rejected: target checks inside the planner, which would need its own fault classes.
- **D5. Output.** Two read-only arrays (q_rad, dq_rad_s), each of shape (N, 6), with N = 0 when q_goal equals q_start exactly. The last waypoint is exactly q_goal with dq exactly 0, set directly rather than computed (q_start + Δq may differ from q_goal in the last digit). A malformed call (wrong shape, bool or non-numeric values, NaN or inf) raises `ValueError` or `TypeError`, as the model functions do. Rejected: a trajectory class, which Inc 8a does not need.

Other decisions:
- **`CONTROL_PERIOD_S` lives here.** The first module that needs the 50 Hz period defines it; Inc 7 and 8a import it.
- **Inputs are never modified**, and no limit is written in this module.

## 4. Steps (10-25 min Each)
1. **Write `trajectory.py`** (Claude): `CONTROL_PERIOD_S`, the profile and its derivative, the joint duration (D1, D3), the tool search (D2), `min_jerk_trajectory`, input checks, NumPy-style docstrings with units and the Flash and Hogan source.
2. **Align `foundation.md`** (Claude): the Inc 6 card states D1-D5 and the exact constant 10/√3; section 6's tool-speed sentence is corrected (section 2) if you agree.
3. **Tests** (Gemini), in `tests/test_trajectory.py`. Limits come only from `load_limits()`; moved limits come from `dataclasses.replace`.
   - Shapes (N, 6), read-only outputs, inputs unchanged; the last q equals q_goal exactly and the last dq is exactly 0.
   - Profile: q_i and dq_i match the formulas above to 1e-12; for even N the middle waypoint is the midpoint and its dq is (15/8)·Δq/T.
   - Every waypoint passes `check_waypoint` (from (q_start, 0)) for seeded moves whose waypoints all pass `check_target`, including at least one velocity-bound, one acceleration-bound and one tool-bound move (force the last with a lower `tcp_speed_max_m_s` if the search finds none).
   - Minimal N, one case per binding cap: with N − 1 cycles, a joint peak exceeds cap × (1 − 1e-9), or a 20 ms chord speed of the N − 1 waypoints exceeds `tcp_speed_max_m_s`.
   - Per-joint caps: with one joint's `velocity_max_rad_s` lowered via `replace`, that joint sets N even when another joint moves further.
   - The guard: a move built so that its speed peak lands exactly on the cap at n cycles plans n + 1 cycles, and every waypoint passes.
   - q_goal equal to q_start gives two (0, 6) arrays; a wrong shape raises `ValueError`; a bool or string array raises `TypeError`; NaN or inf raises `ValueError`.

**How we prove it works:** `pytest tests/test_trajectory.py -q` (all pass), then `pytest -q -m "not slow and not hardware"`, `ruff check .`, `ruff format --check .` (it also formats the Python block in this file), and pre-commit on the staged files.

## 5. Science-Critical
Yes. The trajectory sets every joint speed, acceleration and tool speed the arm is commanded to (AGENTS.md: speeds are sci-). A wrong peak constant, a duration rounded down or a tool speed measured differently from the gate would make Inc 8a refuse correct moves, or would plan moves faster than the limits intend. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-16, `sci-review` sub-plan mode):

Verified the minimum-jerk profile $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ (Flash & Hogan 1985, *J. Neurosci.* 5(7):1688–1703) and its exact analytic peaks ($s'(1/2) = 15/8 = 1.875$, $|s''(1/2 \pm \sqrt{3}/6)| = 10/\sqrt{3} \approx 5.7735027$), the acceleration-to-velocity crossover ($|\Delta q| = (10/\sqrt{3})\,v^2 / ((15/8)^2 a) = 0.402\text{ rad}$ at $0.35\text{ rad/s}$ and $0.50\text{ rad/s}^2$), the Mean-Value Theorem guarantee for sampled step speeds and accelerations, D3's $10^{-9}$ guard ($3.5 \times 10^{-10}\text{ rad/s}$, well above float64 rounding error $\lesssim 5 \times 10^{-14}\text{ rad/s}$), and the `foundation.md` section 6 correction (in a synchronized straight-line move only the largest-change joint reaches its cap, so the tool cap binds in ~1–4% of moves rather than most). Every limit comes from `RobotLimits` / `tests/known_answers/robot_limits.csv`, and all signatures carry SI units.

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 (D2 & D5, lines 51, 54) | D2 does not explicitly state two invariants of the tool-speed search: (a) the step-back loop must stop at `N > N_joint`, and (b) candidate trajectories evaluated by `tool_speed_m_s` must use the exact D5 waypoint builder (last point set directly to `q_goal`, first step from `q_start`). Also, doing the `1/T` jump only once before stepping `+1` at a time can climb linearly if `N_joint` is very small (e.g. `N_joint = 1` with a tightened `tcp_speed_max_m_s` in a test, where the peak jumps by ~1.875× once `N >= 2`). | Evaluating slightly different endpoints than the returned array could break bit-for-bit agreement with `check_waypoint`; bounding step-back by `N > N_joint` prevents accidentally dropping below joint limits; repeating `N = max(N + 1, ceil(N * peak / cap))` inside the `while` loop converges in 1–2 steps even from `N_joint = 1`. | In `trajectory.py`, evaluate D2 on the exact waypoint builder (including `q[-1] = q_goal`), use `N = max(N + 1, math.ceil(N * peak / cap))` while `peak > cap`, and bound the step-back loop with `while N > N_joint`. |
| MINOR | §3 (D5, line 54) | `limits` is not explicitly mentioned in the malformed-call checks (`ValueError`/`TypeError`), and the `N = 1` single-cycle edge case (tiny non-zero `Δq`) is not explicitly listed in §4 tests. | Consistent with D5 and step 05a, a bad `limits` object should fail cleanly with `TypeError` up front; testing `N = 1` verifies there is no off-by-one or division-by-zero when the only waypoint is `(q_goal, 0)`. | Check `isinstance(limits, RobotLimits)` in `min_jerk_trajectory`, and add a tiny-move `N = 1` test (and a bad-`limits` `TypeError` test) in `tests/test_trajectory.py`. |
| MINOR | §4 (lines 67–69) | The guard test (`n -> n + 1`) and minimal-`N` tests do not explicitly mention negative joint displacements (`Δq < 0`) or an acceleration-bound exact-cap guard case. | Ensures sign symmetry (`abs(Δq)`) and verifies the `1 - 1e-9` guard applies equally to both velocity and acceleration bounds. | Include negative `Δq` in profile/`check_waypoint` tests and test the `1e-9` guard on both a speed-bound and an acceleration-bound exact-cap move in `tests/test_trajectory.py`. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 3 MINOR — D1–D5 and the `foundation.md` section 6 correction are scientifically sound; ready for human approval.)*

## 6. Risks
- **Planning time.** One tool evaluation costs about N × 106 µs: about 0.12 s for the longest move seen (1,143 cycles), and two to four evaluations when the tool binds. Inc 8a must plan before it starts streaming, never inside the 50 Hz loop.
- **The true tool speed between waypoints** exceeds the 20 ms chord speed by at most 0.03% in the planner check (D2). This is the D4 approximation the gate already makes.
- **The model.** Tool speed uses the URDF's TCP, measured only at Gate 3.
- **Slow moves.** With 0.35 rad/s on every joint, large moves take 10-20 s. This follows from your limits; it is not a planner choice.
- **Stop conditions:** you reject D2 (the tool timing then needs another method); or you reject D4 (the planner then needs fault classes).

## 7. Questions for Claude
(Left empty; the implementer fills it.)
