# Step 5c: Safety gate, measured-speed watch

- **Master plan:** `../foundation.md` (Inc 5c; split from 5b on 2026-12-17; question 10)
- **Progress and approval:** `./progress.md`
- **Estimated session:** build about 30 min (Claude) plus your CSV edit about 5 min; tests about 40 min (Gemini), a separate session

## 0. Handoff
- **Build:** `Claude` (Opus, xhigh) · **CSV row and commit:** you (step 3) · **Tests:** `Gemini` (Hydrogen at High)
- **Branch:** `sci-foundation` (the plan's only branch)
- **Read first:** this file; `./progress.md` (the Inc 5b entry); `../foundation.md` question 10 and section 6 (joint speed, plausibility); `./05b-check-state.md` D3, D4 and D7; `src/hivelab/safety/feedback.py` (`check_state`); `src/hivelab/safety/limits.py`; `../../../notebooks/speed-max-2026-12-17/README.md` (the evidence for the value).
- **Prompts, in order** (you paste each to the named model; one model works on the branch at a time):
  1. To Gemini (Neon at High): `Pre-check docs/plans/foundation/05c-speed-watch.md with sci-review (sub-plan mode).`
  2. To Claude, after your approval: `Build docs/plans/foundation/05c-speed-watch.md following plan-roadmap Mode 4. Stop before committing (step 3).`
  3. You: the CSV row and the commit (step 3).
  4. To Gemini (Hydrogen at High): `Test docs/plans/foundation/05c-speed-watch.md following plan-roadmap Mode 4 (tests).`
  5. To Gemini (Neon at High): `Run sci-review on step 05c of docs/plans/foundation.md (the step's commits in progress.md).`

## 1. Goal
Stop the arm when a joint moves faster than any correct move can, as it would when falling or running away. Measured speed is the change in angle between two good frames over the true time between them. Until now nothing watched it: a fall that moves less than `feedback,jump_max` per frame (1.25 rad/s at 50 Hz) was caught only by the tracking check. Gate 2, and any powered motion, need this step done.

## 2. Known Answers Needed
- **Builds on:** `check_state` and `FeedbackHistory` (`feedback.py`, `da61232`, `5b72fe4`). The history already stores each motor's last good frame time (`last_good_frame_time_s`, 5b D3) for this step, so neither the history nor `start_feedback` changes.
- **New row, written by you (step 3):** `feedback,speed_max` = 0.5 rad/s, your decision of 2026-12-17: provisional, locked at Inc 13 from the measured speed of correct powered moves. Evidence: `notebooks/speed-max-2026-12-17/README.md`. Simulated correct moves read at most 0.454 rad/s, with the 16-bit decode and an assumed 1 ms of frame-time jitter. At 0.5 rad/s, the worst tool shift before a fall is stopped falls from 132 mm (no speed watch) to 82 mm.
- **Values:** all from `load_limits()`; no test writes a limit as a literal. Also used: `feedback,jump_max` (0.025 rad), `feedback,bad_in_a_row_max` (1) and `jointN,velocity_max` (0.35 rad/s).

## 3. Design Decisions and Scope

**Files.**
- `src/hivelab/safety/limits.py`: the row, its field `feedback_speed_max_rad_s` (float, unit `rad/s`), strictly positive, and one contradiction (D1). About 8 lines.
- `src/hivelab/safety/feedback.py`: in `check_state`, the frame-time check (D4) and the speed check (D2, D3) on each new frame; the module and `check_state` docstrings. About 25 lines, of which about 12 are logic.
- `tests/test_limits.py`: the CSV row count, 71 → 72, and the key in `_SCALAR_KEY_TO_FIELD`. Claude changes these in the build, with your approval of this sub-plan, so that your commit is green (as in 5b).
- Documents: the Inc 5c card and section 6 (joint speed) of `../foundation.md` aligned with the decisions; ADR-0006's speed-watch line gives the value. Question 10 already records your decision (this sub-plan's commit).

**No signature changes.** `check_state(state, history, limits, *, parking=False)` and `start_feedback(readings, limits)` keep their signatures and return types.

**Decisions (for your approval).**
- **D1. One row for all six joints, above every joint speed cap.** `feedback,speed_max` = 0.5 rad/s, unit `rad/s`, field `feedback_speed_max_rad_s`. The loader refuses a value that is not strictly above every `jointN,velocity_max`. The planner runs the binding joint at exactly its cap, so a watch at or below the cap would stop correct moves (question 10). Rejected: one row per joint. The speed caps are the same on every joint, and the evidence does not differ by joint.
- **D2. Speed between good frames, over their true frame times.** For a new frame with finite values:

  `speed = |q_new − last_good_q| / (frame_time_new − last_good_frame_time)`, where frame time = `read_time_s − age_s` (5b D3).

  The comparison is with the last good frame, as for the jump (5b D4). A skipped or bad frame therefore widens the interval rather than inflating the speed: after one lost reply, the speed is the change over 40 ms divided by 40 ms. A speed exactly equal to `feedback_speed_max_rad_s` passes (inclusive, as everywhere in the gate). The computation uses Python floats, as the jump does (5b follow-up). The jump check stays as built. A frame can fail both checks, and the reason then lists both.
- **D3. An overspeed frame is a bad frame (Claude's recommendation).** It is counted, none of its values are used, and it gives a warning. With `feedback,bad_in_a_row_max` = 1, the second bad frame in a row raises `STOP_AND_ALERT` (5b D4), so a real fall stops the arm one frame later than option (b) would.
  - Why: no single reading ever stops the arm (Gate 1 H2), and a single late frame can look like overspeed. If a frame arrives 6 ms late and the next one on time, the interval between them is 14 ms instead of 20. A joint moving at the 0.35 rad/s cap then reads 0.35 × 20 / 14 = 0.5 rad/s. The frame after that is compared with the last good frame over 40 ms, so one late frame gives one warning, never a stop. The cost is small: at 0.5 rad/s the worst tool shift is 82 mm under either rule as modelled, and 81 mm against 80 mm with falls 4× slower (evidence README, table B).
  - Consequence: at 20 ms intervals, 0.5 rad/s flags any step above 0.01 rad. That is tighter than `jump_max` (0.025 rad), so glitches between 0.01 and 0.025 rad, which pass 5b, now count as bad frames.
  - Alternative (b): a single overspeed frame raises `STOP_AND_ALERT` at once. Detection would be 20 ms earlier, but one late frame at full speed would stop a correct move.
- **D4. A new frame must be later than the last good one, else `STOP_AND_ALERT`.** If a frame has a higher sequence number but a frame time at or before the last good frame time, the backend contract is broken: frames are numbered in the order they arrive. So the fault is in the backend or the clock, not a noisy reading. It is treated like a sequence number going backwards (5b D4): a fault, and the frame is not judged further, so no division by zero or by a negative interval ever happens. Alternative: count it as a bad frame. One such frame would then be only a warning, although the timing it reports is impossible.
- **D5. `start_feedback` is unchanged.** Before `enable()`, its span check (all startup angles within `jump_max`) already bounds motion. The history starts from the latest startup frame and its frame time, so the first `check_state` call measures speed from that frame. Rejected: a speed check between startup readings. It would add a second rule to the consensus with no added protection, since torque is off then.

**Out of scope:** speed in `hivelab mirror` (Inc 9 shows flags only); a SimArm fall injector (the tests use crafted readings: `SimArm` follows a first-order lag and cannot fall, Inc 7 D7); the value at Inc 13.

**Edge cases and fail-closed rules.**
- Non-finite values: the frame is already bad (5b); speed is not computed.
- A dropout: lost replies do not raise the measured speed, because it is the mean over the gap. The jump check still sets the longest dropout tolerated while moving: 3 lost replies at full speed (section 6). 5c does not change that.
- A repeated frame (same sequence number) is not judged again (5b D4), so its speed is never computed twice.
- `parking=True` does not affect the speed watch: a park is a move like any other.

## 4. Steps (10-25 min Each)
1. **The row in the loader** (Claude, D1, about 10 min): in `limits.py`, the row in `_SCALAR_ROWS`, the field, `_POSITIVE_FIELDS`, and the contradiction "`feedback_speed_max_rad_s` must be above every `joint_velocity_max_rad_s`", which names both values. In `tests/test_limits.py`: 71 → 72 and the key.
2. **The watch in `check_state`** (Claude, D2-D4, about 20 min): in the new-frame branch, after the finiteness and jump checks, the frame-time check (D4), then the speed check (D2). The speed reason states the speed, the angle change, the interval and the field, for example `q_rad 0.015625 rad moved 0.015625 rad in 0.015625 s since the last good frame: 1.0 rad/s, above feedback_speed_max_rad_s 0.5` (`repr` numbers, ASCII units, as in 5b). Align the Inc 5c card, section 6 of `foundation.md` and ADR-0006.
   - Builder sanity run (not a test), with a scratch copy of the CSV that holds the row: stream the 5b sanity move on `SimArm` (clock half a frame period off the grid); it never raises and `bad_total` stays 0. Then run each crafted case of step 4.
   - Stop before committing.
3. **The CSV row and the commit** (you, about 5 min): add this line at the end of `tests/known_answers/robot_limits.csv`, and end the file with a newline (5b sci-review MINOR 5):

   ```
   feedback,speed_max,0.5,0,rad/s,human decision 2026-12-17 (question 10 option (b) of 2026-12-16): provisional; the highest measured joint speed a correct move may show; simulated correct moves read at most 0.454 rad/s with the 16-bit decode and 1 ms of frame-time jitter (notebooks/speed-max-2026-12-17); lock at Inc 13 from the measured speed of correct powered moves,JFA,2026-12-17
   ```

   The `source` cell has no comma (the file is not quoted). Run `pytest -q -m "not slow and not hardware"`, then commit Claude's files and the row together with `$env:ALLOW_KNOWN_ANSWERS = "1"`, then `Remove-Item Env:ALLOW_KNOWN_ANSWERS`. The loader refuses an unknown row, and the build fails without this one, so the row and the code land in one commit.
4. **Tests** (Gemini, about 40 min): add to `tests/test_feedback.py` and `tests/test_limits.py`. Every limit comes from `load_limits()`, moved with `dataclasses.replace` where a case needs it. For exact boundaries, use a last good angle of 0.0 and frame-time intervals that are powers of two, such as 1/32 s. Then `speed_max × interval` and the division back are exact in binary, whatever the row's value.
   - **Boundary:** a change of `speed_max × dt` passes; one `nextafter` above is a bad frame (a warning naming `feedback_speed_max_rad_s`, `bad_total` 1, last good angle unchanged). Check first that `speed_max × dt` is within `jump_max`, so that only the speed check decides.
   - **Two in a row:** two overspeed frames in a row on one motor raise `STOP_AND_ALERT`; one overspeed frame followed by a frame within speed of the last good one is a warning only.
   - **True interval:** after one skipped frame, a change of 1.5 × `speed_max × dt` over 2 × dt passes; the same change over dt alone is bad. After a bad frame (a jump), the next frame's speed is measured from the last good frame and its frame time.
   - **Frame time, not read time:** two readings whose read times are dt apart but whose frame times are 2 × dt apart (the ages differ) give the speed over 2 × dt.
   - **Not later (D4):** a higher sequence number with a frame time equal to the last good one, or earlier, raises `STOP_AND_ALERT`, and the reason says the frame is not later.
   - **Below `jump_max`:** a step between `speed_max × CONTROL_PERIOD_S` and `jump_max` over one period is now a bad frame (assert first that the first bound is below the second).
   - **Start:** after `start_feedback`, the first `check_state` frame is measured from the latest startup frame time.
   - **`parking=True`:** the same speed results.
   - **With `SimArm`:** the 5b streamed planned move, with the real limits, never raises and `bad_total` stays 0. `inject_implausible` with an offset halfway between `speed_max × CONTROL_PERIOD_S` and `jump_max`, count 1, gives one warning naming `feedback_speed_max_rad_s`. Drill clocks start half a frame period off the grid.
   - **`test_limits.py`:** the row loads as a float equal to the CSV value. These are each refused: a value equal to the largest `velocity_max`, one below it, 0, a negative value, and a wrong unit (`deg/s`).

**How we prove it works:** `pytest tests/test_feedback.py tests/test_limits.py -q` passes; `pytest -q -m "not slow and not hardware"` passes with the previous 753 tests plus the new ones (2 skipped as before); `ruff check .` and `ruff format --check .` are clean; pre-commit passes on the staged files.

## 5. Science-Critical
Yes. This check decides when a fast-moving joint stops the arm. A wrong interval (read time instead of frame time, the last frame instead of the last good one) would either let a fall run further or stop correct moves. Branch `sci-foundation`.

**Pre-check** (Gemini, 2026-12-17, `sci-review` sub-plan mode):

Verified all cited existing limits against `tests/known_answers/robot_limits.csv` (`feedback,jump_max` = 0.025 rad, `feedback,bad_in_a_row_max` = 1, `jointN,velocity_max` = 0.35 rad/s) and verified the proposed `feedback,speed_max` = 0.5 rad/s row traces directly to your 2026-12-17 decision in `foundation.md` question 10 and the reproducible evidence in `notebooks/speed-max-2026-12-17/README.md` (seed 7; simulated peak 0.454 rad/s with 16-bit decode + 1 ms jitter; worst tool shift 132 mm → 82 mm; provisional, locked at Inc 13). Zero invented values. Confirmed SI units (`rad/s`, `s`, `rad`) throughout, strict `feedback_speed_max_rad_s > max(joint_velocity_max_rad_s)` contradiction check, fail-closed handling (inclusive bound, true frame-time intervals from last good frame, D4 non-advancing frame time raises `STOP_AND_ALERT`, `parking=True` leaves speed watch active), separation of builder (Claude) and tester (Gemini), and clean single-session scope (~35 changed lines of code).

| Severity | Section | Issue | Why it matters | Suggested fix |
| --- | --- | --- | --- | --- |
| MINOR | §3 D4 & §4.2 (lines 47, 60) | D4 says a non-advancing frame time is "treated like a sequence number going backwards (5b D4): a fault, and the frame is not judged further", whereas §4.2 places the frame-time check *after* the finiteness and jump checks. Also, when `state.age_s[k]` is `NaN` or `inf` (already caught by `_age_problem`), `frame_time_new = read_time_s - age_s` is `NaN` or `-inf`, which could emit a spurious "not later" fault on `age_s = inf` or propagate `NaN` into the speed division on `age_s = NaN`. | Keeps failure reasons clean and prevents `NaN`/`-inf` frame times from leaking into D4 or D2 when age already failed. | Place the D4 frame-time check right after `seq > last_seq` (before finiteness/jump, matching `seq < last_seq`), guarded by `math.isfinite(frame_time_new)`; skip the speed computation whenever `frame_time_new` is non-finite. |
| MINOR | §4.4 (lines 71–79) | §3 D2 requires that a frame exceeding both `jump_max` and `speed_max` lists *both* reasons (while counting as 1 bad frame, not 2), but Step 4 does not list a test case for a combined jump + overspeed frame. | Without a test checking both field names in one warning and `bad_total == 1`, a refactor that short-circuits speed on a jump (or increments `bad_total` twice) would go undetected. | Add a Step 4 test case where one frame exceeds both `jump_max` and `speed_max`, asserting one warning containing both field names and `bad_total == 1`. |
| MINOR | §4.4 (line 80) | Testing `feedback,speed_max` equal to or below the largest `velocity_max` on the real CSV (where all 6 joints share `0.35 rad/s`) would pass even if the loader only checked `joint1`. | Ensures the contradiction check inspects all six `jointN,velocity_max` entries. | Add a `dataclasses.replace` case in `test_limits.py` where only one non-first joint (e.g., `joint4`) has `velocity_max >= feedback_speed_max_rad_s` and verify `ValueError`. |

**Verdict: PASS** *(0 BLOCKER, 0 MAJOR, 3 MINOR — scientifically sound, fail-closed, zero invented limits; ready for human approval on D1–D5 and Step 3 CSV row.)*

## 6. Risks
- **Silent wrong answers:** speed measured from the previous frame rather than the last good one, over the read time rather than the frame time, or with an exclusive bound. Each has its own test in step 4.
- **Real frame-time jitter is unknown.** If it is larger than the assumed 1 ms, correct full-speed moves will log speed warnings. One late frame gives one warning (D3). Two warnings in a row would need two short intervals in a row, which a single late frame cannot produce, but frames delivered in bunches could. Gate 3 measures the jitter, and Inc 13 locks the value.
- **Frame time is the host's arrival time, not the motor's sample time.** The speed error comes from changes in latency, not from loop timing: if the loop runs late, the motor's angle also changes over the longer time. Note for Inc 10: take `read_time_s` and the ages at the same instant, otherwise the offset between them enters every interval.
- **What the evidence does not cover:** overshoot on hardware (`SimArm` cannot overshoot); falls with a payload, which are faster; several joints falling at once; the whole arm rather than the tool point. See the evidence README, "Limits".
- **Stop conditions:** a test needs a value that is not in the CSV; a crafted reading cannot reach a case D2-D4 describe.

## 7. Questions for Claude

## Review notes

- **R1 (2026-12-17 — D3):** Option (a) chosen — an overspeed frame is counted as a bad frame (1 warning, discarded whole; 2nd bad frame in a row raises `STOP_AND_ALERT`).
- **R2 (2026-12-17 — Approval):** Approved D1–D5 (with `feedback,speed_max = 0.5 rad/s` added in Step 3 CSV edit) and all three `sci-review` pre-check minor notes (`6d6bb7e`); ready for Claude to build Steps 1–2 and stop before committing (Step 3).
