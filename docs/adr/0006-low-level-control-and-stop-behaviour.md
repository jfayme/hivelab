# ADR-0006: Low-level control and stop behaviour

**Status:** Accepted (2026-12-15); amended 2026-12-16 (fault class `REFUSED`, step 05a D2)

## Context

The reBot B601-RS uses RobStride RS06 motors on joints 1-3 (rated 11 N·m, peak 36 N·m) and RS00 motors on joints 4-6 (rated 5 N·m, peak 14 N·m) on a 1 Mbit/s CAN bus. In MIT mode the motor enforces no speed limit and computes torque from position, velocity, and feed-forward terms; commanding zero velocity brakes every move by `kd × speed` (up to 1.75 N·m on joints 2-3 at 0.35 rad/s). Motor speed register `mechVel` (`0x701A`) is off by 2.6-4.8× with an inconsistent sign, so it cannot be trusted. Parameter `0x7019` reads produced one corrupted reading in about 1,900 (on 2026-12-11, J5 read 1.7e-18 rad while sitting at 0.0425 rad, with exit code 0), while `motorbridge`'s `get_state_snapshot()` is refreshed only by status frames (MIT replies or communication type 24 active-report frames, 16-bit over ±4π rad with step 3.835e-4 rad; `request_feedback()` is a no-op for RobStride). Motors cut out in hardware at 145 °C and ship with `canTimeout` (`0x7028`) = 0.

## Options considered

- **50 Hz MIT streaming with velocity and gravity feed-forward, status-frame feedback (active report with torque off), and two-layer fault response:** Checks every 20 ms waypoint at the gate, eliminates damper drag and static sag, and uses one unified `read_state()` path across M0 and M1.
- **Motor-side position profiles (PP/CSP mode with `vlim`):** Robust to PC timing jitter, but the safety gate cannot check the path between waypoints. Kept as the documented fallback if M0 (Gate 3) or Inc 13 show too much timing jitter on Ubuntu.
- **Polling parameter `0x7019` with torque off:** Splits M0 and M1 into two different read paths (different frame format, decoder, sequence number, and age). Kept as the fallback if Gate 3 finds active report persists across a power cycle or is treated as a parameter write.
- **Time-scaled `jump_max` threshold:** Considered and rejected (2026-12-15) because it would only change the fault label for gaps over 71 ms from "implausible" to "stale" while failing closed either way.

## Decision

- **50 Hz MIT control with velocity and gravity feed-forward:** Stream MIT targets at **50 Hz** (design constant, not a CSV row) using human gains (`kp`: 50/100/100/40/40/40 N·m/rad; `kd`: 3/5/5/3/2/2 N·m·s/rad). Every command carries planned position `q`, **velocity feed-forward `dq`**, and **100% Pinocchio gravity feed-forward `g(q)` computed at the commanded `q`** (never measured `q`, keeping sensor noise out of torque) and checked against per-joint `gravity_ff_max` caps (12/16/12/4/4/4 N·m; never clamped). On 6.3% of passing poses the empty arm needs more than the RS06's 11 N·m rated torque on joint 2 (up to 14.2 N·m), which the temperature ladder covers.
- **Status-frame feedback and plausibility checks:**
  - Read state via `get_state_snapshot()` polled by a background thread, fed by MIT replies while powered and by **active-report frames** with torque off (runtime command switched on when the bus opens and off when it closes, writing no parameter and nothing to flash, using the existing `EPScan_time` `0x7026` period).
  - Compute measured speed from successive good angles over the **true elapsed time** between their frame times (`read_time_s - age_s`), never from register `0x701A`. The watch threshold is its own row, **`feedback,speed_max` = 0.5 rad/s** (question 10: the row decided 2026-12-16, the value 2026-12-17; provisional, locked at Inc 13 from correct powered moves), strictly above every joint speed cap. An overspeed frame is a bad frame, like a jump; a new frame whose frame time is not later than the last good one is a fault (Inc 5c, built 2026-12-17; moved from Inc 5b to 5c that day).
  - Check per-motor `feedback,age_max` (0.10 s provisional; locked at Gate 3 to `max(0.10 s, 3 × p99)` and re-checked in Inc 13 stage 1), finite values, sequence numbers (unchanged governed by age; backwards is a fault), and a **fixed `feedback,jump_max` = 0.025 rad** (Gate 1 H2: ~3.6× the max 0.007 rad/cycle step, catching the 0.0425 rad glitch). One bad reading is counted, logged, and skipped; two in a row stop motion as stale. The encoder-grid check applies only to `0x7019` reads and is not implemented for 16-bit status frames. Before `enable()`, a **3-sample startup consensus** requires three distinct sequence numbers agreeing within `jump_max`. `hivelab mirror` displays these flags without stopping.
  - Fault on tracking error exceeding `0.10 rad` beyond the grace window (`tracking,grace_s` = 0.10 s, 5 cycles at 50 Hz); settle tolerance is `0.01 rad`.
- **Temperature ladder:** 75 °C warn; 90 °C park and cool (`SAFE_PARK`); 125 °C **torque off** (its own action, not `fault,stop_behaviour`); resume only at ≤ 60 °C (`motor,temperature_resume`) after explicit human confirmation. In chemistry runs, also compare against the lowest solvent auto-ignition temperature.
- **Two-layer fault response:**
  - **Layer 1 (`fault,stop_behaviour = hold`):** On any fault or signal flag, the motion loop holds the **last commanded** target, never live feedback.
  - **Layer 2 (`ArmController` session: `IDLE`, `MOVING`, `HOLDING`, `LATCHED`):**
    1. In `HOLDING`, continues sending the last commanded target at 50 Hz (keeping feedback fresh) and checking age, plausibility, and temperature; holding longer than 60 s raises an alert only and moves nothing on a timer.
    2. **`REFUSED`**, added 2026-12-16 (a target or waypoint the safety gate refuses before any of the command is sent): nothing moves; the session keeps its state (`IDLE` or `HOLDING`), reports every reason and accepts the next command.
    3. **`SAFE_PARK`**, called Class A until 2026-12-16 (90 °C with fresh feedback and no tracking or motor fault): safe park (M1: direct joint path if all 41 evenly spaced points pass `check_waypoint` with no relaxed limits, else hold and alert; post-IK: lift to `park,z_clear` = 0.50 m, retract, rotate, fold), then `torque_off`, `LATCHED`.
    4. **`STOP_AND_ALERT`**, called Class B until 2026-12-16 (tracking error or collision, stale or corrupt feedback, motor fault): hold and alert; never move automatically.
    5. **Backstop for every fault:** 125 °C, failed safe park, or physical 48 V E-stop → `torque_off`, `LATCHED` (with torque off, joints 2-3 drop unless folded; accepted 2026-12-14).
    6. **Signals:** Ctrl-C (and `SIGTERM` and `SIGHUP` on Ubuntu) sets a flag only; the 50 Hz loop holds the last commanded target within one cycle; the signal handler sends nothing to the motors.
    7. **Latch clearing:** `LATCHED` clears only on explicit human confirmation when every motor reads ≤ 60 °C.
    8. **Session close:** At park, `torque_off`; anywhere else, keeps holding and asks the human to choose between parking (if the 41-point check passes) and `torque_off`.
- **Fallback:** Switch to motor-side **PP/CSP** profiles (`vlim`) if M0 (Gate 3) or Inc 13 show unacceptable timing jitter on Ubuntu.

## Consequences

- Every 20 ms waypoint passes the safety gate, velocity and gravity feed-forward prevent damper drag and static sag, and M0 tests the exact status-frame read path used in M1.
- With `canTimeout` = 0, process death still leaves enabled motors holding with no thermal monitor (remaining risk documented in ADR-0005).
- Hardware measurements remain open until verified at Gate 3 and Inc 13 (never guessed): Ubuntu `p99` feedback age (torque off and powered), active-report persistence after a power cycle and J2/J3 period (`EPScan_time` = 0), whether status frames emit spurious reads, static settle residual, and whether `t_mos` tracks MOSFET or winding heating rate.
