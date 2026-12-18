# Plan: foundation and first milestone (M1, guarded joint move)

Status: written by Claude on 2026-12-10; revised 2026-12-14 with your limits and safety decisions; revised 2026-12-15 to apply Gate 1 (Gemini's review and your decisions, section 1). Changes that Gate 1 did not cover are marked "new 2026-12-15" for your review. The step-by-step plan for section 8 comes next, in its own file.
Branch: one branch, `sci-foundation`, for the whole plan (workflow v2, decided 2026-12-16; Inc 1 was built on `feat/setup`, renamed). It is a sci- branch because increments 2-13 set motion limits and stop behaviour.
Gemini brief: skipped; this plan came straight out of the set-up session. Gemini reviewed it at Gate 1 on 2026-12-15.

## 1. Decisions and open questions

**Answered.**
1. **Control computer:** Ubuntu 24.04, native, for everything that talks to the arm (ADR-0002, decided 2026-12-14). The Windows laptop is the offline development and simulation host.
2. **Arm state:** assembled, motor IDs 1-7 online, zero set in MotorBridge Studio on 2026-12-11, gripper fitted.
3. **Emergency stop:** a physical 48 V E-stop. Stop behaviour decided 2026-12-14 (section 6).

**Gate 1 decisions (yours, 2026-12-15).**

| ID | Decision | Where |
|---|---|---|
| H1 | An `ArmController` session (`hivelab/supervisor.py`) owns the torque lifecycle: states IDLE / MOVING / HOLDING / LATCHED, a hold watchdog, a signal flag, `SAFE_PARK` at 90 °C, `STOP_AND_ALERT` never moves, torque off at 125 °C, and a latch that only you clear, and only at or below 60 °C. | section 6; Inc 8b |
| H2 | `feedback,jump_max` from 0.05 to a fixed 0.025 rad (your CSV edit, below); a 3-sample startup consensus before `enable()`; sequence numbers checked; measured speed over the true time between readings. | section 6; Inc 5, 10 |
| H3 | The whole backend contract is fixed in Inc 3: `JointState` with per-motor age, sequence, torque, temperature and fault flags; `command_position(q_rad, dq_rad_s, tau_ff_nm)`; `StopBehaviour` and `FaultClass`; a `SimArm` fault injector in Inc 7. | Inc 3, 7 |
| H4 | All offline increments first; then, on Ubuntu, the read-only backend and M0 at the arm (Gate 3) before any motor-write code. The old step 7 is split into a read-only `mirror` (Inc 9) and a powered `move-joints` (Inc 12). | section 8 |
| Roadmap | 17 increments (1-13, with 5 split into 5a and 5b on 2026-12-16 and 5b into 5b and 5c on 2026-12-17, 8 into 8a and 8b, and Inc 7′ added on 2026-12-17), each 30-90 min and about 80-150 lines, built by one model and tested by the other, with 5 gates where you approve. No calendar: a gate opens on its evidence, not on a date (your decision after Gate 1). | section 8 |
| M4 | ADRs 0001-0006 written in Inc 1. `joint1,gravity_ff_max` stays 12 N·m. | section 5 |

**Decided by Claude on your delegation (2026-12-15).**
- With torque off, `MotorBridgeArm` reads the motors' active-report frames, not parameter 0x7019 (reasons in Inc 10).
- Plausibility stays a fixed 0.025 rad. A threshold that grows with the time between readings was considered and is not justified (section 6).

**Your action before Inc 5.** In `tests/known_answers/robot_limits.csv`, change `feedback,jump_max` from 0.05 to 0.025 rad on the sci- branch (source: your Gate 1 decision H2, 2026-12-15).

**Open, needed before Inc 5c (new 2026-12-15; Inc 5 split into 5a and 5b on 2026-12-16; the speed watch moved from 5b to 5c on 2026-12-17).**

10. **Threshold of the measured-speed watch.** The planner times each move so the binding joint peaks at exactly 0.35 rad/s. Measured speed is a finite difference of status-frame positions, which come in steps of 3.835e-4 rad (section 3): at 50 Hz that alone is ±0.019 rad/s, before timestamp jitter and any tracking overshoot. A correct move can therefore read about 0.37 rad/s at its peak and trip a watch set at 0.35. Options:
    - (a) plan every move below the caps by a margin (a new row);
    - (b) watch measured speed against its own, higher limit, for example a new row `feedback,speed_max`;
    - (c) average measured speed over several cycles: less noise, but a fall is seen later.

    My recommendation: (b). The gate already holds every commanded waypoint to 0.35 rad/s; the measured watch is there to catch a fall or a runaway, and it should not stop correct moves. The value is yours.

    **Your decision (2026-12-16):** (b), a separate `feedback,speed_max` row. You add its value to `robot_limits.csv` before Inc 5c; until then only its value is open.

    **Your value (2026-12-17):** 0.5 rad/s, provisional, locked at Inc 13 from the measured speed of correct powered moves. Evidence (`notebooks/speed-max-2026-12-17/README.md`): simulated correct moves read at most 0.454 rad/s with the 16-bit decode and an assumed 1 ms of frame-time jitter. Below 0.6 rad/s the worst tool shift before a fall is stopped hardly changes (73-83 mm against 132 mm with no speed watch), because the tracking check catches slow falls. The row lands in the Inc 5c build commit (sub-plan `foundation/05c-speed-watch.md`), since the loader refuses a row it does not know.

**Open, needed before Inc 8a (new 2026-12-17).**

11. **Settle timeout.** After the last waypoint, `move_joints` keeps sending q_goal and waits until every joint reads within `settle,joint_error_max` (0.01 rad). If that has not happened by a timeout, it holds and raises `STOP_AND_ALERT`. No row sets that timeout. What we know (Claude, 2026-12-17; scripts not kept, rerun on request):
    - **Simulator:** in `SimArm`, 40 planned moves from park to seeded goals (2.3-15.7 s long, every waypoint passing `check_waypoint`) all came within 0.01 rad by the first frame after the last waypoint (0.02 s). That held at τ = 0.05 s and also with a lag 4 times slower (τ = 0.2 s). A min-jerk move ends at rest, and `SimArm` models no gravity, friction or payload (Inc 7, D7), so it cannot set this value.
    - **Hardware, a rough estimate:** each joint is treated as a separate mass, spring and damper with your MIT gains, using the largest URDF link inertia over 2,000 seeded passing poses. Motor rotor inertia is not in the URDF and would slow it; friction would damp it but can leave a residual. On joints 1 and 2, an error left at the end of a move takes about 0.3-0.4 s to shrink to 0.01 rad from 0.03 rad, and 0.7-0.9 s from 0.10 rad (the tracking limit). Joints 3-6 take 0.25 s or less.
    - **A static residual above 0.01 rad** (from a gravity model error, a payload or stiction) never settles, whatever the timeout; the timeout is what turns it into a report.
    - **Too short:** correct moves end in `STOP_AND_ALERT`; the arm holds and you are alerted, but nothing moves. **Too long:** a joint that cannot settle is reported later. Meanwhile the arm holds q_goal under every feedback check.
    - **Options:** (a) a new row `settle,timeout_s`, provisional and re-checked against the Inc 13 holds, as `feedback,age_max` is; (b) a record instead of a fault: after the same wait, the move returns the measured residual in its run record and you judge residuals at Gate 5. Option (b) still needs a wait value, and a move that never settled would count as done.

    My recommendation: (a), with a generous value of about 2 s, more than twice the estimate at the tracking limit, because a false alarm costs more than a late one. The value is yours; you asked to decide it on the Inc 5b review page with Gemini.

    **Your decision (2026-12-17):** (a), `settle,timeout_s` = 2.0 s, provisional, re-checked against the Inc 13 holds (sub-plan `foundation/08a-move-joints.md`, R1). `move_joints` raises `STOP_AND_ALERT` at the first reading at or after 2.0 s from the send of the last waypoint that has not settled, listing each joint's residual.

**Open, not blocking M1.**

4. **Wrist camera.** WP1 lists a RealSense D405; Figure 1 says D435. Which one? Their mounts and depth ranges differ.
5. **Leader arm.** Do you have the reBot Arm 102 leader? The proposal generates demonstrations from scripted AprilTag/IK trajectories, so it is optional.
6. **README sentence.** Keep the drafted question, or use one of the alternatives in section 9?
7. **Your template text.** The instruction you pasted stops at "For LeRobot". What does the rest say?
8. **Licence for hivelab.** The proposal promises open designs and code. MIT, BSD-3 or Apache-2.0? Seeed's URDF is CERN-OHL-W-2.0, which lets us redistribute it with its licence text.
9. **People.** Who will be present for hardware sessions, and when does the PDRA start?

## 2. Goal

Build the smallest complete path from a command to motion to a check: `move_joints(q_goal)` → safety gate → trajectory → arm backend → read back → settle check → run record, run inside an `ArmController` session that owns the torque and decides what happens after a fault. It must run entirely against a simulated arm, and also on the real arm under supervision.

Everything else in WP1-WP3 sits on this path. Vial transfer, dosing, AprilTag servoing, SmolVLA rollouts and the agent harness all end in joint commands that must pass the same gate.

## 3. What the Seeed material tells us (facts that shape the design)

- **Hardware.** RS06 motors on joints 1-3 (rated 11 N·m, peak 36 N·m), RS00 on joints 4-6 and the gripper (rated 5 N·m, peak 14 N·m). CAN at 1 Mbit/s. Rated payload 2.5 kg; reach 754 mm with the gripper.
- **Workspace.** Seeed advises staying within 70% of reach. Held outside it, joint 2 can trip its stall protection and the arm may drop; clearing that needs a power cycle.
- **One kinematic model, three copies.** The URDF in `reBot-DevArm`, its copy in `reBotArm_control_py`, and the `00-arm-rs_asm-v3.urdf` bundled in the LeRobot plugin all have the same joint origins and axes. They differ only in the gripper joints and inertials. I recommend DevArm's `ReBot_Arm_RS.urdf` (measured masses, 6.55 kg in total, edited 2026-11-23).
- **Seeed's joint limits disagree, and none is a safety limit:**

  | Joint | URDF | Wiki (Pinocchio page) | LeRobot RS follower |
  |---|---|---|---|
  | 1 | ±2.80 rad (±160°) | ±150° | ±145° |
  | 2 | 0 to 3.14 rad (0 to 180°) | 0 to 220° | 0 to 170° |
  | 3 | 0 to 3.14 rad | 0 to 220° | 0 to 200° |
  | 4 | ±1.57 rad (±90°) | ±90° | -80 to 90° |
  | 5 | ±1.57 rad | ±90° | ±90° |
  | 6 | ±3.14 rad (±180°) | ±180° | ±130° |
  | gripper | 0-50 mm per finger | 0 to 345° (motor) | 0 to 270° (after a ×6 scale) |

  The LeRobot values are in its own action space, which flips the signs of joints 3-5. The URDF velocity limits (50 and 40 rad/s) and efforts (36 and 14 N·m) are actuator ratings, not safe speeds. Seeed's MIT-control page (https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/, read 2026-12-11) gives the same ranges as the Pinocchio page.
- **Seeed's `rebot_control` library** (MIT licence, on the MIT-control page, Linux only) states that it enforces "no software joint limits or workspace limits". It is a source of facts, not a dependency:
  - temperature levels 80 / 125 / 140 °C (alarm; stop and return to zero; emergency disable), read at 2 Hz;
  - commands at 200 Hz, with example speeds of 15-20°/s;
  - Ctrl-C makes a slow return to zero (peak 30°/s), and a communication error makes an immediate disable with no return to zero;
  - joint 2 stall protection beyond about 70% of reach, cleared only by a power cycle.
- **In MIT mode the motors enforce no speed limit.** The motor parameters `limit_spd` and `vel_max` act only in the CSP and PP position modes. In MIT mode speed is bounded only by our trajectory, our gate and the gains.
- **Factory and template `canTimeout` = 0** on all motors (setup log, 2026-12-11). An enabled motor keeps its last command if the host goes silent.
- **The LeRobot follower plugin is not safe as-is for a crowded deck.** Its README marks the RS variant "still being refined". `max_relative_target` defaults to `None`. `disconnect()` calls `safe_zero()`, which drives every joint back to zero with no collision check. `calibrate()` resets every motor's zero at the arm's current pose.
- **`reBotArm_control_py`** (Seeed's Pinocchio SDK) requires Python <3.12 and has no LICENSE file. The wrc project found that it loads the URDF named in its global config, ignoring the hardware file passed in, so the wrong tool frame can load silently. We read it; we do not install it.
- **motorbridge 0.6.1** has Windows wheels for Python 3.10-3.14. Its docs call the Windows PCAN backend experimental (`can0` maps to `PCAN_USBBUS1`); on Ubuntu, `can0` is SocketCAN. Since 0.6.0, `get_state_snapshot()` returns each motor's state with its age and a sequence number, which is what a fail-closed staleness check needs. MotorBridge Studio and the gateway must be closed before our code opens the bus, because they share host ID 0xFD.
- **How motorbridge gets RobStride feedback** (read in `refs/code/motorbridge`, 2026-12-15; new 2026-12-15):
  - `get_state_snapshot()` is refreshed only by status frames: replies to MIT commands, or active-report frames (communication type 24). The sequence number advances only on those; the age is host monotonic time since the last one. Pings and parameter replies do not refresh it, and a background thread must poll the bus.
  - RobStride has no one-shot status request (`request_feedback()` does nothing for RobStride; `bindings/python/README.md`). With torque off, fresh states come either from active report or from reading parameter 0x7019.
  - A status frame carries position as a 16-bit integer over ±4π rad, a step of 3.835e-4 rad (`motor_vendors/robstride/src/protocol.rs`). The encoder grid seen in 0x7019 reads (3.835e-5 rad on RS00, 4.261e-5 rad on RS06) does not apply to it, and a frame that decodes to 0 rad is on its grid.
  - The active-report period is the motor parameter EPScan_time (0x7026): 1 = 10 ms, +5 ms per step (description in the Studio parameter export). It reads 3 (20 ms) on J1 and J4-J6, and 0 on J2, J3 and J7, a value whose period is not documented (export of 2026-12-11).
  - Seeed's real-time LeRobot follower switches active report on for every RobStride motor (`lerobot-robot-seeed-b601-rt`, `seeed_b601_rt_follower.py`).
  - motorbridge clamps MIT position, speed, gains and torque to the motor's ranges without an error (`protocol.rs`). Our code must refuse out-of-range values before they reach it.
- **Python 3.13 works for everything M1 needs.** LeRobot 0.7.x requires ≥3.12 and lists 3.13. motorbridge, pupil-apriltags and pyrealsense2 have cp313 Windows wheels. Pinocchio has win-64 py313 builds on conda-forge (3.9.0 and 4.0.0). The PyPI `pin` package has no Windows wheels at all.
- **Gravity model (checked 2026-12-13).** Our URDF is byte-identical to the one in Seeed's SDK. Its masses were re-measured on a real RS arm on 2026-11-23 (`reBotArm_control_py` commit `f49e6b6`), and Seeed's real-arm configs apply no correction factor. Seeed's zero-pose gravity torques (J2 1.023, J3 6.981, J4 1.877 N·m, DigitalTwin README) were reproduced by an independent numpy calculation from our URDF on 2026-12-14.
- **The motor's speed register is wrong.** Seeed's gravity calibration doc (`reBotArm_control_py/docs/gravity_calibration_rs_2026-07-17.md`) found that mechVel (0x701A) is off by 2.6-4.8× with an inconsistent sign. The gate's speed watch therefore computes speed from successive angles.
- **Community code we reuse** (survey, 2026-12-13; licences and commits in `refs/README.md`): selecting joints 1-6 (Inc 2), a min-jerk cross-check (Inc 6), a fake motor bus for tests (Inc 10), the enable-without-a-jump sequence (Inc 11), dry-run-by-default CLI (Inc 12). Each copied file keeps its copyright line, licence and a source header.
- **Prior art.** `TheMoonAstronaut/wrc` puts a VLM agent on a B601-RS. Every 50 Hz waypoint passes a fail-closed `SafetyHarness`, and the full stack runs on mocks. Its Reflex → Habit → LLM tiers are close to your System 1 gate. It is MIT-licensed and worth reading before Inc 5 and Inc 8a.

## 4. Architecture options

**A. Own thin control path; LeRobot only as a WP2 adapter (recommended, approved at Gate 1)**

```
harness (WP3)          Overseer, skill files, System 1 gate
core scripts (WP1e)    vial_transfer, dose, wash, tool_swap
session                ArmController: owns enable and torque off, runs commands, watches holds, escalates faults
commands               move_joints (M1), move_tcp, gripper
safety gate            joint, task-space and arm-clearance limits, per-waypoint check, feedback checks
motion                 Pinocchio kinematics, min-jerk trajectories
devices                ArmBackend (SimArm | MotorBridgeArm), pumps, hotplate, stirrer, cameras, telemetry
```

One Python package, synchronous calls, and one safety choke point. Every device sits behind a small `Protocol` with a simulated implementation, so the full stack runs in tests. In WP2, a LeRobot `Robot` subclass calls our commands, and degree-to-radian conversion happens there and only there.
- Pros: the full stack runs offline on Windows or Linux against the simulated arm; we own units, zeroing and stop behaviour; few dependencies; easy for both agents to read.
- Cons: we write our own wrapper around motorbridge (about 200 lines), repeating some Seeed work; the WP2 adapter is extra work.

**B. LeRobot-centric: the Seeed follower plugin is the arm driver for everything**
- Pros: fastest route to recorded datasets and SmolVLA; Seeed maintains the driver.
- Cons: all the problems in section 3 (auto return-to-zero, zero reset, degrees, no step limit by default, RS variant unfinished); a 30 Hz action interface is a poor fit for precise dosing and servoing; core scripts inherit LeRobot's API churn (0.4 to 0.7 in one year).

**C. ROS 2 + MoveIt2 (Seeed provides an RS integration)**
- Pros: collision-aware planning, TF, the standard ecosystem.
- Cons: heavy build system and learning curve; goes against "Python only, keep it simple"; agents handle ROS builds poorly.

**Recommendation: A.** A process boundary (for example an MCP or ZMQ device server for the WP3 agent, as wrc does) can be added later over the same Protocols without rewriting anything. For the crowded deck (WP1d onwards) we stay in Python: Pinocchio with coal (already in conda-forge's build) for the whole-arm collision check, and `batchplan` (`refs/README.md`) as a candidate planner, rather than option C.

## 5. Decisions that deserve an ADR

All six are written in Inc 1 (Gate 1, M4). Gemini drafts them from this plan; Claude reviews 0005 and 0006, and updates them if Inc 8b changes the design.

| ADR | Decision | My proposal | Rejected alternatives |
|---|---|---|---|
| 0001 | Architecture | Option A | B, C (section 4) |
| 0002 | Control host and OS | **Decided 2026-12-14: Ubuntu 24.04**, native, for everything that talks to the arm; Windows only for offline development and simulation | Windows laptop (experimental PCAN backend); WSL2 (USB-CAN passthrough is fragile) |
| 0003 | Python and environments | Python 3.13; Pinocchio 3.9 from conda-forge (move to 4.0 once tested against Seeed's examples); LeRobot and torch in a separate `hivelab-vla` env for WP2 | 3.12 everywhere (Seeed's choice, but your template says 3.13 and nothing needs 3.12); one env with torch (heavy, and torch updates would touch the control path) |
| 0004 | Units, frames, robot model | SI inside; `T_a_b`; DevArm URDF at `7faab15`; meshes in data/ | Degrees inside (Seeed's scripts mix degrees and radians); LeRobot's URDF copy |
| 0005 | Safety architecture | One gate on every target and every waypoint; limits only from human-owned `tests/known_answers/robot_limits.csv`; zeroing and stored motor parameters human-only; no automatic return to zero; an `ArmController` session owns enable and torque off. Remaining risk stated: if the process dies, the motors keep holding (section 6) | Limits in a YAML that agents can edit; relying on motor-side limits alone |
| 0006 | Low-level control and stop behaviour | Stream MIT position and velocity targets at 50 Hz (confirmed 2026-12-14) with your gains, plus Pinocchio gravity feed-forward (decided 2026-12-14); feedback from status frames (MIT replies, and active report with torque off); the two-layer fault response in section 6 | Motor-side position profiles (PP/CSP mode with `vlim`): robust to PC timing jitter, but the gate cannot check the path between waypoints. This is the fallback if M0 or Inc 13 show too much jitter on Ubuntu |

Later, not now: localisation and hand-eye (tag family and size, eye-in-hand vs eye-to-hand); simulator for VLA data (Pinocchio/MeshCat twin vs Seeed's MuJoCo model); device-driver pattern for pumps, hotplate and stirrer; run-log and dataset format; skill-file format for the harness.

## 6. Reference values needed

The limits live only in `tests/known_answers/robot_limits.csv` (the template was merged into it and removed on 2026-12-14). `tests/known_answers/robot_geometry.csv` holds the six motor-to-URDF signs (2026-12-11); the offsets, the TCP positions and the height of the base above the table are added at Gate 3, from the template next to this plan.

**`robot_limits.csv`: decided by you on 2026-12-11, 2026-12-14 and 2026-12-15.** All 76 rows are in `tests/known_answers/robot_limits.csv`, each with its reason in the `source` column (69 until 2026-12-17, when Inc 5b added the two `count` rows below, Inc 5c the `feedback,speed_max` row, and Inc 8a `settle,timeout_s` and `runlog,writer_lag_max`; Inc 8b added `session,hold_alert` and `runlog,disk_free_min` on 2026-12-18). That file is the reference; this list says how the code uses each value. The ten rows marked **new row** were added on 2026-12-14. One row changes at Gate 1: `feedback,jump_max` (your edit, section 1).

- **Joint ranges** (2026-12-11).
- **Joint speed 0.35 rad/s and acceleration 0.50 rad/s² on every joint.** They are used three times: the trajectory is planned within them; every waypoint is checked against them; the **measured** speed is watched while moving, so an overspeed (arm falling, runaway) stops the motion. Measured speed comes from successive good angles over the true time between their frame times, never from register 0x701A (section 3). The threshold of that watch is question 10: its own row, `feedback,speed_max` = 0.5 rad/s (your decision 2026-12-16, value 2026-12-17; provisional, locked at Inc 13), strictly above every joint cap. An overspeed frame is a bad frame, as a jump is: one is a warning, a second in a row stops the arm (Inc 5c, D3). At 20 ms between frames, 0.5 rad/s flags any step above 0.01 rad, tighter than `jump_max`.
- **Task-space tool speed 0.25 m/s** (`task_space,tcp_speed_max`, ISO 10218-1 reduced speed). With every joint at 0.35 rad/s at once, the tool could reach 0.41 m/s (median) and up to 0.58 m/s, so the trajectory times each move by tool speed as well as joint speed. Corrected 2026-12-16 (step 06, your confirmation): this page used to call the tool cap "the binding limit for most multi-joint moves". In a synchronized straight-line move only the joint with the largest change reaches its cap, and the tool cap set the duration in 1-4% of the planner's sampled moves.
- **Task-space bounds, checked on the tool point (`gripper_end`) only** (`task_space,x/y/z_min/max`, `task_space,reach_max`, `task_space,base_keepout_radius`; Lynch & Park §2.5 — "workspace" is reserved for the robot's physical reachable set): box x 0.05 to 0.53 m, y -0.50 to 0.50 m, z 0.10 to 0.65 m; horizontal reach at most 0.5278 m from the base axis; base keep-out radius 0.16 m. Tool only, because at the zero pose joints 4, 5 and 6 sit 0.03, 0.10 and 0.14 m from the base axis: a keep-out applied to them would refuse the park pose.
- **Arm-clearance floor** (`arm_clearance,joint_z_min` = 0.08 m; added 2026-12-14 as `workspace,joint_z_min`, renamed in step 7′): the origins of joints 3-6 stay at least 0.08 m above the table. Heights are from the base origin, which is the bottom face of `base_link.STL`, so the table if the base sits directly on it. With the tool floor, this keeps every link above a clear table: over 7,450 random poses that pass all the checks, the lowest point of Seeed's collision meshes was 0.017 m. It does not protect labware; that needs the whole-arm check against a deck model (survey item A1, WP1d).
- **Park pose:** the folded zero pose, all joints 0 rad.
- **MIT gains:** kp 50/100/100/40/40/40 N·m/rad, kd 3/5/5/3/2/2 N·m·s/rad. Each command carries the trajectory's velocity as well as its position (Gate 1, H3): with a zero velocity target, the damping term would brake every move by kd × speed, up to 5 × 0.35 = 1.75 N·m on joints 2-3.
- **Gravity compensation: yes, 100%.** Each cycle adds the feed-forward torque g(q) from Pinocchio, computed at the **commanded** q (not the measured q, so sensor noise does not enter the torque). It is capped per joint (**new rows** `jointN,gravity_ff_max`: 12/16/12/4/4/4 N·m; joint 2 raised from 12 to 16 on 2026-12-14; joint 1 kept at 12 at Gate 1). The gate never clamps: a goal or waypoint whose feed-forward exceeds a cap is refused before motion. Inside the task-space bounds (poses that pass every check) the empty arm needs at most 14.2 N·m on joint 2 (tool more than 0.31 m out), so 16 N·m leaves a 12% margin; the other joints need at most 7.3 (J3), 1.9 (J4), 0.6 (J5) and 0.04 N·m (J6), and J1 none. The cap only bounds the model's prediction, so it limits the harm of a wrong model, not the motor's load: whatever the model leaves out, the position term supplies by sagging. Separately, 6.3% of the passing poses need more than the RS06's rated 11 N·m on joint 2, so long holds there heat the motor; the temperature ladder covers this. Checks: sign and size in unit tests against Seeed's zero-pose torques, then the staged sign check and a supervised static hold in Inc 13.
  - **Payload is not modelled in M1** (sizing the caps for a load is deferred). An unmodelled load is held by the position term alone; with these gains, up to about 0.14 kg at the tool sags less than the 0.01 rad settle tolerance (J4 limits it). So M1 and early vial work stay under 0.14 kg at the tool. Heavier loads need a known mass per labware item, added to the model while gripped, and caps re-sized from a design payload (for 0.5 kg at the worst pose with a 1.15 margin: J2 19.5 N·m, the others unchanged; Lavish limits check, 2026-12-14).
- **Settle tolerance 0.01 rad** (the static residual with gravity compensation is measured in Inc 13).
- **Tracking error 0.10 rad**, counted as a fault only if it persists for a grace window (**new row** `tracking,grace_s` = 0.10 s, decided 2026-12-14: 5 cycles at 50 Hz).
- **Feedback age 0.10 s**, provisional, checked per motor. You lock it at Gate 3 to max(0.10 s, 3 × the 99th percentile) measured with torque off. Inc 13 stage 1 measures it again under powered streaming; if that gives a larger value, you raise the row before stage 3.
- **Plausibility of each reading** (**new row** `feedback,jump_max`: 0.05 rad on 2026-12-14, **a fixed 0.025 rad from Gate 1**, your CSV edit pending). A change between two consecutive readings larger than `jump_max` marks the new reading bad: it is counted and logged, never used, and the next reading is compared with the last good one, with speed computed over the true time between them. Two bad readings in a row stop motion as stale feedback (row `feedback,bad_in_a_row_max` = 1, added in Inc 5b: the most bad readings in a row a motor may send). A non-finite value is also bad. A sequence number that has not advanced means no new reading (the age check decides when that becomes stale); one that goes backwards is a fault.
  - Why 0.025 rad: at 50 Hz and 0.35 rad/s a real joint moves at most 0.007 rad per cycle, so 0.025 is about 3.6 times that. The bad reading of 2026-12-11 was a jump of 0.0425 rad (J5 read 1.7e-18 rad while sitting at 0.0425 rad); the earlier 0.05 rad would have let it through.
  - Assumption: a real joint moves more than 0.025 rad between two readings only if they are more than 71 ms apart at full speed (three or more lost replies in a row). Such a gap stops the arm, labelled "implausible", because the next two readings are both too far from the last good one: fail closed. A threshold that grows with the time between readings was considered and not adopted, on the reasoning that it would change only that label. The Inc 5b sci-review (2026-12-17) found that this holds only for gaps longer than `feedback,age_max`. Below it the age check alone would not stop the arm, so the jump check sets the longest dropout tolerated while moving: on `SimArm` at 0.35 rad/s, 2 lost replies pass and 3 stop the arm, its oldest frame then 0.068 s old. Raising `age_max` at Gate 3 does not lengthen it. Revisit if the M0 or Inc 13 logs show gaps over 71 ms.
  - The same threshold bounds the 3-sample startup consensus: before `enable()`, three readings with distinct sequence numbers (row `feedback,startup_readings_min` = 3, added in Inc 5b) must agree within `jump_max`, so a single bad reading cannot become the first target.
  - The encoder-grid check (section 11) applies only to 0x7019 parameter reads, which the control path does not use. Status frames are on their own 16-bit grid by construction (section 3), so it is not implemented.
  - `hivelab mirror` shows these flags and never stops on them: a joint moved by hand easily moves more than 0.025 rad between readings.
- **Temperatures:** 75 °C warn; 90 °C park and cool; 125 °C **torque off** (its own action, not `fault,stop_behaviour`); resume only at or below 60 °C and only after your explicit confirmation, never automatically (the LATCHED state below). The RobStride hardware cuts out at 145 °C. Open: whether the `t_mos` value motorbridge reads is the 145 °C winding sensor. In a chemistry lab, also compare with the lowest auto-ignition temperature of the solvents in use (see their SDS).
- **Fault response, two layers** (the responses carry the names of `FaultClass`: `REFUSED` (added 2026-12-16), `SAFE_PARK`, `STOP_AND_ALERT` and `BACKSTOP`; until 2026-12-16 the last three were Class A, Class B and the backstop):
  - Layer 1 (`fault,stop_behaviour = hold`): on any fault the motion loop holds the **last commanded** target, never one built from live feedback, so a spurious reading cannot move the arm.
  - Layer 2 (supervisor): the `ArmController` session (Gate 1, H1). It owns enable and torque off and runs every command. States: IDLE (torque off), MOVING, HOLDING (enabled, holding the last commanded target), LATCHED (torque off after a fault, until you clear it).
    1. Holding for more than 60 s raises an alert only, repeated every further 60 s (`session,hold_alert`, Inc 8b); nothing moves on a timer. While holding, the session keeps sending the last commanded target at 50 Hz, which keeps the feedback fresh, and keeps checking age, plausibility and temperature. A hold is never unwatched while the process runs.
    2. `REFUSED` (added 2026-12-16, your decision on step 05a D2: a target or waypoint the safety gate refuses before any of the command is sent): nothing moves; the session keeps its state (IDLE or HOLDING), reports every reason and accepts the next command. Since the Inc 8b follow-up (2026-12-18, your decision D3, option a), the goal of a `MoveTo` is checked inside the hold, so a refused goal never restarts the hold's tracking timers or watchdog; a goal whose path is refused still restarts them (section 11).
    3. `SAFE_PARK` (temperature at 90 °C, with fresh feedback and no tracking or motor fault): the safe path to park below, then torque off, LATCHED. If the path is refused, or the park meets a `STOP_AND_ALERT`, the session holds and alerts you instead, and tries the park again only after your acknowledgment (Inc 8b, D5).
    4. `STOP_AND_ALERT` (tracking error or collision, stale or corrupt feedback, a motor fault): hold and alert you; never move automatically. The session accepts no move until you acknowledge the alert (Inc 8b, R1). Until then the hold keeps judging every frame against the latest good ones, so a motor that drifts or stays hot is still watched for 125 °C (item 5), and you are alerted once more if a motor reaches 90 °C or the run log fails (Inc 8b sci-review follow-up, 2026-12-18).
    5. Backstop for every fault: 125 °C, also during a safe park or an alerted hold, or the physical 48 V E-stop means torque off, LATCHED. With torque off, joints 2-3 drop unless the arm is folded; you accepted this on 2026-12-14. Until 2026-12-18 this item also turned the torque off after "a failed safe park"; since your decision on Inc 8b (R3, option b), a park that is refused or stopped holds and alerts (item 3), so a Ctrl-C or one stale reading during a park cannot drop the arm.
    6. Ctrl-C (and, on Ubuntu, SIGTERM and SIGHUP) only sets a flag. The 50 Hz loop sees it within one cycle and holds the last commanded target. The signal handler sends nothing to the motors.
    7. LATCHED clears only on your explicit confirmation, and only when every motor reads at or below 60 °C (`motor,temperature_resume`). Every enable, in every process, requires the same 60 °C, so a restart cannot skip the cooling (Inc 8b, R4).
    8. Closing a session (new 2026-12-15): at the park pose, torque off; anywhere else, the session keeps holding and asks you to choose between a move to the park pose (refused before anything is sent if one of its waypoints fails `check_waypoint`) and torque off. "At the park pose" means the held target and every joint's last good angle within `settle,joint_error_max` of it, with no joint's latest frame bad (Inc 8b).
  - **Remaining risk** (new 2026-12-15): if the process dies (crash, kill, the computer sleeping, the USB adapter unplugged), `canTimeout` = 0 leaves the enabled motors holding their last target indefinitely, with nothing watching temperature. The supervisor cannot cover this. In M1 your presence covers it; any hold you do not attend first needs `canTimeout` revisited (below).
- **Safe path to park (Option 1, a fixed route):** lift straight up to `park,z_clear` (**new row** = 0.50 m, decided 2026-12-14), retract, rotate, fold to zero. 0.50 m is inside the tool box (z at most 0.65 m) and reachable at every radius up to `task_space,reach_max` (at each of those radii the highest reachable tool point is above 0.70 m). Lifting straight up needs Cartesian moves (IK), so the route is built after M1.
- **Park in M1, before IK (decided 2026-12-14):** the table is kept clear until IK exists. A `SAFE_PARK` event parks by the direct joint-space path to the park pose (min-jerk timing only changes speed along that straight line), but only if every waypoint of the park move passes `check_waypoint` before the first is sent; otherwise it holds and alerts, like `STOP_AND_ALERT`. No limit is relaxed. This is `move_joints`' own check, with waypoints at most 0.007 rad apart on each joint; it replaced a separate check at 41 evenly spaced points on 2026-12-18 (Inc 8b, R2), which was coarser on every path longer than 0.28 rad. Of 1,000 random paths from passing poses (with the 41-point check, 2026-12-14), 855 passed; the other 145 crossed the tool box floor (76), the x/y box (39), the keep-out (28) or the joint floor (2). None touched the table: the lowest collision-mesh point over 300 paths was 0.011 m. Self-collision and a hanging payload were not checked. Caveat for open vials (M2 onwards): folding tilts the tool.
- **Motor `canTimeout` (0x7028) stays 0** (off) for supervised M1: an enabled motor keeps its last command if the host goes silent (the remaining risk above). It is a motor parameter that only you write, in Studio, so it is not a CSV row. Revisit after reading the RobStride manual and an empty-deck test, and before any hold you do not attend.
- **Loop rate 50 Hz** (confirmed 2026-12-14; ADR-0006). A design constant, not a CSV row; the feedback-age and jump thresholds assume it.

Still open, to be measured or read, never guessed:
- Whether `t_mos` is the winding sensor. Searched 2026-12-15: motorbridge reads it from the status frame as raw × 0.1 °C, and its separate RobStride-MIT decoder calls the same field `winding_temp_c`, but no RobStride manual text was found to settle it, and the parameter dump has no temperature register. Checked in practice in Inc 13 from how fast it rises under a static hold: a driver MOSFET typically heats within seconds, a winding over minutes.
- The gripper limits (torque, opening), to add to `robot_limits.csv` before any gripper work.
- The height of the base origin above the table (heights here assume the base sits on it), measured at Gate 3.
- What the RobStride firmware does on `canTimeout`.
- The 99th-percentile feedback age on Ubuntu, with torque off (Gate 3) and under powered streaming (Inc 13).
- The static settle residual with gravity compensation (Inc 13).
- Whether active report stays off after a power cycle, and its period on J2 and J3 (EPScan_time 0) (Gate 3; new 2026-12-15).
- Whether status frames show the bad readings seen with 0x7019 (Gate 3; new 2026-12-15).

`foundation_robot_geometry_TEMPLATE.csv` (next to this plan), filled at Gate 3 and copied into `tests/known_answers/robot_geometry.csv`:
- The offset for each joint (the signs are already in the reference file).
- TCP position at three or more joint configurations, measured on the arm (ruler or square, ±5 mm is enough) or hand-calculated from the URDF chain.
- The height of the base origin above the table (a row to add).

Later (WP1e and WP3): the gripper's open/closed positions and its maximum torque for 2 mL glass vials; vial dimensions; deck positions of fixed labware; syringe volumes, valve port maps and flow-rate limits per solvent; dosing tolerance (gravimetric); hotplate maximum temperature per solvent.

## 7. M1: definition and acceptance criteria

**M0 (read-only bring-up, within M1; Gate 3).** On Ubuntu, connect, read joint states with torque off from the motors' active-report frames, and mirror them in MeshCat. This checks CAN on Ubuntu, the read path the gate will use, the sign map, the zero, and the URDF against reality. Nothing is enabled.

**M1 accepted when (Gate 5):**
1. All fast tests pass against `SimArm`, through the no-mistakes gate, including the fault drills: `SAFE_PARK` with a clear and with a blocked path, `STOP_AND_ALERT` never moves, 125 °C torque off, Ctrl-C hold, and a latch cleared only by you at or below 60 °C.
2. Every out-of-limit goal and every unsafe trajectory is rejected before any command reaches the backend. The tests check the backend's command log is empty.
3. Read-only on hardware (Gate 3): over 60 s of reading, the feedback-age percentiles and the count of implausible readings are reported, and you lock `feedback,age_max` to max(0.10 s, 3 × the 99th percentile); the sign map is verified for all six joints; FK matches the measured TCP within your tolerance at three poses; active report, switched off, stays off after a power cycle.
4. Motion on hardware, with you present (Inc 13):
   - stage 1: enable without a jump, then joint 1 moves +0.1 rad from park; the feedback age is measured again while streaming;
   - stage 2: the gravity feed-forward sign check (0, 50, then 100%); a static hold in which the holding torque kp × (target − measured) matches the gravity model at three poses; a soft-gain hold that drifts no more than `settle,joint_error_max` in 12 s (Seeed's float test); the `t_mos` heating rate logged during the holds;
   - stage 3: 10 cycles of park → pose A → park, final error below `settle,joint_error_max`, no gate violations; Ctrl-C during a move holds the last commanded target (Layer 1).

## 8. Steps

Each increment is one commit of about 80-150 lines and 30-90 minutes, built by the model named first and tested by the other (agent-roles); expected values come only from you. A gate opens on its evidence, not on a date. The step-by-step plan for each increment comes in its own file.

### Phase 1: offline, simulated arm only (Windows or Ubuntu)

**Inc 1. [Gemini] Environment, smoke test, ADRs** (built on `feat/setup`, now `sci-foundation`)
Add `pinocchio=3.9` (conda-forge, win-64 and linux-64) and `meshcat` (pip) to `environment.yml`. The rename, Python 3.13 and motorbridge are already done (`e50a7bd`, 2026-12-11). Conda-forge's Pinocchio is built with its collision library (coal), which the later whole-arm check needs. Write ADRs 0001-0006 from sections 4-6 (section 5).
Test: the smoke test imports `hivelab`, `pinocchio`, `motorbridge` and `meshcat`.

**Inc 2. [Claude; tests Gemini] Robot model**
Copy `ReBot_Arm_RS.urdf` (commit `7faab15`) into `src/hivelab/assets/rebot_b601_rs/` with `SOURCE.md` (URL, commit, sha256) and the CERN-OHL-W-2.0 licence text. `hivelab/robot/model.py`: load the URDF without meshes; `JOINT_NAMES`; `fk_tcp(q_rad) -> T_base_tcp` for frame `gripper_end`; `joint_origins_m(q_rad) -> (6, 3)` for the moving-joint floor; `gravity_torque_nm(q_rad) -> (6,)` from Pinocchio's `computeGeneralizedGravity`, with gravity set explicitly as a named constant `GRAVITY_M_S2 = 9.81` (source: Pinocchio's default `Model.gravity981`; the known-answer torques were computed with it; with standard gravity 9.80665, J3 would come out at 6.978 N·m, 0.003 from the known answer and outside its 0.001 tolerance). Prior art: joint selection when the URDF also has finger joints, `rebot-phone-teleop@7ffc65c` `rebot_teleop/kinematics.py` (MIT).
Tests (Gemini): FK against `tests/known_answers/robot_geometry.csv` once its TCP rows exist; the rotation part of FK is orthonormal for random q; the file's sha256 matches `SOURCE.md`; wrong shape or NaN in `q_rad` raises; `gravity_torque_nm(0)` matches `tests/known_answers/robot_gravity.csv` (J2 1.023, J3 6.981, J4 1.877 N·m, tolerance 0.001), and the test names `GRAVITY_M_S2` and its source; a joint whose axis is vertical (J1 always, J5 at the zero pose) has zero gravity torque.

**Inc 3. [Claude; tests Gemini] Backend contract** (`hivelab/arm/backend.py`; Gate 1, H3)
A frozen `JointState` with `q_rad`, `torque_nm`, `temp_c`, `age_s`, `seq` and `fault_flags`, each one value per motor (shape (6,), copied in and read-only), and `read_time_s`, the host time of the reading. It has no speed field: the gate computes measured speed itself, from the frame times `read_time_s - age_s` (D1 in the sub-plan, 2026-12-16). The gate, not `JointState`, judges the values, so one bad reading can be counted rather than crash. `StopBehaviour` (HOLD, DAMP, TORQUE_OFF, the values of `fault,stop_behaviour`) and `FaultClass` (SAFE_PARK, STOP_AND_ALERT and BACKSTOP, the three responses of section 6, each named by what the session does; D2; REFUSED was added on 2026-12-16 with step 05a). The `ArmBackend` Protocol: `read_state()`, `enable(tau_ff_nm)` (the caller's gravity feed-forward at the measured pose, checked by the gate; D4), `command_position(q_rad, dq_rad_s, tau_ff_nm)`, `stop(behaviour)`; `stop(TORQUE_OFF)` is the only way to switch off (D3). Its docstrings also fix what happens on disabled motors and for a motor that has never reported (sub-plan `foundation/03-backend-contract.md`).
Tests (Gemini): `JointState` refuses wrong shapes and types and cannot be modified; `StopBehaviour` matches the `fault,stop_behaviour` row.

**Inc 4. [Claude; tests Gemini] Limits loader** (`hivelab/safety/limits.py`)
Load `robot_limits.csv` into a frozen dataclass, `RobotLimits`, with one named field per row and its unit in the name. Fail on a missing, blank, duplicate or unknown row: the loader checks the set of keys, not a row count, so gripper rows arrive together with the code that uses them. Also fail on a wrong unit, a nonzero tolerance, missing provenance (`source`, `verified_by`, an ISO date), a non-finite value, and values that contradict each other: a range with min not below max, a park pose outside its joint range, a non-positive cap, gain or tolerance, a temperature ladder out of order, a base keep-out not inside the reach, a park lift height outside the workspace height, and a settle tolerance not tighter than the tracking tolerance (D1-D4 in the sub-plan, 2026-12-16). Every problem is listed in one error. Record the file's SHA-256 for provenance.
Tests (Gemini): each of those failures raises; the real file loads, and every row equals its field.

**Inc 5. [Claude; tests Gemini] Safety gate** (`hivelab/safety/gate.py`; Gate 1, H2), split on 2026-12-16 into 5a and 5b (sub-plan `foundation/05a-gate-targets-waypoints.md`, D1). Each function raises a `SafetyViolation` that lists every reason and carries its fault class; none ever clamps.

**Inc 5a. Targets and waypoints.**
- `check_target(q_rad, limits)`: joint ranges; tool box, reach and keep-out on the tool point only, the radius measured from `base_link`'s z axis; moving-joint floor on the origins of joints 3-6; gravity feed-forward within its caps. Every bound inclusive, as in the 2026-12-14 limits analysis (D3).
- `check_waypoint(q_prev_rad, dq_prev_rad_s, q_next_rad, dq_next_rad_s, dt_s, limits)`: every check of `check_target` on q_next; commanded speed, step speed |Δq|/dt and acceleration |Δdq|/dt within their caps; tool speed within `tcp,speed_max`. All reasons in one error.
- `tool_speed_m_s(q_prev_rad, q_next_rad, dt_s)`: the chord speed of the tool point (D4), shared with Inc 6.
- Every refusal has the fault class `REFUSED` (your decision on D2, 2026-12-16). NaN or inf is refused; a malformed call (wrong shape, bool or non-numeric values, a `dt_s` that is not a finite positive number) raises `ValueError` or `TypeError` (D5).

Tests (Gemini): values just inside the limits pass and just outside raise; NaN raises; the zero pose passes `check_target` (it would fail if the keep-out were applied to joints 4-6); a pose with the tool above the floor but joint 4 below it is refused.

**Inc 5b. Feedback checks** (`hivelab/safety/feedback.py`; split into 5b and 5c on 2026-12-17, your decision, so that Inc 8a need not wait for question 10; sub-plan `foundation/05b-check-state.md`, D1-D10 approved 2026-12-17).
- `check_state(state, history, limits, *, parking=False)` returns the next `FeedbackHistory` and the warnings; the caller keeps the history and passes it back in (D3). Per motor: the feedback age on every call, 0 < age ≤ `feedback,age_max` (D5); each new frame once, by sequence number: a repeated number is not judged again, a lower one is a fault, and a frame with a NaN or infinite value or an angle more than `jump_max` from the last good angle is bad, counted and none of its values used (D4); more than `feedback,bad_in_a_row_max` bad frames in a row on one motor is a fault; the temperature levels 75 / 90 / 125 °C (reached at the value) and the fault flags on the latest good frame (D6). One error per call lists every reason with the most severe class, `BACKSTOP`, then `STOP_AND_ALERT`, then `SAFE_PARK`, and returns no history (D7). `parking=True`, for the safe-park move only, turns 90 °C into a warning (D8).
- `start_feedback(readings, limits)`, the startup consensus of section 6 and the only way to start a history (D9): per motor, at least `feedback,startup_readings_min` frames with distinct sequence numbers, never going backwards, every reading passing the checks above with no bad frame, and angles spanning at most `jump_max`.
- Two new rows, unit `count`, written by you (D10): `feedback,bad_in_a_row_max` = 1 and `feedback,startup_readings_min` = 3. The loader requires whole numbers and refuses values below 0 and 2.

Tests (Gemini): the 0.0425 rad J5 incident is bad and a change of exactly `jump_max` is not; one bad reading is not used and two in a row raise; a sequence number that goes backwards raises; each bound exactly at its value; readings that disagree fail the consensus; each `SimArm` injector gives the class D4-D7 predict.

**Inc 5c. Measured-speed watch** (`hivelab/safety/feedback.py`; needs the value of the `feedback,speed_max` row, question 10; done before Gate 2 and before any powered motion; sub-plan `foundation/05c-speed-watch.md`, D1-D5 approved 2026-12-17).
- The row `feedback,speed_max` = 0.5 rad/s (your value, provisional, locked at Inc 13), field `feedback_speed_max_rad_s`. The loader refuses a value that is not strictly above every `jointN,velocity_max`, since the planner runs the binding joint at exactly its cap (D1).
- In `check_state`, for each new frame: its frame time (`read_time_s - age_s`) must be later than the last good frame's, otherwise `STOP_AND_ALERT` and the frame is not judged further (D4). Its measured speed is the change from the last good angle divided by the time between the two frame times, so a skipped or bad frame widens the interval (D2). A speed above `feedback_speed_max_rad_s` makes the frame bad, as a jump does: one is a warning, the second in a row stops the arm (inclusive; D3). `start_feedback` is unchanged (D5).

Tests (Gemini): after a skipped reading, speed uses the doubled interval; a speed exactly at the row passes and one just above it is a bad frame; two in a row raise; a frame not later than the last good one raises.

**Inc 6. [Claude; tests Gemini] Trajectory** (`hivelab/motion/trajectory.py`)
`min_jerk_trajectory(q_start_rad, q_goal_rad, limits)` returns the commanded (q, dq) of a min-jerk joint move (Flash and Hogan 1985) sampled at 50 Hz (`CONTROL_PERIOD_S` = 0.02 s): N waypoints at t = i·dt, the start excluded, the last exactly q_goal at rest; N = 0 when q_goal equals q_start (sub-plan `foundation/06-trajectory.md`, D1-D5, approved 2026-12-16). N is the fewest whole cycles for which every joint keeps its peak speed (15/8)·|Δq|/T and peak acceleration (10/√3)·|Δq|/T² (10/√3 ≈ 5.7735; 5.774 rounded) within its own caps less a 1e-9 floating-point guard (D1, D3), and every 20 ms tool speed, measured with the gate's own `tool_speed_m_s` between consecutive waypoints, within `tcp,speed_max` (D2: the 1/T scaling gives the first guess, then the actual waypoints are checked). The planner does not check targets; Inc 8a's gate refuses (D4). Prior art for the joint formula: `rebot-phone-teleop` `trajectory()`, as a cross-check only (it uses one speed for all joints, a 0.2 s minimum and samples not exactly 20 ms apart).
Tests (Gemini): endpoints are exact; velocity is zero at both ends; every waypoint passes `check_waypoint`; T is minimal (one cycle shorter breaks a cap); Δq = 0 gives no waypoints.

**Inc 7. [Gemini; tests Claude] Simulated arm and fault injector** (`hivelab/arm/sim.py`, `hivelab/arm/backend.py`; Gate 1, H3; sub-plan `foundation/07-sim-arm.md`, D1-D7, approved 2026-12-17)
Adds `ArmBackendError`, `checked_protocol_array`, and the motorbridge 0.6.1 wire-encoding bounds (`PROTOCOL_Q_MAX_RAD` = 4π, `PROTOCOL_DQ_MAX_RAD_S` = 50/33 rad/s, `PROTOCOL_TAU_MAX_NM` = 36/14 N·m for RS06/RS00, read-only, never clamped; D5-D6) to `backend.py`, and builds `ManualClock`, `SimCommand` and `SimArm` in `sim.py`. `SimArm` keeps `ArmBackend`, advances only when called using its injected clock (D1), integrates unjammed joints along an exact first-order lag (default τ = 0.05 s; D2), emits status frames on a multiplied 50 Hz grid with 2 ms causal latency (`age_s > 0`, unseen values before Frame 0; D3), holds the latest delivered measured pose on `enable()` (raising `ArmBackendError` if any motor lacks a valid finite reading within `PROTOCOL_Q_MAX_RAD`), allows leaving `DAMP` only via `stop(TORQUE_OFF)` (`HOLD` and `command_position` raise `RuntimeError`; repeating `DAMP` is a no-op), cuts torque on `TORQUE_OFF` even if the clock raises while the bus is intact, logs every accepted call, and injects all seven faults (joints 1-6; D4): `set_temperature_c` (75/90/125 °C), `inject_implausible` (finite/NaN offsets for `count` frames), `set_fault_flags`, `set_jammed`, `set_feedback_paused`, `refuse_next_enable`, and `lose_bus`. Leaves gravity, inertia, self-heating, jam torque rise and the 16-bit grid to hardware verification at Gate 3 and Inc 13 (D7).
Tests (Claude): `ArmBackend` contract and protocol bounds; exact lag convergence and 50 Hz trajectory tracking/settle; every injected fault shows up in `read_state()` (or raises `ArmBackendError` on refused enable / lost bus).

**Inc 7′. [Gemini; CSV edit you; tests Claude] Name the limits by the space they act in & centralize constants** (added 2026-12-17; sub-plan `foundation/07p-limit-space-names.md`, D1-D7, approved 2026-12-17)
Rename limits by the terms of Lynch and Park (*Modern Robotics*, 2017, §2.5 & Ch. 10): joint space (`jointN` rows; fields gain the prefix `joint_`), task space (`workspace,*` tool box, reach and keep-out and `tcp,speed_max` become `task_space,*`), and arm clearance (`workspace,joint_z_min`, the floor on the origins of joints 3-6, becomes `arm_clearance,joint_z_min`). Centralize all 9 fixed station, hardware and physical constants (`N_JOINTS`, `JOINT_NAMES`, `TCP_FRAME`, `GRAVITY_M_S2`, `CONTROL_PERIOD_S`, `PROTOCOL_Q/DQ/TAU_MAX`, `FLOOR_FIRST_JOINT`) into `src/hivelab/constants.py` with no re-exports, and enforce the 3-bucket constants rule and Lynch & Park naming in `AGENTS.md`. No limit value changes; the CSV and code change in one atomic commit, which you make. "Workspace" keeps its textbook meaning, the reachable set, and names no limit.
Tests (Claude): the loader refuses every old row name; no `RobotLimits` field contains `workspace`; `constants.py` arrays are read-only with exact values and `JOINT_NAMES[FLOOR_FIRST_JOINT - 1] == "joint3"`; all tests pass with unchanged expected values.

**Inc 8a. [Claude; tests Gemini] `move_joints` command and the run log** (`hivelab/commands.py`, `hivelab/runlog.py`; sub-plan `foundation/08a-move-joints.md`, D1-D8 approved 2026-12-17; built in two parts)
Part A, the run log (D1-D3; 05b D11 Option A and D12): one SQLite file per run, `data/runs/<run_id>/run.sqlite`, in WAL mode, with four tables (`run`, `readings`, `commands`, `events`). The `run` row holds the provenance before the run starts: git commit, dirty flag and status; SHA-256 and full text of `robot_limits.csv`; SHA-256 of `robot_geometry.csv` and the URDF; backend, platform and library versions. The loop only queues rows; a writer thread commits them once per `RUNLOG_COMMIT_PERIOD_S` (1 s). A writer that fails, stops, or lets a row wait longer than `runlog,writer_lag_max` stops the move (`STOP_AND_ALERT`), so the arm never moves unrecorded.
Part B, `move_joints` (D4-D6): judge a fresh reading → `check_target` → plan from the held target, never from the measured pose → `check_waypoint` on every waypoint. A refusal before the first send raises `REFUSED`, and nothing is sent. Then stream (q, dq, gravity feed-forward at the commanded q) at 50 Hz on a fixed schedule. Each cycle judges a fresh reading (`check_state`), each joint's tracking error from its last good angle over the grace window, the run log, the Ctrl-C flag and the waypoint again, and sends only if all pass. A waypoint that fails the per-cycle re-check had already passed before moving, so something changed: the move holds and raises `STOP_AND_ALERT` (confirmed in the sub-plan, R3). Then it keeps sending q_goal until every joint reads within `settle,joint_error_max`, or holds and raises `STOP_AND_ALERT` at `settle,timeout_s` (question 11). On any failure after a send, the move first holds (`fault,stop_behaviour`: the last commanded target), then raises one `MoveFault` listing every reason of that cycle with the most severe class, the latest history and the held target; the session (Inc 8b) decides what happens next. A finished move returns a `MoveResult`: history, held target, residual, settle time, commands sent, and overruns. The replay moved to Inc 8b (D7).
Tests (Gemini), with `SimArm`: `tests/test_runlog.py` (Part A: round trip, provenance, refusals, warnings on change, health, durability) and `tests/test_commands.py` (Part B, sub-plan step 6): the success path; the plan starts from the held target; an out-of-limit goal or path leaves the command log empty; Δq = 0 sends nothing; stale feedback, tracking beyond the grace window, the settle timeout, the stop flag, a run log failure and a failed re-check each hold and raise; one implausible frame does not reach the tracking error; the temperature ladder and its most severe class; a lost bus propagates `ArmBackendError`; the history a fault returns judges the held arm.

**Inc 8b. [Claude; tests Gemini] `ArmController` session** (`hivelab/supervisor.py`; Gate 1, H1)
The Layer 2 supervisor of section 6: the four states and their transitions, the hold watchdog, the signal flag, `REFUSED` (nothing moves, the state is kept), `SAFE_PARK` (the park move's own waypoint check, else hold and alert), `STOP_AND_ALERT` (hold and alert), torque off at 125 °C, the latch, and closing a session.
As built (sub-plan `foundation/08b-arm-controller.md`, R1-R7): `ArmController.run()` is one loop that owns the arm from torque off to your `End`. It polls an `Operator` (`poll()`, `alert()`, never blocking) once per cycle for six requests: `Enable`, `MoveTo`, `TorqueOff`, `Acknowledge`, `ClearLatch` and `End`, each accepted or refused by the state table of D2. A hold is `hold_joints` in `commands.py`: every cycle judges a fresh reading as a settle cycle does, and sends the held target with gravity at it, so a hold is never unwatched while the session waits for you. After `STOP_AND_ALERT` the hold is "alerted": only `BACKSTOP` or an arm that cannot be read stops it, and `MoveTo` waits for your `Acknowledge` (R1). Enable reads three startup readings, then needs their consensus, every motor at or below 60 °C (R4), the start pose inside the limits and a healthy run log. `run()` first checks the free disk against 5 GB plus 85 MB per planned hour (`runlog,disk_free_min`). Every request and state change is logged; the replay has its own step after Inc 9 (R5): `hivelab replay <run>` (sub-plan `foundation/09b-replay.md`) runs `start_feedback` and `check_state` again over a run's readings with the run's own limits text, and checks every rebuilt decision against the run's events.
Follow-up (sci-review `FIX FIRST` and your decisions D2-D3, 2026-12-18): the alerted hold follows the frames through the faults it does not raise, so a frozen history can no longer hide a drifting or hot motor from the 125 °C backstop, and it alerts you once if a motor reaches 90 °C or the run log fails. A `MoveTo`'s goal is checked inside the hold. `check_path` (`gate.py`) checks a move's waypoints before the first send in one model pass each: planning and checking the longest path tried (767 waypoints) took 63 ms instead of 105 ms on the Windows laptop, below `feedback,age_max` = 100 ms; Inc 10 times it on the Ubuntu host.
Tests (Gemini), as `SimArm` drills: a refused command leaves the state and the command log unchanged, and the next command is accepted; `SAFE_PARK` with a clear and with a blocked park path; `STOP_AND_ALERT` never moves; 125 °C goes to torque off and LATCHED; Ctrl-C mid-move holds; LATCHED refuses to clear above 60 °C or without your confirmation; a hold longer than 60 s alerts and moves nothing.

**Inc 9. [Gemini; tests Claude] `hivelab mirror`**
Read-only: never enables, never commands. Shows live q in MeshCat (Pinocchio's own `MeshcatVisualizer`), the TCP, temperatures, feedback age and plausibility flags. Runs on `SimArm` first, to preview pose A; `--hardware` is used from Gate 3. Drawing the limits in the mirror is survey item A5, still to decide.
As built (sub-plan `foundation/09-mirror.md`, D1-D7 and R1-R4, approved 2026-12-18; built by Claude at your request, tested by Gemini):
- **Read-only:** `hivelab mirror` (`src/hivelab/mirror.py`, `src/hivelab/cli.py`) gives `run_mirror` only the arm's `read_state`.
- **Flags:** each reading is judged by `check_state`. A fault is shown with every reason and never stops the mirror; it restarts the startup consensus, so a joint moved by hand or a restarted motor recovers.
- **Rates:** readings at 50 Hz, the arm drawn at 10 Hz, a report each second, with angles in rad and degrees in parentheses.
- **The drawn arm:** the gate's URDF model with both fingers at 0, the meshes in `data/` (`data/README.md` says how to fetch them), and the `gripper_end` axes.
- **The limits:** the task-space box, the reach and keep-out cylinders and the arm-clearance floor are drawn from `RobotLimits` under `limits/`. This is survey item A5, decided at your review (R3); `--no-limits` hides them. A visual aid only.
- **Pose preview:** `--pose-rad` starts the simulated arm at a pose and reports `check_target` and the park path's `check_path` (Gate 2).
- **`--hardware`:** refused until Inc 10; it never falls back to the sim.
Tests (Gemini, since Claude built it): the default backend is the sim; `mirror` never calls `enable()` or `command_position()`; the full list is in the sub-plan, step 5.
**Later extension, decided 2026-12-11 and postponed until Inc 5 and Inc 10 exist:** a live terminal safety monitor. Per joint it shows the angle against its limits, the speed, the temperature level and the feedback age, plus the gate's status. Design constraints:
- It displays exactly the `JointState`, limits and checks that the gate uses, never its own motor reads or its own limits.
- Only one process can own the CAN bus (host ID 0xFD). So during motion the monitor shows the state the controller publishes, and it never opens the bus itself.
- Your interest, noted 2026-12-14: a read-only live telemetry dashboard (angles, torques, `t_mos`, feedback age, fault flags), fed by the same published state from the one `MotorBridgeArm` bus owner, for example beside `hivelab mirror`.

**Gate 2. Offline sign-off.** All fast tests, fault drills, Ruff and the no-mistakes gate pass on `SimArm`, with Inc 5c's measured-speed watch in place. Claude's sci-review of the gate, the trajectory, `move_joints` and the session. You approve a concrete, conservative pose A in MeshCat; it passes `check_target`, and every waypoint of the move from A to the park pose passes `check_waypoint` (the safe park's own check, Inc 8b R2).

### Phase 2: Ubuntu, torque off

Before Inc 10: create the environment on Ubuntu and run the offline tests there (Windows and Ubuntu must agree); complete `robot-setup.md` Phase B (B3, B4) and log it in `docs/hardware/b601-bringup-log.md`.

**Inc 10. [Claude; tests Gemini] `MotorBridgeArm`, read-only** (`hivelab/arm/motorbridge.py`)
Open the bus on `can0` (SocketCAN); register RobStride motors 1-6 (rs-06 ×3, rs-00 ×3; the gripper is left out of M1); a background thread polls the bus. Switch active report on for motors 1-6 when the bus is opened, and off when it is closed. `read_state()` from `get_state_snapshot()`, with the sign and offset map from `robot_geometry.csv`; the 3-sample startup consensus (section 6). It never calls set-zero, ID writes, parameter writes, storing parameters, mode changes or `enable()`; a guard test checks that. Prior art: the fake bus in `rebot-phone-teleop` `tests/test_driver.py` and `motorbridge@7aabc98` `bindings/python/tests/test_scan.py`.
Why active report rather than polling 0x7019 (decided 2026-12-15, on your delegation):
- It fills the same snapshot as the powered path, with the same frame format, decoder, sequence number and age. So M0 tests the read path the gate uses in M1, and there is one `read_state()`, not two.
- It is a runtime command: it writes no parameter and nothing to flash, and its period comes from EPScan_time, which we read and never write. Seeed's real-time follower does the same.
- To check at Gate 3: active report does not survive a power cycle, and what period J2 and J3 report at. If it persists, or you count it as a parameter write, we fall back to polling 0x7019, with the encoder-grid check.

Tests (Gemini), with a fake motorbridge object: the map is applied correctly in both directions; a stale snapshot is returned with its age, and an unseen motor reads `age_s = inf`; the consensus refuses readings that disagree; the forbidden methods are never called. A hardware test (marked `hardware`): read for 60 s with torque off and report the feedback-age percentiles, the interval between frames per joint, and the count of implausible readings.

**Gate 3. M0 at the arm, torque off, before any motor-write code.** Before each hardware session: the arm is clamped, the deck is empty, you are 1 m clear with the E-stop in reach, the PCAN DIP switch is on 120R, MotorBridge Studio is closed.
- Run `hivelab mirror --hardware` and the 60 s read.
- You confirm the six signs in MeshCat. They were measured during setup on 2026-12-11 by a torque-off direction check (all +1, `docs/hardware/b601-bringup-log.md`); here MeshCat confirms them visually.
- You measure the TCP at three poses and the height of the base origin above the table (every floor and box height assumes 0), and add them to `robot_geometry.csv`. The offsets are 0 by construction, because the zero was set at the URDF zero pose with a spirit level; the TCP measurements test their real size.
- You lock `feedback,age_max`.
- Count the implausible readings on the status-frame path. At the rate seen with 0x7019 (1 in about 1900), 60 s of six motors at 50 Hz would show about nine.
- Switch active report off, power-cycle, and confirm that no reports arrive.
- You approve before any motor-write code is written.

### Phase 3: Ubuntu, powered

**Inc 11. [Claude; tests Gemini] `MotorBridgeArm`, commands**
First, establish from the code the sign of the MIT torque term in motorbridge 0.6.1, against `rebot-phone-teleop` (Gate 1, M1). `enable()` refuses if the startup consensus fails or the measured q is outside the limits, and switches on without a jump: set MIT mode, read the arm, send the measured pose as the target with the caller's gravity feed-forward `tau_ff_nm` (computed at the measured pose, checked by the gate; Inc 3 D4), then enable (the sequence in `rebot-phone-teleop` `rebot_teleop/rs_arm.py` `enable()`). Setting MIT mode is a runtime write that is not stored. `command_position(q_rad, dq_rad_s, tau_ff_nm)` in MIT mode with the gains from the limits file; a value outside the motor's ranges raises before reaching motorbridge, which would clamp it silently (section 3). `stop(hold|damp|torque_off)`, where `hold` keeps the last commanded target and feed-forward, `damp` can only be left via `torque_off` (`hold` and `command_position` raise `RuntimeError`; repeating `damp` is a no-op), and `torque_off` transmits motor disable to the CAN bus before any clock or logging step. A feed-forward scale between 0 and 1, for the bring-up sign check only (0, 50 and 100%, Inc 13): it can only reduce the feed-forward, covers the `enable()` feed-forward as well as each command, and is written to the provenance file.
Tests (Gemini), with the fake object: the right MIT frames are sent; `enable()` with q out of limits raises; each stop behaviour maps to the right SDK call; a scale outside 0-1 raises.

**Inc 12. [Gemini; tests Claude] `hivelab move-joints`**
Uses `SimArm` by default. `--hardware` prints the SHA-256 of the limits file and the bench checklist, and needs a typed confirmation (pattern from `muse-qc-cell@f61668c` `muse_qc/bringup/first_move.py`). Options `--nudge j1 0.1` and `--to park|A`.
Tests (Claude): the default backend is the sim; `--hardware` without confirmation exits without enabling.

**Gate 4. Go / no-go before power.** Claude's sci-review of Inc 11, in a session after Inc 11 is committed, not the one that wrote it. Your bench checklist: two 3-inch clamps, the deck empty, 1 m clear, the 48 V E-stop in hand, PCAN on 120R, Studio closed. Your typed GO.

**Inc 13. [You + Claude, at the bench] M1 bring-up** (section 7, item 4)
- Stage 1: enable without a jump; joint 1 +0.1 rad from park; feedback age measured again while streaming.
- Stage 2: the gravity feed-forward sign check at 0, 50 and 100%, so that a flipped sign cannot double gravity. Change from Gate 1 (new 2026-12-15): the check is made at a pose off the hard stops and judged on the joints with the largest model torque, not on J2 at park. At the folded park pose the model gives J2 only 1.023 N·m (about 0.010 rad of sag at kp 100, the size of the settle tolerance), against J3 6.981 and J4 1.877 N·m (about 0.070 and 0.047 rad). Also, J2 and J3 read slightly below 0 at rest, so the folded arm may be sitting on its stops, which would hide the sag. Then the static hold at three poses, the 12 s soft-gain float test, and the `t_mos` heating rate logged during the holds.
- Stage 3: 10 cycles of park → pose A → park; Ctrl-C during a move.
- Note for Inc 13 (human decision 2026-12-18, step 08b R6): test `stop(DAMP)` (`kp = 0`, `tau_ff = 0`, `kd = 5 N·m·s/rad`) once over a padded clear table to measure the real arm's sink speed and settling time; if it gives a suitably gentle landing, consider upgrading 125 °C `BACKSTOP` from immediate `TORQUE_OFF` to `DAMP → wait → TORQUE_OFF` with a measured CSV row on a `sci-` branch.

**Gate 5. M1 accepted.** You inspect the provenance logs of the 10 cycles, the settle residuals (at most `settle,joint_error_max`) and the `t_mos` curve, then approve merging `sci-foundation` into `main` (a PR with a merge commit, after the no-mistakes gate), which unlocks WP1.

## 9. README sentence: alternatives

- Drafted (platform question): "Can a low-cost, vision-guided workstation built around the Seeed reBot B601-RS arm carry out chemist-validated synthesis steps (vial transfer, liquid dosing, heating, sampling) reliably and safely enough for an AI agent to run closed-loop exploratory chemistry, starting with metal-templated imine assemblies?"
- Chemistry-first: "Which combinations of diamines, aldehydes and metal salts give discrete assemblies rather than polymers, and can a low-cost agent-driven workstation find the rules within 30 reactions?" This is the Figure 1 task. It fits the follow-on grant better than this 12-week prototype, which tests the platform.
- Shorter: "Can an AI agent, using chemist-written skill files and pre-validated robot scripts on a low-cost reBot B601-RS workstation, carry out exploratory synthesis reliably and safely?"

## 10. After M1 (sketch, to be planned one feature at a time)

- Weeks 2-4 (WP1): gripper and Cartesian moves (IK); a fixed-coordinate vial-transfer core script; drivers and simulators for the syringe pumps, hotplate, stirrer and telemetry (routine once the Protocol pattern exists, so Gemini); a dosing core script with a gravimetric check.
- Weeks 4-8 (WP2): AprilTag localisation and hand-eye calibration; scripted demonstrations with perturbations, recorded as LeRobot datasets; SmolVLA fine-tuning on the laptop's RTX 5090 (24 GB); a benchmark on one bounded task.
- Weeks 9-12 (WP3): the skill-file format, a minimal Overseer, and the System 1 gate pausing for human review.

## 11. Risks

- Python timing jitter at 50 Hz on Ubuntu. M0 and Inc 13 stage 1 measure it; the fallback is motor-side profiles (ADR-0006).
- A torque loss drops the arm. Away from the park pose, torque off happens only at 125 °C, on your `TorqueOff`, or from the E-stop (section 6; a failed safe park holds since Inc 8b, R3).
- **The process dies while the motors hold** (new 2026-12-15). With `canTimeout` = 0 the motors keep their last target with nothing watching them. 6.3% of passing poses need more than J2's rated 11 N·m, so a long hold there heats it towards the RobStride 145 °C cut-out, where the arm drops. In M1 your presence covers this; revisit `canTimeout` before any hold you do not attend.
- **A refused path restarts the hold** (accepted for M1, your decision D3, 2026-12-18). A `MoveTo` whose goal passes but whose path fails a waypoint check leaves the hold, and the next hold starts new per-joint tracking timers and a new watchdog. A script repeating such a request faster than `tracking,grace_s` would hide a tracking fault; each refusal alerts you.
- **A joint whose frames stay stale or bad is blind to its temperature** (recorded 2026-12-18, Inc 8b follow-up). A bad frame's values are never used (section 6). So in an alerted hold, a joint that stops reporting, or jumps or moves faster than `feedback,jump_max` / `feedback,speed_max` and stays away from its last good angle, has its 125 °C unseen; a slow drift within those limits is followed. Behind it are you and the RobStride 145 °C cut-out.
- **A wrong gravity model pushes the arm.** The feed-forward caps bound the harm; the unit test against Seeed's zero-pose torques, then the staged sign check and the static hold in Inc 13, check sign and size before any move.
- **The feed-forward cap binds.** With joint 2 capped at 16 N·m, none of the sampled poses inside the task-space bounds needs more for the empty arm (at most 14.2 N·m); a modelled payload will need larger caps (section 6). A refusal is visible (a `SafetyViolation`), never a silent sag.
- **The overspeed watch stops correct moves** (new 2026-12-15): question 10.
- **A motor read can be wrong while reporting success.**
  - What happened: during setup, `motorbridge-cli robstride-read-param` returned 1.7e-18 rad for a joint sitting at 0.042 rad, with exit code 0. That was 1 in about 1900 reads (setup log).
  - What it means for `read_state()` and the gate: never trust a single sample. Every reading is checked for plausibility against `feedback,jump_max`, for finite values and for its sequence number (section 6). Any failure counts towards stale feedback, so motion stops (fail closed).
  - The encoder-grid test that exposed the bad reading works only on 0x7019 reads, not on the status frames the control path uses (section 3).
  - Still to check, at Gate 3: whether status frames show the same fault.
- Seeed's software changes fast (the LeRobot plugin, motorbridge 0.4 to 0.6 in months). We pin versions and read their code only from `refs/` at known commits.
