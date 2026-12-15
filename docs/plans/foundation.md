# Plan: foundation and first milestone (M1, guarded joint move)

Status: draft for approval, written by Claude on 2026-12-10, revised 2026-12-14 with your limits and safety decisions. No code until you approve.
Branches: step 0 on `feat/setup`. Steps 1-7 on `sci-guarded-move`, because they set motion limits and stop behaviour.
Gemini brief: skipped. This plan came straight out of the set-up session.

## 1. Questions for you (please answer before approving)

Answered so far: 1 (Ubuntu 24.04 from 2026-12-14; Windows was used for setup), 2 (assembled, IDs 1-7 online, zero set 2026-12-11, gripper fitted), 3 (a physical 48 V E-stop; stop behaviour decided 2026-12-14, see section 6). Still open: 4, 5, 6, 7, 8, 9.

1. **Control computer.** Will the arm run from the Windows ProArt laptop, or from a separate Ubuntu PC? Every Seeed guide assumes Ubuntu, and motorbridge marks its Windows PCAN backend as experimental. My recommendation: start on Windows, measure in M0, and keep an Ubuntu box as the fallback (ADR-0002).
2. **Arm state.** Is the arm assembled, with motor IDs 1-7 online and zero already set in MotorBridge Studio? Which gripper is on it: Seeed's RS00 gripper or nothing yet?
3. **Emergency stop.** What is fitted: Seeed's Bleeder Module, a mains switch, nothing? Cutting the 48 V supply will probably drop the arm: with torque off it can be moved by hand, so gravity will pull joints 2-3 down. We need to decide what "stop" means (reference value `fault,stop_behaviour`).
4. **Wrist camera.** WP1 lists a RealSense D405; Figure 1 says D435. Which one? Their mounts and depth ranges differ.
5. **Leader arm.** Do you have the reBot Arm 102 leader? The proposal generates demonstrations from scripted AprilTag/IK trajectories, so it is optional.
6. **README sentence.** Keep the drafted question, or use one of the alternatives in section 9?
7. **Your template text.** The instruction you pasted stops at "For LeRobot". What does the rest say?
8. **Licence for hivelab.** The proposal promises open designs and code. MIT, BSD-3 or Apache-2.0? Seeed's URDF is CERN-OHL-W-2.0, which lets us redistribute it with its licence text.
9. **People.** Who will be present for hardware sessions, and when does the PDRA start?

## 2. Goal

Build the smallest complete path from a command to motion to a check: `move_joints(q_goal)` → safety gate → trajectory → arm backend → read back → settle check → run record. It must run entirely against a simulated arm, and also on the real arm under supervision.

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
- **motorbridge 0.6.1** has Windows wheels for Python 3.10-3.14. Its docs call the Windows PCAN backend experimental (`can0` maps to `PCAN_USBBUS1`). Since 0.6.0, `get_state_snapshot()` returns each motor's state with its age and a sequence number, which is what a fail-closed staleness check needs. MotorBridge Studio and the gateway must be closed before our code opens the bus, because they share host ID 0xFD.
- **Python 3.13 works for everything M1 needs.** LeRobot 0.7.x requires ≥3.12 and lists 3.13. motorbridge, pupil-apriltags and pyrealsense2 have cp313 Windows wheels. Pinocchio has win-64 py313 builds on conda-forge (3.9.0 and 4.0.0). The PyPI `pin` package has no Windows wheels at all.
- **Gravity model (checked 2026-12-13).** Our URDF is byte-identical to the one in Seeed's SDK. Its masses were re-measured on a real RS arm on 2026-11-23 (`reBotArm_control_py` commit `f49e6b6`), and Seeed's real-arm configs apply no correction factor. Seeed's zero-pose gravity torques (J2 1.023, J3 6.981, J4 1.877 N·m, DigitalTwin README) were reproduced by an independent numpy calculation from our URDF on 2026-12-14.
- **The motor's speed register is wrong.** Seeed's gravity calibration doc (`reBotArm_control_py/docs/gravity_calibration_rs_2026-07-17.md`) found that mechVel (0x701A) is off by 2.6-4.8× with an inconsistent sign. The gate's speed watch therefore computes speed from successive angles.
- **Community code we reuse** (survey, 2026-12-13; licences and commits in `refs/README.md`): selecting joints 1-6 (step 1), a min-jerk cross-check (step 3), a fake motor bus for tests (step 6a), the enable-without-a-jump sequence (step 6b), dry-run-by-default CLI (step 7). Each copied file keeps its copyright line, licence and a source header.
- **Prior art.** `TheMoonAstronaut/wrc` puts a VLM agent on a B601-RS. Every 50 Hz waypoint passes a fail-closed `SafetyHarness`, and the full stack runs on mocks. Its Reflex → Habit → LLM tiers are close to your System 1 gate. It is MIT-licensed and worth reading before steps 2 and 5.

## 4. Architecture options

**A. Own thin control path; LeRobot only as a WP2 adapter (recommended)**

```
harness (WP3)          Overseer, skill files, System 1 gate
core scripts (WP1e)    vial_transfer, dose, wash, tool_swap
commands               move_joints (M1), move_tcp, gripper
safety gate            limits, workspace, per-waypoint check, feedback watchdog
motion                 Pinocchio kinematics, min-jerk trajectories
devices                ArmBackend (SimArm | MotorBridgeArm), pumps, hotplate, stirrer, cameras, telemetry
```

One Python package, synchronous calls, and one safety choke point. Every device sits behind a small `Protocol` with a simulated implementation, so the full stack runs in tests. In WP2, a LeRobot `Robot` subclass calls our commands, and degree-to-radian conversion happens there and only there.
- Pros: Windows-native; testable without the arm; we own units, zeroing and stop behaviour; few dependencies; easy for both agents to read.
- Cons: we write our own wrapper around motorbridge (about 200 lines), repeating some Seeed work; the WP2 adapter is extra work.

**B. LeRobot-centric: the Seeed follower plugin is the arm driver for everything**
- Pros: fastest route to recorded datasets and SmolVLA; Seeed maintains the driver.
- Cons: all the problems in section 3 (auto return-to-zero, zero reset, degrees, no step limit by default, RS variant unfinished); a 30 Hz action interface is a poor fit for precise dosing and servoing; core scripts inherit LeRobot's API churn (0.4 to 0.7 in one year); Windows untested.

**C. ROS 2 + MoveIt2 (Seeed provides an RS integration)**
- Pros: collision-aware planning, TF, the standard ecosystem.
- Cons: needs Ubuntu, so not the laptop; heavy build system and learning curve; goes against "Python only, keep it simple"; agents handle ROS builds poorly. Reasonable for the follow-on grant if we need collision planning.

**Recommendation: A.** A process boundary (for example an MCP or ZMQ device server for the WP3 agent, as wrc does) can be added later over the same Protocols without rewriting anything.

## 5. Decisions that deserve an ADR

| ADR | Decision | My proposal | Rejected alternatives |
|---|---|---|---|
| 0001 | Architecture | Option A | B, C (section 4) |
| 0002 | Control host and OS | **Decided 2026-12-14: Ubuntu 24.04**, native (Windows was used for setup) | Windows laptop (experimental PCAN backend); WSL2 (USB-CAN passthrough is fragile) |
| 0003 | Python and environments | Python 3.13; Pinocchio 3.9 from conda-forge (move to 4.0 once tested against Seeed's examples); LeRobot and torch in a separate `hivelab-vla` env for WP2 | 3.12 everywhere (Seeed's choice, but your template says 3.13 and nothing needs 3.12); one env with torch (heavy, and torch updates would touch the control path) |
| 0004 | Units, frames, robot model | SI inside; `T_a_b`; DevArm URDF at `7faab15`; meshes in data/ | Degrees inside (Seeed's scripts mix degrees and radians); LeRobot's URDF copy |
| 0005 | Safety architecture | One gate on every target and every waypoint; limits only from human-owned `tests/known_answers/robot_limits.csv`; zeroing and motor parameters human-only; no automatic return to zero | Limits in a YAML that agents can edit; relying on motor-side limits alone |
| 0006 | Low-level control and stop behaviour | Stream MIT position targets at 50 Hz (confirmed 2026-12-14) with your gains, plus Pinocchio gravity feed-forward (decided 2026-12-14); the two-layer fault response in section 6 | Motor-side position profiles (PP/CSP mode with `vlim`): robust to PC timing jitter, but the gate cannot check the path between waypoints. This is the fallback if M0 shows too much jitter on Windows |

Later, not now: localisation and hand-eye (tag family and size, eye-in-hand vs eye-to-hand); simulator for VLA data (Pinocchio/MeshCat twin vs Seeed's MuJoCo model); device-driver pattern for pumps, hotplate and stirrer; run-log and dataset format; skill-file format for the harness.

## 6. Reference values needed

The limits live only in `tests/known_answers/robot_limits.csv` (the template was merged into it and removed on 2026-12-14). The geometry template still sits next to this plan: fill it in and copy it to `tests/known_answers/`.

**`robot_limits.csv`: decided by you on 2026-12-11 and 2026-12-14.** All 69 rows are in `tests/known_answers/robot_limits.csv`, each with its reason in the `source` column. That file is the reference; this list says how the code uses each value. The ten rows marked **new row** were added on 2026-12-14.

- **Joint ranges** (2026-12-11).
- **Joint speed 0.35 rad/s and acceleration 0.50 rad/s² on every joint.** They are used three times: the trajectory is planned within them; every waypoint is checked against them; the **measured** speed is watched while moving, so an overspeed (arm falling, runaway) stops the motion. Measured speed comes from successive angles, never from register 0x701A (section 3).
- **Tool speed 0.25 m/s** (ISO 10218-1 reduced speed). It is the binding limit for most multi-joint moves: with every joint at 0.35 rad/s the tool could reach 0.41 m/s (median) and up to 0.58 m/s. Step 3 therefore times each move by tool speed as well as joint speed.
- **Workspace, checked on the tool point (`gripper_end`) only:** box x 0.05 to 0.53 m, y -0.50 to 0.50 m, z 0.10 to 0.65 m; horizontal reach at most 0.5278 m from the base axis; base keep-out radius 0.16 m. Tool only, because at the zero pose joints 4, 5 and 6 sit 0.03, 0.10 and 0.14 m from the base axis: a keep-out applied to them would refuse the park pose.
- **Moving-joint floor** (**new row** `workspace,joint_z_min` = 0.08 m): the origins of joints 3-6 stay at least 0.08 m above the table. Heights are from the base origin, which is the bottom face of `base_link.STL`, so the table if the base sits directly on it. With the tool floor, this keeps every link above a clear table: over 7,450 random poses that pass all the checks, the lowest point of Seeed's collision meshes was 0.017 m. It does not protect labware; that needs the whole-arm check against a deck model (survey item A1, WP1d).
- **Park pose:** the folded zero pose, all joints 0 rad.
- **MIT gains:** kp 50/100/100/40/40/40 N·m/rad, kd 3/5/5/3/2/2 N·m·s/rad.
- **Gravity compensation: yes, 100%.** Each cycle adds the feed-forward torque g(q) from Pinocchio, computed at the **commanded** q (not the measured q, so sensor noise does not enter the torque). It is capped per joint (**new rows** `jointN,gravity_ff_max`: 12/16/12/4/4/4 N·m; joint 2 raised from 12 to 16 on 2026-12-14). The gate never clamps: a goal or waypoint whose feed-forward exceeds a cap is refused before motion. Inside the workspace the empty arm needs at most 14.2 N·m on joint 2 (tool more than 0.31 m out), so 16 N·m leaves a 12% margin; the other joints need at most 7.3 (J3), 1.9 (J4), 0.6 (J5) and 0.04 N·m (J6), and J1 none. The cap only bounds the model's prediction, so it limits the harm of a wrong model, not the motor's load: whatever the model leaves out, the position term supplies by sagging. Separately, 6.3% of the passing poses need more than the RS06's rated 11 N·m on joint 2, so long holds there heat the motor; the temperature ladder covers this. Checks: sign and size in unit tests against Seeed's zero-pose torques, then a supervised static hold in M1.
  - **Payload is not modelled in M1** (sizing the caps for a load is deferred). An unmodelled load is held by the position term alone; with these gains, up to about 0.14 kg at the tool sags less than the 0.01 rad settle tolerance (J4 limits it). So M1 and early vial work stay under 0.14 kg at the tool. Heavier loads need a known mass per labware item, added to the model while gripped, and caps re-sized from a design payload (for 0.5 kg at the worst pose with a 1.15 margin: J2 19.5 N·m, the others unchanged; Lavish limits check, 2026-12-14).
- **Settle tolerance 0.01 rad** (the static residual with gravity compensation is measured in M1).
- **Tracking error 0.10 rad**, counted as a fault only if it persists for a grace window (**new row** `tracking,grace_s` = 0.10 s, decided 2026-12-14: 5 cycles at 50 Hz).
- **Feedback age 0.10 s**, provisional. M1 locks it to max(0.10 s, 3 × the 99th percentile measured on Ubuntu).
- **Plausibility of each reading** (**new row** `feedback,jump_max` = 0.05 rad, decided 2026-12-14). A change between two consecutive readings larger than `jump_max` marks the reading as bad: it is counted and logged, never used, and two bad readings in a row stop motion as stale feedback. At 50 Hz and 0.35 rad/s a real joint moves at most 0.007 rad per cycle, so 0.05 rad is about 7 times the largest real step and still catches the bad reading seen on 2026-12-11 (0.5 rad, suggested earlier, would let through jumps 70 times larger than any real motion).
- **Temperatures:** 75 °C warn; 90 °C park and cool; 125 °C **torque off** (its own action, not `fault,stop_behaviour`); resume only at or below 60 °C and only after your explicit confirmation, never automatically. The RobStride hardware cuts out at 145 °C. Open: whether the `t_mos` value motorbridge reads is the 145 °C winding sensor. In a chemistry lab, also compare with the lowest auto-ignition temperature of the solvents in use (see their SDS).
- **Fault response, two layers:**
  - Layer 1 (`fault,stop_behaviour = hold`): on any fault the gate holds the **last commanded** target, never one built from live feedback, so a spurious reading cannot move the arm.
  - Layer 2 (supervisor):
    1. Holding for more than 60 s raises an alert only; nothing moves on a timer.
    2. Class A (temperature at 90 °C, with fresh feedback and no tracking or motor fault): the safe path to park below, then torque off, latched until you confirm.
    3. Class B (tracking error or collision, stale or corrupt feedback, a motor fault): hold and alert you; never move automatically.
    4. Backstop for every fault: 125 °C, a failed safe park, or the physical 48 V E-stop means torque off. With torque off, joints 2-3 drop unless the arm is folded; you accepted this on 2026-12-14.
- **Safe path to park (Option 1, a fixed route):** lift straight up to `park,z_clear` (**new row** = 0.50 m, decided 2026-12-14), retract, rotate, fold to zero. 0.50 m is inside the tool box (z at most 0.65 m) and reachable at every radius of the workspace (the highest reachable tool point is above 0.70 m everywhere). Lifting straight up needs Cartesian moves (IK), so the route is built after M1.
- **Park in M1, before IK (decided 2026-12-14):** the table is kept clear until IK exists. A Class A event parks by the direct joint-space path to the park pose (min-jerk timing only changes speed along that straight line), but only if `check_waypoint` passes the whole path, checked at 41 evenly spaced points before moving; otherwise it holds and alerts, like Class B. No limit is relaxed. Of 1,000 random paths from passing poses, 855 passed; the other 145 crossed the tool box floor (76), the x/y box (39), the keep-out (28) or the joint floor (2). None touched the table: the lowest collision-mesh point over 300 paths was 0.011 m. Self-collision and a hanging payload were not checked. Caveat for open vials (M2 onwards): folding tilts the tool.
- **Motor `canTimeout` (0x7028) stays 0** (off) for supervised M1: an enabled motor keeps its last command if the host goes silent. It is a motor parameter that only you write, in Studio, so it is not a CSV row. Revisit after reading the RobStride manual and an empty-deck test.
- **Loop rate 50 Hz** (confirmed 2026-12-14; ADR-0006). A design constant, not a CSV row; the feedback-age and jump thresholds assume it.

Still open, to be measured or read, never guessed: whether `t_mos` is the winding sensor (searched 2026-12-15: motorbridge reads it from the status frame as raw × 0.1 °C and its separate RobStride-MIT decoder calls the same field `winding_temp_c`, but no RobStride manual text was found to settle it, and the parameter dump has no temperature register; to be checked in practice in M0/M1 by watching how fast it rises under a static hold: a driver MOSFET typically heats within seconds, a winding over minutes); the gripper limits (torque, opening), to add to `robot_limits.csv` before any gripper work; the height of the base origin above the table (heights here assume the base sits on it), measured in step 8a; what the RobStride firmware does on `canTimeout`; the 99th-percentile feedback age on Ubuntu; the static settle residual with gravity compensation.

`foundation_robot_geometry_TEMPLATE.csv`, measured in the read-only session (step 8a):
- The motor-to-URDF sign and offset for each joint.
- TCP position at three or more joint configurations, measured on the arm (ruler or square, ±5 mm is enough) or hand-calculated from the URDF chain.

Later (WP1e and WP3): the gripper's open/closed positions and its maximum torque for 2 mL glass vials; vial dimensions; deck positions of fixed labware; syringe volumes, valve port maps and flow-rate limits per solvent; dosing tolerance (gravimetric); hotplate maximum temperature per solvent.

## 7. M1: definition and acceptance criteria

**M0 (read-only bring-up, within M1).** Connect, read joint states with torque off, and mirror them in MeshCat. This checks CAN on Ubuntu, the sign map, the zero, and the URDF against reality. Nothing moves under power.

**M1 accepted when:**
1. All fast tests pass against `SimArm`, through the no-mistakes gate.
2. Every out-of-limit goal and every unsafe trajectory is rejected before any command reaches the backend. The tests check the backend's command log is empty.
3. Read-only on hardware: over 60 s of reading at 50 Hz on the control PC, the 99th-percentile feedback age is measured and `feedback,age_max` is locked to max(0.10 s, 3 × that value); the sign map is verified for all six joints; FK matches the measured TCP within your tolerance at three poses.
4. Motion on hardware, with you present: a static hold first, in which the holding torque kp × (target − measured) matches the gravity model at three poses and a soft-gain hold drifts no more than `settle,joint_error_max` in 12 s (Seeed's float test); then 10 cycles of park → pose A → park, final error below `settle,joint_error_max`, no gate violations. Ctrl-C during a move holds the last commanded target (Layer 1).

## 8. Steps

Each step is one commit of under about 100 lines. Tests are written by the other model, from the test description given here.

**0. [Gemini] Rename the template and set up the environment** (`feat/setup`)
Rename `my_project` to `hivelab` in `src/`, `pyproject.toml` (`requires-python = ">=3.13"`), `environment.yml` (name `hivelab`) and `.no-mistakes.yaml`. Dependencies from conda-forge: python=3.13, numpy, pinocchio=3.9, pytest, hypothesis, ruff, pre-commit. From pip: `motorbridge==0.6.1`, `meshcat`, `-e .`. **Partly done 2026-12-11** (`e50a7bd`: rename, Python 3.13, motorbridge); still to add: pinocchio and meshcat. Conda-forge's Pinocchio is built with its collision library (coal), which the later whole-arm check needs.
Test: the smoke test imports `hivelab`, `pinocchio` and `motorbridge`.

**1. [Claude] Robot model**
Copy `ReBot_Arm_RS.urdf` (commit `7faab15`) into `src/hivelab/assets/rebot_b601_rs/` with `SOURCE.md` (URL, commit, sha256) and the CERN-OHL-W-2.0 licence text. `hivelab/robot/model.py`: load the URDF without meshes; `JOINT_NAMES`; `fk_tcp(q_rad) -> T_base_tcp` for frame `gripper_end`; `joint_origins_m(q_rad) -> (6, 3)` for the moving-joint floor; `gravity_torque_nm(q_rad) -> (6,)` from Pinocchio's `computeGeneralizedGravity`, with gravity set explicitly as a named constant `GRAVITY_M_S2 = 9.81` (source: Pinocchio's default `Model.gravity981`; the known-answer torques were computed with it, with standard gravity 9.80665, J3 would come out at 6.978 N·m, 0.003 from the known answer and outside its 0.001 tolerance). Prior art: joint selection when the URDF also has finger joints, `rebot-phone-teleop@7ffc65c` `rebot_teleop/kinematics.py` (MIT).
Tests (Gemini): FK against `tests/known_answers/robot_geometry.csv`; the rotation part of FK is orthonormal for random q; the file's sha256 matches `SOURCE.md`; wrong shape or NaN in `q_rad` raises; `gravity_torque_nm(0)` matches `tests/known_answers/robot_gravity.csv` (J2 1.023, J3 6.981, J4 1.877 N·m, tolerance 0.001), and the test names `GRAVITY_M_S2` and its source; a joint whose axis is vertical (J1 always, J5 at the zero pose) has zero gravity torque.

**2. [Claude] Limits and safety gate**
`hivelab/safety/limits.py` loads `robot_limits.csv` into a frozen dataclass and fails on any missing or blank row. `hivelab/safety/gate.py` provides `check_target(q)` (joint ranges; tool box, reach and keep-out on the tool point only; moving-joint floor on joints 3-6; gravity feed-forward within its caps), `check_waypoint(q_prev, q_next, dt_s)` (position, velocity and acceleration caps, tool speed, and `check_target`) and `check_state(state)` (feedback age, plausibility against `feedback,jump_max`, measured joint speed against the caps, and the temperature levels: warn, park-and-cool, final). Each raises `SafetyViolation` with a reason, and none ever clamps.
Tests (Gemini): values just inside the limits pass and just outside raise; a missing row raises; NaN raises; the zero pose passes `check_target` (it would fail if the keep-out were applied to joints 4-6); a pose with the tool above the floor but joint 4 below it is refused; one bad reading is not used and two in a row raise.

**3. [Claude] Trajectory**
`hivelab/motion/trajectory.py`: a min-jerk joint trajectory. Its duration is the smallest T that satisfies both caps on every joint: peak velocity 1.875·|Δq|/T ≤ v_max and peak acceleration 5.774·|Δq|/T² ≤ a_max, and the tool-speed cap. Because the path's shape is fixed, every speed along it scales as 1/T, so the tool-speed duration is T_ref × (peak sampled tool speed at T_ref) / `tcp,speed_max`. It samples at a fixed `dt_s`. Prior art for the joint formula: `rebot-phone-teleop` `trajectory()`, as a cross-check only.
Tests (Gemini): endpoints are exact; velocity is zero at both ends; sampled peak joint velocity, acceleration and tool speed stay within the caps; T is minimal (10% shorter breaks a cap).

**4. [Claude interface, Gemini implementation] Arm backend and simulated arm**
Interface, written by Claude in `hivelab/arm/backend.py`: a frozen `JointState(q_rad, dq_rad_s, age_s, temp_c)`, and `ArmBackend` with `read_state()`, `enable()`, `disable()`, `command_position(q_rad)` and `stop(behaviour)`.
Implementation, by Gemini in `hivelab/arm/sim.py`: `SimArm`, a first-order tracking lag with a set time constant, feedback latency, a command log, and fault injection (stale feedback, refused enable, frozen joint).
Tests (Claude): the sim converges to the commanded target; each injected fault shows up in `read_state()`.

**5. [Claude] `move_joints` command**
`hivelab/commands.py`: read a fresh state → `check_state` → plan the trajectory → check every waypoint before moving → stream targets at 50 Hz. Each command carries the gravity feed-forward at the commanded q. On each cycle: feedback age, plausibility, tracking error (beyond the grace window), measured speed, temperature and `check_waypoint`. On any failure, or Ctrl-C, hold the last commanded target (Layer 1) and raise; the supervisor (Layer 2, section 6) decides what happens next and never moves the arm on a Class B fault. At 125 °C, torque off. At the park-and-cool level in M1, park by the direct joint path if every point of it passes `check_waypoint`, else hold and alert (section 6); the lift route comes after IK. Then the settle check with a timeout. Return a `RunRecord` and write a provenance file to `data/runs/` (git commit, sha256 of the limits file, timestamps, commanded and measured q).
Tests (Gemini), with `SimArm`: the success path; an out-of-limit goal leaves the command log empty; stale feedback mid-move calls stop and raises; a tracking error calls stop; the provenance file contains the sha256 of the limits file.

**6a. [Claude] `MotorBridgeArm`, read-only**
Open the bus on `can0` (SocketCAN on Ubuntu); register RobStride motors 1-6 (rs-06 ×3, rs-00 ×3; the gripper is left out of M1); `read_state()` from `get_state_snapshot()`, with the sign and offset map from `robot_geometry.csv`. Joint speed is computed from successive angles; register 0x701A is not used (section 3). It never calls set-zero, ID or parameter writes. A guard test checks that. Prior art: the fake bus in `rebot-phone-teleop` `tests/test_driver.py` and `motorbridge@7aabc98` `bindings/python/tests/test_scan.py`.
Tests (Gemini): a fake motorbridge object; the map is applied correctly in both directions; a stale snapshot raises; the forbidden methods are never called. A hardware test (marked `hardware`): read for 60 s with torque off and report feedback-age percentiles.

**6b. [Claude] `MotorBridgeArm`, commands**
`enable()` refuses if the measured q is outside the limits, and switches on without a jump: set MIT mode, read the arm, send the measured pose as the target, then enable (the sequence in `rebot-phone-teleop` `rebot_teleop/rs_arm.py` `enable()`). Add `command_position(q_rad, tau_ff_nm)` (MIT mode, gains from the limits file) and `stop(hold|damp|torque_off)`, where hold keeps the last commanded target.
Tests (Gemini): with the fake object, the right MIT frames are sent; `enable()` with q out of limits raises; each stop behaviour maps to the right SDK call.

**7. [Gemini] CLI and MeshCat mirror**
`hivelab mirror` stays read-only: torque is never enabled; it shows live q in MeshCat (Pinocchio's own `MeshcatVisualizer`) and prints the TCP. `hivelab move-joints --to park|A` uses `SimArm` by default; `--hardware` needs a typed confirmation (pattern from `muse-qc-cell@f61668c` `muse_qc/bringup/first_move.py`). Drawing the limits in the mirror is survey item A5, still to decide.
Tests (Claude): the default backend is the sim; `mirror` never calls `enable()`; `--hardware` without confirmation exits without moving.
**Later extension, decided 2026-12-11 and postponed until steps 2 and 6a exist:** a live terminal safety monitor. Per joint it shows the angle against its limits, the speed, the temperature level and the feedback age, plus the gate's status. Two design constraints:
- It displays exactly the `JointState`, limits and checks that the gate uses, never its own motor reads or its own limits.
- Only one process can own the CAN bus (host ID 0xFD). So during motion the monitor shows the state the controller publishes, and it never opens the bus itself.
- Your interest, noted 2026-12-14: a read-only live telemetry dashboard (angles, torques, `t_mos`, feedback age, fault flags), fed by the same published state from the one `MotorBridgeArm` bus owner, for example beside `hivelab mirror`.

**8. [You, attended] Hardware sessions**
Before each session: the arm is clamped, the deck is empty, you are 1 m clear with the stop in reach, PCAN DIP switch on 120R, MotorBridge Studio closed.
- (a) After 6a: run `hivelab mirror` with torque off. Move each joint by hand, record its sign and offset, measure the TCP at three poses, measure the height of the base origin above the table (every floor and box height assumes 0), and fill `robot_geometry.csv`. The signs were already measured during setup on 2026-12-11 by a torque-off direction check: all six joints are +1, see `docs/hardware/b601-bringup-log.md`. Here MeshCat confirms them visually. The offsets are 0 by construction, because the zero was set at the URDF zero pose with a spirit level. Their real size is what the TCP measurements test.
- (b) After 7: a single slow move of joint 1 by +0.1 rad from park, then the static gravity hold, then the acceptance run (section 7).

## 9. README sentence: alternatives

- Drafted (platform question): "Can a low-cost, vision-guided workstation built around the Seeed reBot B601-RS arm carry out chemist-validated synthesis steps (vial transfer, liquid dosing, heating, sampling) reliably and safely enough for an AI agent to run closed-loop exploratory chemistry, starting with metal-templated imine assemblies?"
- Chemistry-first: "Which combinations of diamines, aldehydes and metal salts give discrete assemblies rather than polymers, and can a low-cost agent-driven workstation find the rules within 30 reactions?" This is the Figure 1 task. It fits the follow-on grant better than this 12-week prototype, which tests the platform.
- Shorter: "Can an AI agent, using chemist-written skill files and pre-validated robot scripts on a low-cost reBot B601-RS workstation, carry out exploratory synthesis reliably and safely?"

## 10. After M1 (sketch, to be planned one feature at a time)

- Weeks 2-4 (WP1): gripper and Cartesian moves (IK); a fixed-coordinate vial-transfer core script; drivers and simulators for the syringe pumps, hotplate, stirrer and telemetry (routine once the Protocol pattern exists, so Gemini); a dosing core script with a gravimetric check.
- Weeks 4-8 (WP2): AprilTag localisation and hand-eye calibration; scripted demonstrations with perturbations, recorded as LeRobot datasets; SmolVLA fine-tuning on the laptop's RTX 5090 (24 GB); a benchmark on one bounded task.
- Weeks 9-12 (WP3): the skill-file format, a minimal Overseer, and the System 1 gate pausing for human review.

## 11. Risks

- Python timing jitter at 50 Hz, now on Ubuntu. M0 measures it; the fallback is motor-side profiles (ADR-0006).
- A torque loss drops the arm. Torque off happens only at 125 °C, after a failed safe park, or from the E-stop (section 6).
- **A wrong gravity model pushes the arm.** The feed-forward caps bound the harm; the unit test against Seeed's zero-pose torques and the static hold in M1 check sign and size before any move.
- **The feed-forward cap binds.** With joint 2 capped at 12 N·m, 3.2% of the poses that pass the other checks are refused; this is visible (a `SafetyViolation`), never a silent sag.
- **A motor read can be wrong while reporting success.**
  - What happened: during setup, `motorbridge-cli robstride-read-param` returned 1.7e-18 rad for a joint sitting at 0.042 rad, with exit code 0. That was 1 in about 1900 reads (setup log).
  - What it means for `read_state()` and the gate: never trust a single sample. Check every reading for plausibility:
    - a change since the last sample larger than `feedback,jump_max` fails (section 6);
    - a value off the encoder grid, or not finite, fails;
    - an old or repeated snapshot sequence number fails.
  - Any failure counts as stale feedback, so motion stops (fail closed).
  - Still to check: whether the MIT feedback path (`get_state_snapshot`) shows the same fault.
- Seeed's software changes fast (the LeRobot plugin, motorbridge 0.4 to 0.6 in months). We pin versions and read their code only from `refs/` at known commits.
