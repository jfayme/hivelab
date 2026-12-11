# Plan: foundation and first milestone (M1, guarded joint move)

Status: draft for approval, written by Claude on 2026-12-10. No code until you approve.
Branches: step 0 on `feat/setup`. Steps 1-7 on `sci-guarded-move`, because they set motion limits and stop behaviour.
Gemini brief: skipped. This plan came straight out of the set-up session.

## 1. Questions for you (please answer before approving)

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
| 0002 | Control host and OS | Windows laptop, confirmed by the M0 measurements | Ubuntu PC from day one; WSL2 (USB-CAN passthrough is fragile) |
| 0003 | Python and environments | Python 3.13; Pinocchio 3.9 from conda-forge (move to 4.0 once tested against Seeed's examples); LeRobot and torch in a separate `hivelab-vla` env for WP2 | 3.12 everywhere (Seeed's choice, but your template says 3.13 and nothing needs 3.12); one env with torch (heavy, and torch updates would touch the control path) |
| 0004 | Units, frames, robot model | SI inside; `T_a_b`; DevArm URDF at `7faab15`; meshes in data/ | Degrees inside (Seeed's scripts mix degrees and radians); LeRobot's URDF copy |
| 0005 | Safety architecture | One gate on every target and every waypoint; limits only from human-owned `tests/known_answers/robot_limits.csv`; zeroing and motor parameters human-only; no automatic return to zero | Limits in a YAML that agents can edit; relying on motor-side limits alone |
| 0006 | Low-level control and stop behaviour | Stream MIT position targets at 50 Hz with Seeed's RS gains as the starting point; on fault, the stop behaviour you choose | Motor-side position profiles (PP/CSP mode with `vlim`): robust to PC timing jitter, but the gate cannot check the path between waypoints. This is the fallback if M0 shows too much jitter on Windows |

Later, not now: localisation and hand-eye (tag family and size, eye-in-hand vs eye-to-hand); simulator for VLA data (Pinocchio/MeshCat twin vs Seeed's MuJoCo model); device-driver pattern for pumps, hotplate and stirrer; run-log and dataset format; skill-file format for the harness.

## 6. Reference values needed

Two templates sit next to this plan. Fill them in and copy them to `tests/known_answers/`.

`foundation_robot_limits_TEMPLATE.csv`, needed before any motion:
- Joint position min/max (rad). Pick values inside all three Seeed columns above, with margin for this deck.
- Joint velocity and acceleration caps (rad/s, rad/s²). Slow values for M1 are fine; we can raise them later on a sci- branch. They are used three times:
  - the trajectory is planned within them;
  - every waypoint is checked against them;
  - the **measured** joint speed is watched while moving, and an overspeed (arm falling, runaway) stops the motion.
- TCP speed cap (m/s).
- Workspace box in the base frame (m), including a z_min above the table and labware. **Decided 2026-12-11:** the workspace also stays inside 70% of Seeed's reach (754 mm with the gripper, so about 0.53 m). Still open:
  - what the reach is measured from (base axis or shoulder);
  - whether to add a keep-out cylinder around the arm's own base.
- Park pose (rad): a pose that is safe for the deck.
- MIT gains kp and kd per joint. They change how the arm moves, so you approve them. Seeed's RS config is a starting point: kp 50/150/150/50/50/50, kd 3/10/10/5/4/4.
- Settle tolerance, tracking-error bound (rad) and maximum feedback age (s).
- Motor temperature levels (°C). For comparison: the RobStride hardware cuts out above 145 °C, the LeRobot plugin uses 115 / 125 / 135 °C, and Seeed's `rebot_control` uses 80 / 125 / 140 °C. **Decided by you, 2026-12-11:**
  - **80 °C, warn.** In slow lab work the motors should run far below this, so the warning flags an anomaly such as a stall or joint 2 holding at long reach.
  - **110 °C, park and cool.** Stop the current motion, return to the zero pose by a **safe path**, disable the motors there and wait for them to cool. Holding a pose keeps current flowing, so it keeps heating the motors. The zero pose is folded and self-supporting with torque off: the arm sat there unpowered for the whole setup session with readings stable to 0.015°. A straight joint-space move to zero, as Seeed's libraries do, is **not** a safe path on a full deck. The safe path still has to be defined, for example lift to a clearance height, then the park route.
  - **125 °C, final level.** This leaves about 20 °C of margin before the motor's own uncontrolled cut-out at 145 °C. Its action is the stop behaviour below.
  - **Open:** the resume temperature after cooling, and whether resuming needs your acknowledgement.
  - In a chemistry lab, also compare with the lowest auto-ignition temperature of the solvents in use (see their SDS).
- Stop behaviour on a fault: `hold` (keep the last target), `damp` (kp = 0, kd > 0, so the arm sinks slowly) or `torque_off` (the arm falls).

`foundation_robot_geometry_TEMPLATE.csv`, measured in the read-only session (step 8a):
- The motor-to-URDF sign and offset for each joint.
- TCP position at three or more joint configurations, measured on the arm (ruler or square, ±5 mm is enough) or hand-calculated from the URDF chain.

Later (WP1e and WP3): the gripper's open/closed positions and its maximum torque for 2 mL glass vials; vial dimensions; deck positions of fixed labware; syringe volumes, valve port maps and flow-rate limits per solvent; dosing tolerance (gravimetric); hotplate maximum temperature per solvent.

## 7. M1: definition and acceptance criteria

**M0 (read-only bring-up, within M1).** Connect, read joint states with torque off, and mirror them in MeshCat. This checks CAN on Windows, the sign map, the zero, and the URDF against reality. Nothing moves under power.

**M1 accepted when:**
1. All fast tests pass against `SimArm`, through the no-mistakes gate.
2. Every out-of-limit goal and every unsafe trajectory is rejected before any command reaches the backend. The tests check the backend's command log is empty.
3. Read-only on hardware: over 60 s of reading at 50 Hz on the control PC, the 99th-percentile feedback age is below `feedback,age_max`; the sign map is verified for all six joints; FK matches the measured TCP within your tolerance at three poses.
4. Motion on hardware, with you present: 10 cycles of park → pose A → park, final error below `settle,joint_error_max`, no gate violations. Ctrl-C during a move triggers the configured stop behaviour.

## 8. Steps

Each step is one commit of under about 100 lines. Tests are written by the other model, from the test description given here.

**0. [Gemini] Rename the template and set up the environment** (`feat/setup`)
Rename `my_project` to `hivelab` in `src/`, `pyproject.toml` (`requires-python = ">=3.13"`), `environment.yml` (name `hivelab`) and `.no-mistakes.yaml`. Dependencies from conda-forge: python=3.13, numpy, pinocchio=3.9, pytest, hypothesis, ruff, pre-commit. From pip: `motorbridge==0.6.1`, `meshcat`, `-e .`.
Test: the smoke test imports `hivelab`, `pinocchio` and `motorbridge`.

**1. [Claude] Robot model**
Copy `ReBot_Arm_RS.urdf` (commit `7faab15`) into `src/hivelab/assets/rebot_b601_rs/` with `SOURCE.md` (URL, commit, sha256) and the CERN-OHL-W-2.0 licence text. `hivelab/robot/model.py`: load the URDF without meshes; `JOINT_NAMES`; `fk_tcp(q_rad) -> T_base_tcp` for frame `gripper_end`.
Tests (Gemini): FK against `tests/known_answers/robot_geometry.csv`; the rotation part of FK is orthonormal for random q; the file's sha256 matches `SOURCE.md`; wrong shape or NaN in `q_rad` raises.

**2. [Claude] Limits and safety gate**
`hivelab/safety/limits.py` loads `robot_limits.csv` into a frozen dataclass and fails on any missing or blank row. `hivelab/safety/gate.py` provides `check_target(q)`, `check_waypoint(q_prev, q_next, dt_s)` (position, velocity and acceleration caps, TCP workspace box) and `check_state(state)` (feedback age, measured joint speed against the caps, and the three temperature levels: warn, park-and-cool, final). Each raises `SafetyViolation` with a reason, and none ever clamps.
Tests (Gemini): values just inside the limits pass and just outside raise; a missing row raises; NaN raises; hypothesis tests that any q inside the limits passes `check_target`.

**3. [Claude] Trajectory**
`hivelab/motion/trajectory.py`: a min-jerk joint trajectory. Its duration is the smallest T that satisfies both caps on every joint: peak velocity 1.875·|Δq|/T ≤ v_max and peak acceleration 5.774·|Δq|/T² ≤ a_max. It samples at a fixed `dt_s`.
Tests (Gemini): endpoints are exact; velocity is zero at both ends; sampled peak velocity and acceleration stay within the caps; T is minimal (10% shorter breaks a cap).

**4. [Claude interface, Gemini implementation] Arm backend and simulated arm**
Interface, written by Claude in `hivelab/arm/backend.py`: a frozen `JointState(q_rad, dq_rad_s, age_s, temp_c)`, and `ArmBackend` with `read_state()`, `enable()`, `disable()`, `command_position(q_rad)` and `stop(behaviour)`.
Implementation, by Gemini in `hivelab/arm/sim.py`: `SimArm`, a first-order tracking lag with a set time constant, feedback latency, a command log, and fault injection (stale feedback, refused enable, frozen joint).
Tests (Claude): the sim converges to the commanded target; each injected fault shows up in `read_state()`.

**5. [Claude] `move_joints` command**
`hivelab/commands.py`: read a fresh state → `check_state` → plan the trajectory → check every waypoint before moving → stream targets at 50 Hz. On each cycle: feedback age, tracking error, measured speed, temperature and `check_waypoint`. On any failure, or Ctrl-C, call `stop(behaviour)` and raise. A temperature at the park-and-cool level instead triggers the safe park, disable and cool-down, once that path is defined; until then it stops. Then the settle check with a timeout. Return a `RunRecord` and write a provenance file to `data/runs/` (git commit, sha256 of the limits file, timestamps, commanded and measured q).
Tests (Gemini), with `SimArm`: the success path; an out-of-limit goal leaves the command log empty; stale feedback mid-move calls stop and raises; a tracking error calls stop; the provenance file contains the sha256 of the limits file.

**6a. [Claude] `MotorBridgeArm`, read-only**
Open the bus on `can0` (PCAN on Windows); register RobStride motors 1-6 (rs-06 ×3, rs-00 ×3; the gripper is left out of M1); `read_state()` from `get_state_snapshot()`, with the sign and offset map from `robot_geometry.csv`. It never calls set-zero, ID or parameter writes. A guard test checks that.
Tests (Gemini): a fake motorbridge object; the map is applied correctly in both directions; a stale snapshot raises; the forbidden methods are never called. A hardware test (marked `hardware`): read for 60 s with torque off and report feedback-age percentiles.

**6b. [Claude] `MotorBridgeArm`, commands**
`enable()` refuses if the measured q is outside the limits. Add `command_position()` (MIT mode; the gains are part of the reference values, starting from Seeed's RS config) and `stop(hold|damp|torque_off)`.
Tests (Gemini): with the fake object, the right MIT frames are sent; `enable()` with q out of limits raises; each stop behaviour maps to the right SDK call.

**7. [Gemini] CLI and MeshCat mirror**
`hivelab mirror` stays read-only: torque is never enabled; it shows live q in MeshCat and prints the TCP. `hivelab move-joints --to park|A` uses `SimArm` by default; `--hardware` needs a typed confirmation.
Tests (Claude): the default backend is the sim; `mirror` never calls `enable()`; `--hardware` without confirmation exits without moving.
**Later extension, decided 2026-12-11 and postponed until steps 2 and 6a exist:** a live terminal safety monitor. Per joint it shows the angle against its limits, the speed, the temperature level and the feedback age, plus the gate's status. Two design constraints:
- It displays exactly the `JointState`, limits and checks that the gate uses, never its own motor reads or its own limits.
- Only one process can own the CAN bus (host ID 0xFD). So during motion the monitor shows the state the controller publishes, and it never opens the bus itself.

**8. [You, attended] Hardware sessions**
Before each session: the arm is clamped, the deck is empty, you are 1 m clear with the stop in reach, PCAN DIP switch on 120R, MotorBridge Studio closed.
- (a) After 6a: run `hivelab mirror` with torque off. Move each joint by hand, record its sign and offset, measure the TCP at three poses, and fill `robot_geometry.csv`. The signs were already measured during setup on 2026-12-11 by a torque-off direction check: all six joints are +1, see `docs/hardware/b601-bringup-log.md`. Here MeshCat confirms them visually. The offsets are 0 by construction, because the zero was set at the URDF zero pose with a spirit level. Their real size is what the TCP measurements test.
- (b) After 7: a single slow move of joint 1 by +0.1 rad from park, then the acceptance run (section 7).

## 9. README sentence: alternatives

- Drafted (platform question): "Can a low-cost, vision-guided workstation built around the Seeed reBot B601-RS arm carry out chemist-validated synthesis steps (vial transfer, liquid dosing, heating, sampling) reliably and safely enough for an AI agent to run closed-loop exploratory chemistry, starting with metal-templated imine assemblies?"
- Chemistry-first: "Which combinations of diamines, aldehydes and metal salts give discrete assemblies rather than polymers, and can a low-cost agent-driven workstation find the rules within 30 reactions?" This is the Figure 1 task. It fits the follow-on grant better than this 12-week prototype, which tests the platform.
- Shorter: "Can an AI agent, using chemist-written skill files and pre-validated robot scripts on a low-cost reBot B601-RS workstation, carry out exploratory synthesis reliably and safely?"

## 10. After M1 (sketch, to be planned one feature at a time)

- Weeks 2-4 (WP1): gripper and Cartesian moves (IK); a fixed-coordinate vial-transfer core script; drivers and simulators for the syringe pumps, hotplate, stirrer and telemetry (routine once the Protocol pattern exists, so Gemini); a dosing core script with a gravimetric check.
- Weeks 4-8 (WP2): AprilTag localisation and hand-eye calibration; scripted demonstrations with perturbations, recorded as LeRobot datasets; SmolVLA fine-tuning on the laptop's RTX 5090 (24 GB); a benchmark on one bounded task.
- Weeks 9-12 (WP3): the skill-file format, a minimal Overseer, and the System 1 gate pausing for human review.

## 11. Risks

- Windows PCAN is experimental in motorbridge. M0 measures it; the fallback is an Ubuntu PC (ADR-0002).
- Python timing jitter on Windows at 50 Hz. M0 measures it; the fallback is motor-side profiles (ADR-0006).
- A torque loss drops the arm. Stop behaviour and e-stop wiring are your decision (question 3).
- **A motor read can be wrong while reporting success.**
  - What happened: during setup, `motorbridge-cli robstride-read-param` returned 1.7e-18 rad for a joint sitting at 0.042 rad, with exit code 0. That was 1 in about 1900 reads (setup log).
  - What it means for `read_state()` and the gate: never trust a single sample. Check every reading for plausibility:
    - a change since the last sample that would need more than the overspeed limit fails;
    - a value off the encoder grid, or not finite, fails;
    - an old or repeated snapshot sequence number fails.
  - Any failure counts as stale feedback, so motion stops (fail closed).
  - Still to check: whether the MIT feedback path (`get_state_snapshot`) shows the same fault.
- Seeed's software changes fast (the LeRobot plugin, motorbridge 0.4 to 0.6 in months). We pin versions and read their code only from `refs/` at known commits.
