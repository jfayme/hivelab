# ADR-0001: Architecture

**Status:** Accepted (2026-12-15)

## Context

HiveLab is building a vision-guided chemistry workstation around the Seeed reBot B601-RS arm (6 revolute joints plus a 1-motor gripper, RobStride RS06 on joints 1-3 and RS00 on joints 4-6 and the gripper, CAN at 1 Mbit/s). Every layer — from Milestone 1 (`move_joints`) through WP1 (vial transfer, liquid dosing, pumps, hotplate, stirrer), WP2 (AprilTag localisation, LeRobot datasets, SmolVLA), and WP3 (Overseer, skill files, System 1 gate) — must send commands through a single safety gate and run end-to-end offline against a simulated arm.

## Options considered

- **Option A — Own thin control path; LeRobot only as a WP2 adapter:** One Python package with synchronous calls, one safety choke point, and small `Protocol` interfaces with simulated implementations for every device.
- **Option B — LeRobot-centric (Seeed follower plugin as arm driver for everything):** Fastest route to LeRobot datasets and SmolVLA, with Seeed maintaining the driver. Rejected because the RS variant README marks it "still being refined", `max_relative_target` defaults to `None`, `disconnect()` calls `safe_zero()` with no collision check, `calibrate()` resets motor zeros at the current pose, the action interface works in degrees (flipping signs on joints 3-5) at 30 Hz (poor fit for dosing and servoing), and core scripts would inherit LeRobot's rapid API churn (0.4 to 0.7 in one year).
- **Option C — ROS 2 + MoveIt2:** Provides collision-aware planning, TF, and the standard ecosystem. Rejected because of its heavy build system and learning curve, conflict with keeping the stack simple in Python, and poor ergonomics for AI-agent builds.

## Decision

We adopt **Option A**: our own thin Python control stack layered as `devices` (`ArmBackend`: `SimArm | MotorBridgeArm`, plus future lab devices behind small `Protocol`s) → `motion` (Pinocchio kinematics, min-jerk trajectories) → `safety gate` → `commands` (`move_joints`, later `move_tcp` and `gripper`) → `session` (`ArmController`) → future `core scripts (WP1e)` → future `harness (WP3)`. LeRobot is used only as a WP2 `Robot` adapter calling our commands, with degree-to-radian conversion confined strictly there. From WP1d onwards, crowded-deck whole-arm collision checking stays in Python using Pinocchio with `coal` (bundled in conda-forge's build) and `batchplan` as a candidate planner.

## Consequences

- The full stack runs offline on Windows or Linux against `SimArm`; we own units, zeroing, and stop behaviour with minimal dependencies that both agents can audit easily.
- A process boundary (for example an MCP or ZMQ device server for the WP3 agent) can be added later over the same `Protocol`s without rewriting the control stack.
- Trade-off: we maintain our own ~200-line wrapper around `motorbridge` and write the WP2 LeRobot adapter separately.
