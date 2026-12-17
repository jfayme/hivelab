# ADR-0005: Safety architecture

**Status:** Accepted (2026-12-15); amended 2026-12-17 (Lynch & Park space naming, step 7′)

## Context

Seeed's joint limits disagree across the URDF, wiki, and LeRobot plugin, and none is a safety limit for a chemistry bench. In MIT mode the RobStride motors enforce no speed limit (`limit_spd` and `vel_max` act only in CSP/PP modes), Seeed's `rebot_control` enforces no software joint or workspace limits, and `motorbridge` silently clamps out-of-range MIT position, speed, gains, and torque without raising an error (`protocol.rs`). Factory `canTimeout` (`0x7028`) is `0` (off) on all motors, and the Seeed LeRobot follower resets motor zero on `calibrate()` and calls unguarded `safe_zero()` on `disconnect()`.

## Options considered

- **Single fail-closed gate + human-owned CSV limits + `ArmController` session:** Every command passes one choke point backed by human-supplied limits; no silent clamping; zeroing and stored motor parameters remain human-only.
- **Limits in a YAML editable by agents:** Rejected — agents must never guess, tune, or silently change safety bounds.
- **Relying on motor-side limits alone:** Rejected — MIT mode enforces no speed limit, `motorbridge` silently clamps rather than failing closed, and motor limits do not know the table, base keep-out, workspace box, or liquid speed caps.

## Decision

- **Single safety gate (`hivelab.safety`):** Limits are named by the space they constrain: joint space and task space (Lynch & Park, *Modern Robotics*, 2017, §2.5), and arm clearance, this project's own name for keeping joints 3-6 clear of the table (an obstacle constraint in the sense of Lynch & Park, Ch. 10); *workspace* is reserved for the robot's physical reachable set. Every motion target and every 50 Hz waypoint passes one choke point enforcing joint-space ranges, joint speed (0.35 rad/s) and acceleration (0.50 rad/s²), task-space tool speed (`task_space,tcp_speed_max` = 0.25 m/s, ISO 10218-1 reduced speed), task-space tool-point-only (`gripper_end`) box (x 0.05 to 0.53 m, y −0.50 to 0.50 m, z 0.10 to 0.65 m), horizontal reach (`task_space,reach_max` ≤ 0.5278 m, 70% reach), base keep-out radius (`task_space,base_keepout_radius` = 0.16 m, tool point only so the folded park pose passes), arm-clearance floor (`arm_clearance,joint_z_min` = 0.08 m on joints 3-6 origins), and per-joint gravity feed-forward caps (`jointN,gravity_ff_max`: 12/16/12/4/4/4 N·m; J2 raised to 16 N·m on 2026-12-14; J1 kept at 12 N·m at Gate 1). The gate fails closed and never clamps silently; out-of-range commands are refused before reaching `motorbridge`.
- **Human-owned limits only:** All 74 limits live exclusively in `tests/known_answers/robot_limits.csv`, and geometry signs, offsets, TCP positions, and base-origin height above the table live in `tests/known_answers/robot_geometry.csv`. Only the human edits reference files, and any change to motion limits, speeds, task-space or arm-clearance bounds, calibration, or stop behaviour uses a `sci-` branch.
- **Human-only motor configuration:** Setting motor zero, writing motor IDs or stored motor parameters (including `canTimeout` `0x7028` and `EPScan_time` `0x7026`), and running `motorbridge-cli` commands that enable motors are performed only by the human in MotorBridge Studio, never by code or agents.
- **No automatic return to zero:** Unguarded return-to-zero (`safe_zero()`) is forbidden. The only automatic park is on a `SAFE_PARK` thermal event (90 °C with fresh feedback and no tracking or motor fault) — in M1 by the direct joint-space path only if `check_waypoint` passes all 41 evenly spaced points with no relaxed limits (otherwise hold and alert), and after IK by the fixed route lifting to `park,z_clear` (0.50 m), retracting, rotating, and folding to zero.
- **`ArmController` session ownership (`hivelab/supervisor.py`):** A single session owns `enable()` and `torque_off`, runs commands, watches holds, manages states (`IDLE`, `MOVING`, `HOLDING`, `LATCHED`), and enforces the fault latch (cleared only on explicit human confirmation when every motor reads ≤ 60 °C, `motor,temperature_resume`). Closing a session turns torque off at the park pose; anywhere else it keeps holding and asks the human to choose between parking (if the 41-point check passes) and torque off.
- **M1 payload scope:** Payload is not modelled in M1 (under M1 gains, up to about 0.14 kg at the tool stays within the 0.01 rad settle tolerance, limited by J4); heavier loads require modelling the gripped mass and re-sizing caps later.

## Consequences

- Every future layer (chemistry scripts, WP2 LeRobot adapter, WP3 AI agent) passes through the same human-approved bounds and fail-closed checks, with the SHA-256 of `robot_limits.csv` recorded in every run's provenance.
- **Remaining risk (accepted for supervised M1):** Motor `canTimeout` (`0x7028`) stays `0` (off). If the control process dies (crash, kill, computer sleeping, or USB adapter unplugged), enabled motors keep holding their last commanded target indefinitely with nothing watching temperature. The `ArmController` supervisor cannot cover process death; in M1 human attendance with the physical 48 V E-stop covers it. Any unattended hold first requires revisiting `canTimeout` after reading the RobStride manual and running an empty-deck test.
- The tool and moving-joint floors keep links above a clear table in M1; protecting labware on a populated deck requires the whole-arm collision check against a deck model from WP1d onwards.
