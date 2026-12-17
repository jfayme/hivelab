# Robot limits explained: what each open value means, and what Seeed already does

Status: background for decisions, written by Claude on 2026-12-12. It decides nothing. Every value in `robot_limits.csv` is yours to set (AGENTS.md, "Robot safety rules").
Superseded where it differs: all values were decided by 2026-12-14 and live in [robot_limits.csv](../../tests/known_answers/robot_limits.csv); for example, the temperature levels became 75 / 90 / 125 °C, not the 80 / 110 / 125 °C used below. On 2026-12-17 (step 7′), the task-space and arm-clearance CSV rows were renamed from `tcp,speed_max` and `workspace,*` to `task_space,*` and `arm_clearance,joint_z_min` (Lynch & Park, *Modern Robotics*, 2017: *workspace* is reserved for the robot's physical reachable set).
Purpose: explain, for a reader with no robotics background, the values that were still blank in the limits template on 2026-12-12 (since decided and merged into [robot_limits.csv](../../tests/known_answers/robot_limits.csv)) and three related decisions, and report what Seeed's own code and documentation already use for each.
How it was made: a scoping review of Seeed's repositories and wiki for the B601-RS, including all 39 chapters of the Physical AI course (method and limits in section 6).

Already decided, and not repeated here: joint position ranges, the 0.5278 m reach limit, and the 80 / 110 / 125 °C temperature levels.

---

## 1. Ideas you need first

**Joints and angles.** The arm has six rotating joints (J1 at the base to J6 at the wrist) plus the gripper motor (J7). Each joint's position is an angle. The code uses radians: 1 rad ≈ 57.3°, so 0.01 rad ≈ 0.57° and 0.1 rad ≈ 5.7°.

**The tool point (TCP).** The point at the tip of the gripper that the software steers, called `gripper_end` in the robot model. In the folded zero pose it sits 0.302 m in front of the base axis and 0.218 m above the base origin.

**The base frame.** All positions are measured from the arm's base: x points the way the gripper points in the zero pose ("forward"), y points to the left of that, and z points up.

**How the motors are driven (MIT mode).** We do not tell a motor "go to 30°". We send it a target angle many times per second, and the motor behaves like a **spring and a shock absorber** pulling the joint towards that target:

> motor torque = kp × (target angle − actual angle) + kd × (target speed − actual speed) + extra torque

- `kp` is the spring stiffness: how hard the motor pulls per radian of error.
- `kd` is the shock absorber: it resists motion and stops the joint bouncing.
- The "extra torque" slot can carry a computed gravity correction (section 3.5).

**Speed is our job.** In MIT mode the motor does not limit its own speed. If the target jumps, the spring yanks the joint as fast as the motor can go. So our software must plan smooth paths and check them. This is why the speed and acceleration caps matter.

**Feedback.** Each motor reports its angle, speed, torque, temperature and status flags back over the CAN cable. Our software checks these reports continuously.

**Torque on, torque off.** With torque off (motors "disabled") the arm is limp and gravity moves it, except in the folded zero pose, which rests on itself. Cutting the 48 V supply is the same as torque off.

**The safety gate.** Every target and every point on a planned path passes through one checker, `hivelab.safety`. It **rejects** anything outside the limits and never quietly trims a target into range. Rejecting stops the run; trimming would silently send the arm somewhere you did not ask for.

**Trajectory.** The smooth curve in time from the start angles to the goal angles. We plan a "minimum-jerk" curve: it starts and ends at rest, with no sudden kicks. Seeed's own homing code uses the same curve.

---

## 2. Summary

"Needs the arm?" says whether a sensible value can be chosen without the arm. Some values are better refined later with measurements.

| Value (CSV row) | What it controls, in one line | What Seeed uses | Needs the arm? |
|---|---|---|---|
| Joint speed cap (`jointN,velocity_max`) | How fast each joint may turn | 0.2-0.5 rad/s for careful use; caps of 1.0-2.0 rad/s in faster demos | No |
| Joint acceleration cap (`jointN,acceleration_max`) | How quickly a joint may speed up or slow down | 0.2 rad/s² (MoveIt, effective) up to 4 rad/s² (streaming controller) | No |
| Tool speed cap (`task_space,tcp_speed_max`) | How fast the gripper tip may move through space | 0.1 m/s (VR teleoperation, RS) up to 0.7 m/s (fast hand-following demo) | No |
| Task-space box (`task_space,x/y/z_min/max`) | The box the tool tip must stay inside | One example: x 0.10-0.50, y ±0.30, z −0.01-0.55 m | Bench measurements only |
| Base keep-out radius (`task_space,base_keepout_radius`) | A no-go cylinder around the arm's own base | Done with the box's x_min = 0.10 m in the same example | Bench measurements only |
| Park pose (`park_pose,jointN`) | Where the arm rests and returns to | Zero pose (all joints 0) everywhere | No |
| MIT gains (`jointN,mit_kp`, `mit_kd`) | How stiff and how damped each joint is | kp 50/150/150/50/50/50, kd 3/10/10/5/4/4 | Decide now, check on the arm |
| Settle tolerance (`settle,joint_error_max`) | How close to the goal counts as "arrived" | 0.01 rad (homing), 0.035 rad (near-zero check) | Provisional now, measure later |
| Tracking-error bound (`tracking,joint_error_max`) | How far behind the plan the arm may lag mid-move | 0.05 rad start check; nothing enforced during motion | Provisional now, measure later |
| Feedback age (`feedback,age_max`) | How old a motor report may be before we stop | 0.5 s and 1.0 s, for slow high-level checks only | Measure on Ubuntu |
| Resume temperature (`motor,temperature_resume`) | When an overheated arm may work again | None: Seeed's programs end after a thermal stop | No |
| Stop behaviour (`fault,stop_behaviour`) | What the motors do when something goes wrong | Return to zero, hold, or torque off, depending on the cause | Decide now, test on the arm |
| CAN timeout (motor parameter, not a CSV row) | Whether a motor stops by itself when commands stop arriving | Off (0) in the parameter template | Decide now; you write it in Studio |
| Safe path (definition, not a CSV row) | The route back to park that cannot hit the deck | Straight joint move to zero, or a two-stage version; none knows the deck | No |
| B4 tolerance (K3 in robot-setup.md) | How much the Monday reading may differ from Friday's | 0.01-0.035 rad band in Seeed's checks | No |

Section 3 explains each line. Section 4 lists what Seeed does that we deliberately do differently. Section 5 lists the questions Seeed does not answer.

---

## 3. Each value in detail

### 3.1 Joint speed cap: `jointN,velocity_max` (rad/s)

**In plain words.** The fastest each joint may turn. 0.35 rad/s is about 20° per second: a quarter turn of the base takes about 4.5 s.

**Why it matters.** The tool tip moves at roughly *joint speed × distance from that joint's axis*. With the tool at our 0.53 m reach limit:
- J1 at 0.35 rad/s moves the tip at about 0.19 m/s, a brisk hand movement;
- J1 at 1.2 rad/s moves it at about 0.63 m/s, faster than you can react.
- Too high: harder impacts, spilled liquids, less time for you or the software to stop.
- Too low: slow experiments, but no safety cost.

**We use the cap three ways** (foundation.md, section 6):
- the trajectory is planned within it;
- every planned point is checked against it;
- the **measured** speed is watched while moving, so a joint going faster than the cap (falling, runaway) stops the motion.

**What Seeed uses.**

| Where | Value | Kind of source |
|---|---|---|
| `rebot_control` (the library behind the wiki's MIT page) | 20°/s (0.35 rad/s) default per joint; examples use 15-20°/s | code default |
| `rebot_control` return to zero | 30°/s (0.52 rad/s) peak | code default |
| `reBotArm_control_py` safe homing | 0.5 rad/s | code default |
| LeRobot plugin `safe_zero` | about 25°/s (0.44 rad/s) | derived from code: 0.5° per 20 ms step |
| ROS 2 MoveIt config for RS | 1.0 rad/s cap × 0.2 default scaling, so **0.2 rad/s** in practice | config file |
| DigitalTwin web controller | range 0.05-1.5 rad/s; the guide says to **start at 0.2-0.4 rad/s**; trajectories are kept below about 0.6 rad/s | wiki and code |
| Agent Claw (`wrc`) safety harness | 1.2 rad/s, checked on every waypoint | config file |
| Course chapter 37 (MuJoCo) | 1.4 rad/s | simulation example |
| Camera-Follow (gripper follows your hand in real time) | 2.0 rad/s, noted as tested on the real arm; the recommended range is 1.2-1.8; its config warns that J1 oscillates if pushed too fast | config file, fast reactive demo |
| Motor hardware | rated 100 rpm (10.5 rad/s); the URDF lists 50 and 40 rad/s | spec sheet; not safety values |

**What it means here.** Seeed's "first use, carefully" values cluster at 0.2-0.5 rad/s, and the MIT page asks for low speeds and small angles at first. Caps above 1 rad/s appear only in tools written for demos, most of them reactive (following a hand or a VR controller). The foundation plan already says slow values are fine for M1 and can be raised later on a sci- branch.

**Your decision.** One cap per joint. The wrist joints (J4-J6) move less mass, so they can be equal to or faster than J1-J3.

### 3.2 Joint acceleration cap: `jointN,acceleration_max` (rad/s²)

**In plain words.** How quickly a joint may change its speed. Speed is "how fast"; acceleration is "how hard it presses the accelerator or the brake".

**Why it matters.**
- **Liquids slosh when the container accelerates, not when it moves steadily.** For open vials, this cap matters more than the speed cap.
- Accelerating the arm takes extra torque on top of holding it up against gravity. Large accelerations mean torque peaks, more heating and shaking.
- Too low: moves take longer, especially short ones.

For a minimum-jerk move, the duration is set by whichever cap is stricter. Example: a 1 rad (57°) move with 0.35 rad/s and 0.5 rad/s² takes about 5.4 s. The speed cap is the binding one here: the acceleration cap alone would allow 3.4 s.

**What Seeed uses.**
- MoveIt RS config: 1.0 rad/s² × 0.2 scaling, so **0.2 rad/s²** in practice.
- DigitalTwin streaming controller: 4.0 rad/s², with a jerk limit of 30 rad/s³.
- At the tool rather than per joint: Camera-Follow limits the tip to 3.2 m/s²; the VR teleoperation RS profile to 0.3 m/s².
- `rebot_control` and the homing routines have no explicit cap. Their smooth curves and minimum durations (3 s for `rebot_control`'s return to zero) limit acceleration indirectly.

**Your decision.** One cap per joint. For a chemistry deck with open vials, err low. This is easy to raise later, after watching real moves with water in a vial.

### 3.3 Tool speed cap: `task_space,tcp_speed_max` (m/s)

**In plain words.** The fastest the gripper tip may travel through space, whichever joints produce the motion. The joint caps alone do not bound this: several joints turning together can add up.

**What Seeed uses.** Only the two reactive demos cap the tool speed:
- the VR teleoperation RS profile, labelled "experimental, moderate speed", limits the tip to 0.1 m/s;
- Camera-Follow allows 0.10-0.70 m/s (recommended 0.35-0.65, default 0.70).

The motion libraries (`rebot_control`, `reBotArm_control_py`, MoveIt) have no tool-speed cap. The Pinocchio demos print the tool speed but do not limit it.

**Outside reference, not from Seeed.** Industrial robot standards use 0.25 m/s as the "reduced speed" for working near people (ISO 10218-1, manual or teach mode). It is a common anchor for "slow enough to react".

**Your decision.** One number in m/s. It is checked on every planned point using the robot model.

### 3.4 Task-space box (`task_space,x_min` … `z_max`, m) and base keep-out radius (`task_space,base_keepout_radius`, m)

**In plain words.** The box is the region of the bench the tool tip may enter, in base-frame coordinates (section 1). The keep-out radius is a no-go cylinder around the arm's own base, so the gripper never reaches back into the arm's base, cables or clamp. Both apply together with the 0.53 m reach limit you already chose; the strictest one wins.

**Why it matters.**
- `z_min` is how close the tool may come to the table and labware. Too low and it scrapes the deck; too high and it cannot reach the vials.
- `x/y` keep the arm off walls, the camera tripod, the hotplate, cables, and you.
- **The tool tip is not the only part that can hit things.** The elbow can dip below the table while the tip is still above it. Seeed's Agent Claw harness checks every joint's position against the table, not just the tip. Our foundation plan currently checks only the tip, so consider adding the elbow check.

**What Seeed uses.**
- The only concrete set is from Agent Claw (`wrc`):
  - box x 0.10-0.50 m, y −0.30-0.30 m, z −0.01-0.55 m;
  - table at z = 0 and a 0.02 m table clearance;
  - optional keep-out boxes, for example around a camera tripod.
  - Its x_min of 0.10 m acts as the base keep-out.
  - It allows a controlled dip below the clearance only during a grasp.
- `rebot_control` states plainly that it has **no** software joint or workspace limits.
- The MIT page warns: stay within roughly 70% of the reach. Beyond that, joint 2 can hit its stall protection and the arm can drop. (Why, in numbers: section 3.5.)

**What it means here.** These numbers depend on your bench, not on the arm. You need:
- where `base_link`'s origin sits relative to the table surface (check in MeshCat);
- the height of the tallest labware the gripper must clear;
- where fixed items stand.

**The park pose must be inside the allowed region.** In the zero pose the tool is 0.302 m from the base axis, so a keep-out radius larger than that would forbid the park pose.

**Your decision.** Six box numbers and one radius, from a sketch of the deck with measurements.

### 3.5 MIT gains: `jointN,mit_kp` (N·m/rad) and `jointN,mit_kd` (N·m·s/rad)

**In plain words.** The spring and shock-absorber settings from section 1. kp = 150 means 1.5 N·m of pull for every 0.01 rad of error.

**Why it matters.**
- **kp too high:** in a collision, the motor pushes back hard, up to its peak torque (36 N·m on J1-J3). It is also more likely to shake.
- **kp too low:** sloppy tracking and **sag under gravity** (below).
- **kd too low:** the joint overshoots and bounces. The course says kd must never be 0 for position control, or the motor can oscillate out of control.
- **kd too high:** amplifies sensor noise into buzzing.
- **Gains and signs.** Seeed's Pinocchio page warns that large gain changes with a wrong joint sign cause violent motion, so tune one joint at a time. Our signs were verified on 2026-12-11, which removes that particular risk.

**Gravity sag.** With no gravity correction, a joint that must hold the arm up settles below its target by about *gravity torque ÷ kp*. Seeed's Isaac Sim model gives the worst-case gravity torque (arm fully stretched, no payload) as about:
- 15 N·m on J2;
- 6.7 N·m on J3;
- 2 N·m on J4.

With Seeed's gains, that is a worst-case sag of:
- J2: 15/150 = 0.10 rad (5.7°), which is several centimetres at the tool;
- J3: 0.045 rad;
- J4: 0.04 rad.

Within 70% of reach the sag is smaller, but not negligible. Confidence: medium, because it is a simulation figure for the worst pose, not a measurement.

**Why Seeed asks for the 70% limit, in numbers.** The same torques explain it. J2's motor (RS06) is rated for 11 N·m continuously. Holding the arm fully stretched needs about 15 N·m, more than it can sustain. The motor heats up and eventually trips its stall or over-temperature protection, and the arm drops.

**What Seeed uses.**

| Source | kp (J1-J6) | kd (J1-J6) |
|---|---|---|
| `reBotArm_control_py`, `rebot_control`, LeRobot plugin, ROS 2 driver (all agree) | 50 / 150 / 150 / 50 / 50 / 50 | 3 / 10 / 10 / 5 / 4 / 4 |
| DigitalTwin controller | **80** / 150 / 150 / 50 / 50 / 50 | **5** / 10 / 10 / 5 / 4 / 4 |
| LeRobot, when gravity correction is on | 50 / 50 / 50 / 30 / 50 / 50 | 3 / 5 / 5 / 3 / 4 / 4 |

- DigitalTwin raised J1's gains because they *measured* direction-dependent friction in J1 that the default could not overcome.
- When gravity is corrected separately, the springs can be softer, which is safer in a collision.
- `rebot_control` sends **no** gravity correction. `reBotArm_control_py`'s pose controller does.

**Your decision.** Start from Seeed's common set, or from DigitalTwin's set if J1 sticks. Confirm on the arm with one slow joint at a time (foundation Inc 13).

**This also raises a design question for the foundation plan:** do we send a gravity correction (computed by Pinocchio, which we already use)?
- **With it:** tight settle tolerances, and softer, safer gains.
- **Without it:** the settle and tracking limits (3.6) must allow for the sag above.

### 3.6 Settle tolerance, tracking-error bound and feedback age

A driving analogy for the three:
- **tracking error** is how far you are behind your planned schedule during the trip;
- **settle tolerance** is how close to the parking spot you must stop to count as parked;
- **feedback age** is how old your last GPS fix is.

**Settle tolerance: `settle,joint_error_max` (rad).** After a move, every joint must come within this distance of its goal within a time limit, or the run fails.
- Too tight: false failures, especially from gravity sag (3.5).
- Too loose: the gripper can be millimetres to centimetres off a vial without anyone noticing.
- At the tool, the error is roughly angle × distance: 0.01 rad at 0.3 m is 3 mm.
- What Seeed uses:
  - `reBotArm_control_py` homing waits up to 3 s for every joint to be within 0.01 rad of zero (then carries on regardless; section 4);
  - DigitalTwin counts the arm as "near zero" within 2° (0.035 rad) and below 0.15 rad/s before it allows the motors to switch off;
  - the VR teleoperation RS profile accepts a return to zero within 2°, with the comment that this must never be loosened to hide a residual error;
  - MoveIt demos plan to goals within 0.01 rad;
  - gripper checks use 0.12-0.18 rad.
- Seeed advertises 0.1 mm repeatability at the tool. That is a sales figure, not something we have verified.

**Tracking-error bound: `tracking,joint_error_max` (rad).** During a move, the measured angle may lag the planned angle by at most this much. A larger gap means the arm is blocked (collision), overloaded, or not responding, so we stop.
- Too tight: false stops from normal lag and sag.
- Too loose: the arm keeps pushing into an obstacle for longer.
- What Seeed uses: MoveIt refuses to start a trajectory if the arm is more than 0.05 rad from its start point. The ROS 2 driver reports the tracking error but does **not** stop on it. I found no Seeed code that stops a move because of tracking error.

**Feedback age: `feedback,age_max` (s).** The age of the newest motor report. Stale data means the software is steering blind.
- Unseen motion = speed × age. At 0.35 rad/s:
  - a 0.02 s old report hides 0.007 rad;
  - a 0.5 s old report hides 0.17 rad (10°).
- What Seeed uses:
  - DigitalTwin refuses to start teleoperation if feedback is more than 0.5 s old;
  - its AI tool server uses 1.0 s;
  - VR teleoperation stops following after 0.5 s without a heartbeat;
  - Camera-Follow treats a camera image older than 0.12 s as "hand lost";
  - `rebot_control` switches the motors off at once on any communication error.
  - These are thresholds for higher-level inputs (operator, camera, AI), not for the motor-feedback loop itself. I found no Seeed limit on the age of motor feedback.
- Related setting, not in the CSV: how often we send commands.
  - Seeed's libraries run at 200 Hz (`rebot_control`), 500 Hz (`reBotArm_control_py`) or 100 Hz (ROS 2).
  - Our plan says 50 Hz, which is a command every 20 ms. That is fine at slow speeds, but it is a choice to confirm.
- The M1 acceptance test already measures the real feedback age on the control computer (99th percentile over 60 s). The limit should be set from that measurement, with margin.

**Your decision.** Provisional values now, refined after the first hardware session. Choose the settle and tracking values together with the gravity-correction question in 3.5.

### 3.7 Resume temperature: `motor,temperature_resume` (°C)

**In plain words.** After the 110 °C park-and-cool, the temperature at which the arm may work again. Also decide whether a person must confirm the restart.

**Why it matters.** A motor heats with the square of its current. Holding the arm up costs current even when nothing moves, so a joint that has cooled only slightly heats back up quickly. That causes repeated stop-start cycles near the limit.

**What Seeed uses.**
- None of Seeed's programs resume by themselves. After a thermal return to zero, they switch the motors off and the program ends; a person restarts it.
- `rebot_control` re-arms its 80 °C warning only after the temperature has dropped 2 °C below it ("hysteresis", so the warning does not flicker on and off).
- Seeed's own sources disagree on the warning level: the wiki's MIT page says 80 °C, but `rebot_control`'s configuration file says 110 °C. The levels in the LeRobot plugin are higher still (115 / 125 / 135 °C).
- The arm's rated ambient temperature is −20 to 50 °C.

**An open question about the sensor.** motorbridge reads one temperature per RobStride motor and labels it `t_mos`. Seeed's code and wiki call it the "MOS" temperature, meaning the power electronics. The motor's own 145 °C protection is described as the *winding thermistor* temperature. Whether these are the same sensor is not stated anywhere I looked; the RobStride manual should answer it. Each status frame also carries the motor's own over-temperature flag, which we can watch as well.

**Your decision.** One temperature, plus whether a human acknowledgement is required. Cooling time from 110 °C is unknown until measured.

### 3.8 Stop behaviour on a fault: `fault,stop_behaviour` (hold | damp | torque_off)

**In plain words.** What the motors do the moment our software detects a problem it cannot route around.
- **hold:** keep the last target, springs on. The arm freezes in place.
- **damp:** springs off (kp = 0), shock absorbers on (kd > 0). The arm sinks under gravity, slowed by the damping.
- **torque_off:** motors off. The arm falls freely, except in the folded zero pose. Cutting the 48 V supply has the same effect.

**How fast does "damp" sink?** Roughly gravity torque ÷ kd. For J2 at full stretch with kd = 10, that is 15/10 = 1.5 rad/s; at a moderate 5 N·m, it is 0.5 rad/s. So with Seeed's kd values, "damp" is not necessarily slow. Confidence: medium, because friction, which slows it, is ignored. It must be measured before relying on it.

| Situation | hold | damp | torque_off |
|---|---|---|---|
| Arm folded at park | stays | stays | stays (self-supporting) |
| Arm extended over the deck | stays; motors keep heating | sinks onto the deck at a speed set by kd | falls onto the deck |
| Motor or power fault | may be impossible | may be impossible | what you get anyway |
| Software or computer crash | what happens anyway while the CAN timeout is off (3.9) | not available | only if the CAN timeout is set |

**What Seeed uses.** Seeed chooses by cause. The options include a fourth one, *return to zero*: an active, slow move home, which needs working motors and good feedback.
- `rebot_control`:
  - Esc, the first Ctrl+C, or a stop request: slow return to zero, then motors off.
  - A second Ctrl+C: motors off at once.
  - **Communication error: motors off at once, no return.**
  - 140 °C: motors off at once.
- DigitalTwin:
  - It switches the motors off only after a *verified* return to zero.
  - **If homing fails, it keeps the motors on (hold) so the arm cannot fall**, and tells you to use the physical emergency stop.
  - Stale feedback: it holds.
- LeRobot plugin: overheating stops the control loop; disconnecting then runs `safe_zero`. Above the emergency temperature, it switches torque off.
- Course, chapter 4 (rules for the person at the arm): cut the power at once if the arm shakes violently, stalls against a limit, or drops suddenly.
- Course, chapter 17: stop between actions rather than leaving the arm stopped in mid-air while loaded.

**What it means here.** This choice is tied to:
- your physical emergency stop (question 3 in foundation.md, still open), which by cutting power is always torque_off;
- the CAN timeout (3.9).

A common pattern is hold for software-detected faults where the motors still work, and the physical stop for everything else. Return to park is a separate, higher-level action, used for the 110 °C case.

**Your decision.** One value now, tested on the arm with the deck empty. Measure the damp sinking speed before choosing damp.

### 3.9 CAN timeout (RobStride parameter `canTimeout`, 0x7028): not a CSV row

**In plain words.** A dead-man's switch inside each motor. If no command arrives for this long, the motor acts by itself. 0 means off. The unit is 1/20000 s, so 20000 means 1 s.

**Why it matters.** It decides what happens if our program crashes, the USB-CAN adapter is unplugged, or the laptop freezes.
- **Off (0, current setting):** each motor keeps obeying the last command. In MIT mode, the expected result is that the arm holds the last target, stiffly, until someone cuts the power.
  - Advantage: it does not drop.
  - Risk: it stays powered and heating, and nothing reports a problem.
  - Confidence: medium; to confirm in a supervised test.
- **On:** after the timeout, the motor does what RobStride defines. I did not find this documented in Seeed's sources; check the RobStride manual. It is probably a stop that removes torque, which would drop an extended arm.
  - Our control loop would then have to keep sending commands even when the arm is idle, or the motors would time out.

**What Seeed uses.**
- The parameter template in MotorBridge Studio writes 0 (off). It was written to your motors on 2026-12-11.
- motorbridge documents the parameter as "default 0; 20000 means 1 s".
- Studio's motor panel offers a CAN-timeout setting, pre-filled with 800 ms.
- No Seeed page discusses the trade-off.

**Your decision.** Keep it off, or set a value. Writing a motor parameter is done by you in MotorBridge Studio (AGENTS.md); the software never writes it.

### 3.10 "Safe path" back to park: a definition, not a CSV row

**In plain words.** The route the arm takes home at 110 °C (and possibly on a normal stop). It must not hit labware wherever the arm happens to be. A straight line in joint angles, which is what most libraries do, can sweep the gripper through vials.

**What Seeed uses.** Each of these knows only the arm, not your deck:
- `reBotArm_control_py` and `rebot_control`: a straight, smooth joint move to zero.
- LeRobot plugin `safe_zero`: **two stages.** First the base and wrist joints (J1, J4, J5, J6) go to zero, then the shoulder and elbow (J2, J3) fold.
- DigitalTwin: the same straight move, then a check that the arm really arrived before switching the motors off.
- MoveIt (ROS 2): plans around obstacles, if you give it a model of the deck.
- The setup guides also say to "check the path from the current pose to home is clear" before starting.

**Options for us.**
1. **Fixed route:** lift straight up to a clearance height, retract, then rotate and fold. Simple and predictable, but only safe if nothing ever stands in the swept volume.
2. **Taught route:** waypoints checked once on the real deck. Same idea as option 1, tailored to the deck.
3. **Collision checking against a deck model:** handles any start pose, but needs an accurate, maintained model of the deck. This is a later work package.

Option 1 or 2 is enough for M1. Our foundation plan already rules out an automatic straight return to zero.

**Your decision.** A plain description of the route, which I then turn into a plan step.

### 3.11 B4 tolerance (K3 in robot-setup.md, suggested 0.01 rad)

**In plain words.** On Monday you will read the joint angles on Ubuntu and compare them with Friday's reading on Windows. This number is the largest difference still counted as "the same".

**What B4 can and cannot catch.**
- **Can catch:** a lost or changed zero, a wrong unit or scale, or a disturbed arm.
- **Cannot catch swapped motor IDs.** In the zero pose every joint reads close to 0, so swapped joints look identical. The hand-move check on 2026-12-11 already verified the ID mapping.
- **Expected difference:** about zero. One encoder step is 0.00004 rad. Friday's power cycle moved nothing by more than 0.00008 rad. The joints are limp with torque off, though, so a bump of the arm will move them.

**What the size means.**

| Tolerance | At the tool (J1, tool at 0.3 m) | Behaviour |
|---|---|---|
| 0.001 rad | 0.3 mm | Flags even a light touch |
| 0.01 rad (suggested) | 3 mm | About 130× Friday's spread. Same as Seeed's homing settle check. Catches any zero problem |
| 0.035 rad (2°) | 10 mm | DigitalTwin's "near zero" check. Starts to hide small offsets |

**Your decision.** One number, before Monday.

---

## 4. Things Seeed's code does that we deliberately do differently

These are not criticisms of Seeed's demos, which have other goals. They are the reasons our safety gate exists. Each was found in the source at the commits listed in section 7.

| Seeed behaviour | Where | Why it matters here |
|---|---|---|
| Joint targets outside the limits are **trimmed into range silently** | LeRobot plugin, `send_action` | You would not learn that the arm went somewhere other than where you asked. We reject instead (AGENTS.md: never clamp). |
| A failed position read returns **0.0**, which looks exactly like "at zero" | `reBotArm_control_py`, `get_positions` | A safety check could approve a move from a wrong start. We saw a spurious near-zero read on 2026-12-11 (1 in about 1890 reads), so we validate every reading and fail closed. |
| A motor whose temperature cannot be read is **skipped** in the check | LeRobot plugin, `_read_motor_temperatures` | A dead sensor would look like a cool motor. A missing reading must stop motion. |
| Homing that runs out of time **prints a message and carries on** | `reBotArm_control_py`, `safe_home` | The arm may not be where the code assumes. |
| No software joint or workspace limits | `rebot_control` (stated on the wiki) | Everything rests on the person typing the targets. |
| Entering position-velocity mode **writes motor parameters** (speed limit, loop gains) | `reBotArm_control_py`, `_write_pv_params` | Our rule is that only you write motor parameters. Never use that mode through Seeed's library on this arm. |
| The motor's reported speed is unreliable on RobStride firmware; Seeed computes speed from successive positions | `reBotArm_control_py`, comment in `get_velocities` | Our measured-speed watch (3.1) should do the same, and check for the jumps a bad read produces. |

---

## 5. Questions Seeed does not answer

1. Is the reported temperature the winding or the power-electronics temperature (3.7)? → RobStride manual.
2. What exactly does a RobStride motor do when `canTimeout` expires (3.9)? → RobStride manual, then a supervised test.
3. How fast does the arm sink in "damp" with our kd values (3.8)? → measure, deck empty.
4. How long does a motor take to cool from 110 °C (3.7)? → measure.
5. How large is the real gravity sag and the real feedback age on our computer (3.5, 3.6)? → M1 hardware session.
6. Where is `base_link`'s origin relative to the table (3.4)? → MeshCat, or a ruler on the arm.

---

## 6. Method and limitations

**Question.** For each open safety value, does a Seeed source already give an answer, and what reasoning or evidence stands behind it?

**Review type.** A scoping review limited to Seeed's own sources and the repositories Seeed's wiki links to for the B601-RS. It is not a review of the academic literature. The one non-Seeed figure (ISO 10218-1 reduced speed) is marked as such.

**Sources and dates.** All sources were read on 2026-12-12 at the commits in section 7:
- 21 repositories;
- the English B601-RS wiki pages;
- all 39 chapters of the Physical AI course, from the wiki's source repository.

Excluded: pages specific to the B601-DM arm (Damiao motors), the T701 arm, and the paper-reading series. DM values appear only where they contrast with RS values.

**Search.**
- Configuration files: every YAML, SRDF and config file in the repositories was listed and read where relevant.
- Code: keyword searches, then reading the matching functions in full. Keywords: speed, velocity, acceleration, limit, tolerance, settle, timeout, stale, temperature, damp, disable, emergency, home, park, workspace, kp, kd, canTimeout.
- Wiki and course: the same keywords across all pages. Matching sections were read in full: chapters 2, 4, 11, 17, 22, 34, 37 and 39, and the MIT, Pinocchio, Getting Started, Agent Claw, Web Simulator and ROS 2 pages.

**Limitations.**
- **Purpose of the sources.** Seeed's values are written for demonstrations and teaching, not for a chemistry station. None of them is a safety limit for this station (AGENTS.md).
- **Disagreements.** Seeed's sources disagree with each other in places: the warning temperature (80 vs 110 vs 115 °C), J1's gains (50 vs 80), and speed caps (0.2 to 1.4 rad/s).
- **Code read, not run.** Behaviour is inferred from reading the code, not from running it.
- **Fast-moving code.** Several repositories changed in the past month, so values may already differ.
- **Third-party repositories.** Five are not maintained by Seeed, though Seeed's wiki links to them: `rebot_control` and Visual-Grasping (LAN-GER), DigitalTwin and Camera-Follow (Yang-Ci), and Agent Claw (TheMoonAstronaut/wrc).
- **Late search.** Four repositories were searched only after the first draft. One was the source of the tool-speed figures (Camera-Follow), and the draft wrongly said Seeed had none. That section was corrected.
- **Keyword search.** A section that uses none of the keywords could have been missed.
- **No motor manual.** `refs/datasheets/` holds no RobStride manual yet, so the questions about motor-side behaviour stay open (section 5).
- **Estimates.** The gravity-sag and damp-speed figures are my estimates from a Seeed simulation model, labelled with their confidence.
- **Copyright.** The course text is Seeed's copyright, so it is paraphrased here, not copied.

---

## 7. Sources

Wiki pages (source: `Seeed-Studio/wiki-documents` at `448cd6d`, `sites/en/docs/Robotics/Robot_Kits/reBot_Arm/`):
- MIT control (`rebot_control`): https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/
- Pinocchio and MeshCat: https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/
- Getting started: https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/
- Agent Claw: https://wiki.seeedstudio.com/wrc_demo_tutorial/
- Web control (DigitalTwin): https://wiki.seeedstudio.com/rebot_arm_b601_rs_web_simulator_developer_guide/
- ROS 2 integration: https://wiki.seeedstudio.com/rebot_arm_b601_rs_ros2_integration/
- Course chapters: https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_chapter_N/ (N = 1-39; introduction at https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_introduction/)

Repositories (clone, commit read, files used):

| Repository | Commit | Used for |
|---|---|---|
| Seeed-Projects/reBotArm_control_py | `131dcf2` | `config/rebotarm_rs.yaml` (gains, 500 Hz); `controllers/rebotarm_endpose_controller.py` (`safe_home`, gravity correction); `actuator/rebotarm.py` (read fallback, parameter writes, speed note) |
| LAN-GER/rebot_control | `a901ec1` | `config/rebotarm_rs.yaml` (temperatures, return to zero, 200 Hz); `rebot/controller.py` (speed defaults, stop handling, no gravity correction) |
| Seeed-Projects/lerobot-robot-seeed-b601 | `0da1a1a` | `config_seeed_b601_rs_follower.py` (gains, temperatures); `seeed_b601_follower.py` (`safe_zero`, clipping, temperature check) |
| Seeed-Projects/reBotArmController_ROS2 | `4a2b31b` | MoveIt `joint_limits_rs.yaml`, `moveit_controllers_rs.yaml`, `rebotarm_rs.srdf` (home pose); `rebotarm_hardware.yaml` |
| Yang-Ci/ReBot_Arm_DigitalTwin_RS | `f1b95a6` | `hardware_manager.py` (homing tolerances, stale feedback, speed limits); `rebotarm_hardware.yaml` (J1 gains, acceleration and jerk limits) |
| TheMoonAstronaut/wrc | `723121f` | `configs/demo.yaml` (workspace box, table clearance, speed cap); `src/wrc_demo/safety/harness.py` |
| Seeed-Projects/reBot-Isaacsim | `399a029` | `usd/RS-rebot-dev-arm/evidence/gravity_droop.json` (worst-case gravity torques) |
| Seeed-Projects/reBot-DevArm | `afdbca9` | URDF limits (the RS URDF is unchanged since our pinned `7faab15`) |
| motorbridge/motorbridge | `7aabc98` | RobStride status frame and register table (`canTimeout`, temperature field) |
| motorbridge/motorbridge-studio | `401a6c6` | CAN-timeout field |
| Yang-Ci/reBot_RS_Camera-Follow | `fdf05b3` | `config/follow.yaml` (tool and joint speed caps, tool acceleration, camera staleness) |
| Seeed-Projects/lerobot-teleoperator-rebot-vr | `4b84c48` | `config/rs_mit_split.yaml`, `dual_rs_mit_split.yaml` (tool speed and acceleration, return-to-zero tolerance, heartbeat) |
| Others searched, nothing new found | — | rebot_arm_webui `06807f6`, reBot_RS_Sim `176869a` (mobile base only), AI_Robotics_Academy `31101a9`, reBot-DevArm-Grasp `52714f6`, lerobot-teleoperator-seeed-b601 `40600d7`, rebot-arm-dli-isaacsim `6235773`, Borot-Arm_Mujoco `7456d8b` (DM copy of the ROS 2 driver), reBot-B601-Agent-Guide `e49e28c`, Rebot-Arm-B601-Visual-Grasping `6b6d0da` (its ±0.6 m "workspace" only filters camera grasp candidates; it is not a safety box) |
