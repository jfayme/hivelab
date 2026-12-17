# Evidence for `feedback,speed_max`, 2026-12-17

This script produces the numbers behind the provisional value of the `feedback,speed_max` row (question 10 of `docs/plans/foundation.md`, used by Inc 5c). Claude wrote and ran it on 2026-12-17 on the Windows development laptop. It is kept so the numbers can be reproduced, and nothing imports it. On 2026-12-17 you chose 0.5 rad/s as a provisional value, to be locked at Inc 13 from the measured speed of correct powered moves.

## Run

In the `hivelab` environment, from the repository root (no arguments, seed 7; it takes about 25 s):

```
python notebooks/speed-max-2026-12-17/speed_max_evidence.py
```

It reads `tests/known_answers/robot_limits.csv` through `load_limits()`. It needs no `feedback,speed_max` row, and gives the same output with or without one. Running it twice gave identical output.

## Method

The measured-speed watch compares each joint's speed between two good frames, `|Δq| / Δt` over the true time between them, with `feedback,speed_max`. A value that is too low stops correct moves. A value that is too high lets a falling joint move further before something stops it. The script bounds the value from both sides.

**A. Lower bound: how fast correct moves look.** 25 planned moves (`min_jerk_trajectory`, real limits, 0.35 rad/s cap) to random goals that pass `check_target`. Each is streamed on `SimArm` at 50 Hz and followed by a 1 s hold, which gives 14,282 frames. The script computes the speed between successive frames from frame times (`read_time_s - age_s`), in four cases:

1. `SimArm` as it reports today: exact float64 angles.
2. The angles passed through motorbridge's 16-bit status decoding (decoded in float32, widened to float64).
3. Case 2 plus Gaussian noise on the frame times, standard deviation 0.3 ms.
4. Case 2 plus 1.0 ms of frame-time noise. The real jitter is not known yet; Gate 3 measures it.

**B. Upper bound: a joint that loses torque.** For each of 1,071 random poses that pass `check_target` (out of 6,000 drawn inside the joint ranges), the script takes one joint at a time and lets it fall from rest under gravity while the other joints hold. Its acceleration is α = g_i / M_ii, from Pinocchio (`gravity_torque_nm` and the joint-space mass matrix). It then finds the time until the first check fires, and how far the tool point (`gripper_end`) has moved by then:

- the jump check (`feedback,jump_max` / 20 ms = 1.25 rad/s, which needs two bad frames in a row: + 2.5 frames);
- the tracking check (error above `tracking,joint_error_max` for `tracking,grace_s`);
- the speed watch at each candidate value, under two rules: the first overspeed frame stops the arm (+ 1.5 frames), or an overspeed frame is a bad frame and the second in a row stops the arm (+ 2.5 frames).

The measured speed is the mean over the last frame interval, so it trails the true speed by half a frame. The next frame can come up to one interval later, which gives + 1.5 frames. Joints 2-5 are included; joint 1 has no gravity load, and joint 6 barely moves the tool point.

## Results

**A. The fastest speed measured in correct moves** (all 14,282 frames; the commanded peak is 0.350 rad/s):

| Case | 99.9th percentile | Maximum |
|---|---|---|
| `SimArm`, exact | 0.350 | 0.350 rad/s |
| + 16-bit decode | 0.364 | 0.364 rad/s |
| + decode + 0.3 ms frame-time jitter | 0.364 | 0.388 rad/s |
| + decode + 1.0 ms frame-time jitter | 0.398 | 0.454 rad/s |

**B. Fall accelerations** over the passing poses (largest / median, rad/s²): joint 2 34.5 / 12.4, joint 3 39.2 / 29.0, joint 4 116.4 / 65.1, joint 5 87.2 / 30.1, joint 6 85.4 / 57.0; joint 1 0.

**B. Worst tool shift before the first check fires**, over all passing poses and joints 2-5. "4× slower" divides every α by 4, a rough stand-in for rotor inertia and friction:

| `speed_max` | first overspeed frame stops, as modelled | same, 4× slower | overspeed frame is bad, as modelled | same, 4× slower |
|---|---|---|---|---|
| no speed watch | 132 mm | 153 mm | 132 mm | 153 mm |
| 0.45 rad/s | 73 mm | 80 mm | 78 mm | 80 mm |
| **0.5 rad/s** | **82 mm** | **80 mm** | **82 mm** | **81 mm** |
| 0.6 rad/s | 83 mm | 92 mm | 83 mm | 92 mm |
| 0.8 rad/s | 96 mm | 108 mm | 98 mm | 113 mm |
| 1.0 rad/s | 108 mm | 130 mm | 108 mm | 140 mm |

Every worst case is joint 2 falling slowly (α about 1 rad/s²) at a pose far from the base, where the tracking check, not the speed watch, fires first after about 0.55-0.6 s. The speed watch removes the faster falls, which without it reach 132-153 mm. At 0.5 rad/s the two rules differ by at most 1 mm.

## How this led to 0.5 rad/s

- 0.5 rad/s is above every simulated correct move (at most 0.454 rad/s with 1 ms jitter), with 10% headroom over that and 43% over the 0.35 rad/s cap.
- Below 0.6 rad/s the worst tool shift hardly changes (73-83 mm as modelled), because slow falls are caught by the tracking check. Lower values would gain little and would stop more correct moves on noisy hardware.
- The value is provisional: Inc 13 measures the speed of correct powered moves, and you lock it from that.

## Limits

- `SimArm` follows its target with a first-order lag. It cannot overshoot, and it has no gravity, friction or payload (Inc 7, D7). Real moves may overshoot and so look faster than case A.
- The frame-time jitter is assumed, not measured. A frame that arrives 6 ms late after an on-time one makes a joint moving at 0.35 rad/s look like 0.5 rad/s (0.35 × 20 / 14). Gate 3 measures the jitter.
- The fall model is one joint at a time, from rest, at constant α, with the other joints held perfectly. α leaves out rotor inertia, friction and payload, so it is an upper bound on α for the empty arm. A payload can make a fall faster. The "4× slower" columns only show how sensitive the result is to α.
- Tool shift is measured on the tool point only, not the whole arm.
- The tracking check is modelled as firing when the fall angle exceeds `tracking,joint_error_max` and has stayed above it for `tracking,grace_s`. The arm is assumed to hold its last target, so the tracking error equals the fall angle.

Versions used: Python 3.13.18, numpy 2.5.5, pinocchio 3.9.0.
