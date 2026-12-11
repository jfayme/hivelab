# reBot B601-RS bring-up log

Record of the arm's set-up, following [docs/plans/robot-setup.md](../plans/robot-setup.md). One dated entry per step. Raw command output goes here unedited.

## 2026-12-11, Windows 11 (Phase A)

### A0. Pre-power safety
Confirmed by the human for the initial setup (recorded in the plan).

### A1. Conda and PCAN-USB driver
Checked by Claude, read-only (PowerShell, Device Manager properties).

- conda 26.7.1 (Miniconda) at `%USERPROFILE%\miniconda3`. Channels: `conda-forge`, `defaults`; `channel_priority: strict`. conda is not on the PowerShell PATH, so call it by its full path.
- Adapter before the driver: enumerated as `XCAN-USB`, `USB\VID_0C72&PID_000C`, problem code 28 (drivers not installed).
- Driver installed by the human (PEAK-System driver setup).
- Adapter after: `PCAN-USB`, class `CAN-Hardware`, status OK, problem code 0.
  - Driver 4.4.0.16619, dated 2022-09-22, provider PEAK-System Technik GmbH, INF `oem23.inf`.
  - PCAN-Basic API (`PCANBasic.dll`) 4.6.2.753 in System32 and SysWOW64.
- Result: pass.

### A2. The `hivelab` environment
Created by Claude on branch `feat/setup`. The template was renamed from `my_project` to `hivelab` first, and `environment.yml` now has `python=3.13`, `motorbridge==0.6.1` and only conda-forge.

- `conda env create -f environment.yml` built the env at `D:\Conda\envs\hivelab`.
- Package sources: 66 from conda-forge, 2 from pip (`motorbridge`, `hivelab`), none from `defaults`.
- Versions: python 3.13.18, numpy 2.5.5, pandas 3.1.2, pytest 9.2.0, ruff 0.17.7, motorbridge 0.6.1 (pip).
- `pip config list` is empty, so Seeed's Windows `global.target` pitfall does not apply.
- `D:\Conda\envs\hivelab\Scripts\motorbridge-cli.exe --help` prints usage. Subcommands: run, id-dump, id-set, scan, robstride-read-param, robstride-write-param, damiao-read-param, damiao-write-param.
- `pytest -q -m "not slow and not hardware"`: 2 passed. `ruff check .` and `ruff format --check .` are clean.
- conda printed a warning that future versions may treat envs as "externally managed" for pip. Nothing failed this time.
- Result: pass.

### A3. Read-only scan of motors 1-7
- Run by Claude after the human confirmed the A0 checklist and switched on the 48 V.
- Before the scan: a `motorbridge-gateway` (PID 62656) and a `ws_gateway` (PID 51804), both from the `hivelab` env, were running. Claude did not start them. They had exited by the next check, with nothing listening on port 9002, so the bus was free.

Command:
```
D:\Conda\envs\hivelab\Scripts\motorbridge-cli.exe scan --vendor robstride --channel can0 --start-id 1 --end-id 7 --timeout-ms 500
```

Raw output, exit code 0:
```
command=scan vendor=robstride transport=auto channel=can0 model=rs-00 id_range=[0x1,0x7] timeout_ms=500
[scan:robstride] channel=can0 model=rs-00 id_range=[0x1,0x7] timeout_ms=500 feedback_ids=0xFD,0xFF,0xFE,0x0,0xAA param_id=0x7019
[scan:robstride] note: probe/device_id is the motor ID; feedback_id/host_id is the host-side ID
[hit] probe=0x01 vendor=robstride via=ping feedback_id=0xFD device_id=1 responder_id=254
[hit] probe=0x02 vendor=robstride via=ping feedback_id=0xFD device_id=2 responder_id=254
[hit] probe=0x03 vendor=robstride via=ping feedback_id=0xFD device_id=3 responder_id=254
[hit] probe=0x04 vendor=robstride via=ping feedback_id=0xFD device_id=4 responder_id=254
[hit] probe=0x05 vendor=robstride via=ping feedback_id=0xFD device_id=5 responder_id=254
[hit] probe=0x06 vendor=robstride via=ping feedback_id=0xFD device_id=6 responder_id=254
[hit] probe=0x07 vendor=robstride via=ping feedback_id=0xFD device_id=7 responder_id=254
scan done: 7 motor(s) found
```

- Result: pass. All 7 motors answer on IDs 1-7 with host ID 0xFD, so A4 (writing IDs) is skipped. This matches K1 (arrived factory-assembled).
- Not tested here: which joint each ID sits on, and the motor model (RS06 or RS00). The scan does not report either.

### A5 (read-only part). Factory parameters exported from MotorBridge Studio
- Gateway started by the human: `motorbridge-gateway.exe -- --bind 127.0.0.1:9002 --transport socketcan --channel can0@1000000` (PIDs 63476 and 56712, started 16:16).
- Studio: web app at https://motorbridge.github.io/motorbridge-studio/, source commit `401a6c6` (2026-12-11). Steps: reBot Arm page, profile `rebot-arm-robstride`, then Scan All Joints, then Export Params. In Studio's source, Export only calls `robstride_read_param` with streams off.
- Export: [robstride-params-factory-20261211-1637.tsv](robstride-params-factory-20261211-1637.tsv), sha256 `2f0a31e210f1a25b0593a9de2982a39229d625600b5276c76bff10391da1874f`.
  - All 7 joints read. `alveolous_open`, `iq_test` and `dcc_set` came back as SKIP (the firmware refused the read).
  - Factory `zero_sta` = 1 on every joint (Studio's catalog: 0 = 0..2π, 1 = −π..π). Factory `canTimeout` = 0 on every joint (Studio's catalog: 20000 = 1 s).
- **Do not re-import this file as it is.** It also carries the position-mode target `loc_ref`, which is −3.156 rad on J6. Studio's comment says the TSV import path re-applies targets. Remove the `iq_ref`, `spd_ref` and `loc_ref` rows before any import.
- Factory values compared with Studio's `REBOT_ARM_ROBSTRIDE_DEFAULT_TEMPLATE` (Studio `src/lib/robotArm.js` at `401a6c6`): 10 differences, all other values equal.

  | Param | Joint(s) | Factory | Template | Used in MIT mode? |
  |---|---|---|---|---|
  | cur_kp (0x7010) | J2, J3 | 0.17 | 0.08 | yes (current loop) |
  | limit_spd (0x7017) | J4 | 33 | 1 | no (CSP mode) |
  | loc_kp (0x701e) | J4 | 15 | 30 | no (position modes) |
  | vel_max (0x7024) | J1 / J2, J3 | 10 | 1 / 0.4 | no (PP mode) |
  | EPScan_time (0x7026) | J2, J3, J7 | 3 | 0 | only if active reporting is on |
- Template write: on hold (K4).

### Zero reference used by Studio
- Studio's Zero All dialog draws its reference from `public/resources/arm03/reBot_Lite_RS_with_gripper/urdf/reBot_Lite_RS_with_gripper.urdf`. For joints 1-6 it has the same joint origins, axes and limits as our model, `ReBot_Arm_RS.urdf` (reBot-DevArm `7faab15`). Differences: the gripper joint names, and the right finger's upper limit (0.071 vs 0.050 m).
- Shape at q = 0, worked out from the URDF joint origins (base frame):
  - Joint 1 points the arm along +x.
  - The upper arm (joint 2 to joint 3, 0.236 m) is horizontal and points backward.
  - The forearm is folded on top of it and points forward.
  - The wrist and gripper are horizontal and point forward along +x. The gripper tip (`gripper_end`) is at (0.302, 0, 0.218) m.
  - The fingers move along ±y, so they open sideways. The gripper is closed (finger q = 0).

### A6 (in progress). Positions after hand placement with a spirit level
- The human placed the arm by hand in the zero pose using a spirit level, reported "hand zero all", disconnected Studio and stopped the gateway. **Open: whether Studio's Zero All was confirmed and completed (ok=7) before this read.**
- Read by Claude: `motorbridge-cli robstride-read-param --channel can0 --model <rs-06 for 1-3 | rs-00 for 4-7> --motor-id <id> --param-id 0x7019 --type f32`. Raw values (rad):

  | Motor | mechPos (rad) | (deg) |
  |---|---|---|
  | 1 | -0.017768608406186104 | -1.02 |
  | 2 | -0.0011930962791666389 | -0.07 |
  | 3 | -0.001320918439887464 | -0.08 |
  | 4 | 0.013652431778609753 | +0.78 |
  | 5 | 0.0022243023850023746 | +0.13 |
  | 6 | -3.0962255001068115 | -177.40 |
  | 7 | -0.010929608717560768 | -0.63 |

- Motor 6 is 177.4° from its stored zero. The level cannot tell the gripper's 0° and 180° orientations apart. The factory export also holds `loc_ref` = −3.156 rad on J6, which fits a J6 that was parked at −π.
- Not interpreted yet. The meaning of these values depends on the open question above.

### A6 (in progress). Zero All was cancelled; joint 6 turned half a turn
- The human confirmed that Zero All was cancelled before it finished, so nothing was written. The readings above are therefore measured from the **factory zero**.
- The human then turned joint 6 by 180° by hand. Re-read by Claude, same command:

  | Motor | mechPos (rad) | (deg) |
  |---|---|---|
  | 1 | -0.01781121827661991 | -1.02 |
  | 2 | -0.0011078749084845185 | -0.06 |
  | 3 | -0.0011504755821079016 | -0.07 |
  | 4 | 0.013729131780564785 | +0.79 |
  | 5 | 0.0009203911176882684 | +0.05 |
  | 6 | 0.05238544940948486 | +3.00 |
  | 7 | -0.010891270823776722 | -0.62 |

- Joint 6 turned by +180.4° and is now 3.0° from the factory zero. The other joints changed by 0.1° or less.
- **These values are the offsets between the factory zero and the human's spirit-level placement.** After a new Zero All, the factory zero of joint i sits at −(value above) in the new frame, so the factory reference stays recoverable from this table.

### A6. Zero All done in Studio
- The human re-levelled, started the gateway (PIDs 62208 and 51060, 16:56:56), ran Zero All with both confirmations, and reported that all joints read zero in Studio.
- Export after zeroing: [robstride-params-after-zero-20261211-1658.tsv](robstride-params-after-zero-20261211-1658.tsv), sha256 `db8053045c47c4151b91508feb1c242e03ce13a268ae500c2105943f2d1f7199`.
- Compared with the factory export: only `loc_ref` (0x7016, the position-mode target, not a setting) changed, to |value| < 0.0003 rad on every joint (J6: −3.156 → 0). All 21 other parameters are identical, including `add_offset` = 0. Zero All therefore wrote no tuning parameters. The zero is stored in the motors, not in `add_offset`.
- Default-template write: still on hold (K4). Joints 2 and 3 keep the factory `cur_kp` of 0.17.
- Next: an independent CLI read, then the A7 power-cycle check.

### A7. The zero survives a power cycle
- The human disconnected Studio, stopped the gateway, then switched the 48 V off and on without moving the arm. The pre-power-cycle CLI read was skipped. A reading near 0 after the cycle shows both that the zero was written and that it persisted.
- Scan: `scan done: 7 motor(s) found`. mechPos (0x7019) read by Claude with the same command as above:

  | Motor | mechPos (rad) | (deg) | Within 0.01 rad (K3, suggested) |
  |---|---|---|---|
  | 1 | 0.0 | 0.000 | pass |
  | 2 | 4.261069989297539e-05 | 0.002 | pass |
  | 3 | 0.0 | 0.000 | pass |
  | 4 | 7.66992598073557e-05 | 0.004 | pass |
  | 5 | 7.672310312045738e-05 | 0.004 | pass |
  | 6 | 3.834962990367785e-05 | 0.002 | pass |
  | 7 | 7.66992598073557e-05 | 0.004 | pass |

- Largest |value|: 7.7e-5 rad. That is about 130× inside the suggested tolerance (0.01 / 7.7e-5) and at the level of encoder quantisation. Result: pass. K3 = 0.01 rad is still a suggestion waiting for the human's confirmation; the result does not depend on it.

### A5. Seeed's default parameter template written (after zeroing, in Seeed's order)
- Human decision (K4): write the template. Context: Studio `401a6c6` labels the button "Write Default Params". One click compares, writes the differing values and stores them to flash, with no preview or confirmation (`ParamManager.jsx`, `applyDefaultTemplate`). The Seeed wiki describes an older UI in which "Apply" only loads values into the page.
- Before the write, Claude's 151 s background read of all 7 joints (scratch log, not kept) showed every joint within 2.6e-4 rad of 0.
- Gateway started by the human 17:06:23. Then Scan All Joints and Write Default Params.
- Export after the write: [robstride-params-after-template-20261211-1707.tsv](robstride-params-after-template-20261211-1707.tsv), sha256 `8eb2373dfbae28c12f9bc20f14584c23b911fdb06c2f4810870190f5cedf8c79`.
- Checks by Claude:
  - Compared with `REBOT_ARM_ROBSTRIDE_DEFAULT_TEMPLATE`: 0 differences across the 22 template fields × 7 joints (3 fields per joint were SKIP, unreadable by the firmware).
  - Compared with the export just before the write: exactly the 10 expected cells changed, and nothing else (`loc_ref` targets aside, all |value| < 2e-4 rad).

    | Param | Joint(s) | Before | After |
    |---|---|---|---|
    | cur_kp | J2, J3 | 0.17 | 0.08 |
    | limit_spd | J4 | 33 | 1 |
    | loc_kp | J4 | 15 | 30 |
    | vel_max | J1 / J2, J3 | 10 | 1 / 0.4 |
    | EPScan_time | J2, J3, J7 | 3 | 0 |

  - `zero_sta` = 1, `add_offset` = 0 and `canTimeout` = 0 are unchanged on all joints.
- Open for later (not part of setup): `canTimeout` = 0 means a motor that is enabled keeps its last command if the host goes silent. Decide this before the first powered move (stop behaviour, ADR-0006).
- Positions after the template write, with the gateway stopped (scan: 7/7). mechPos (rad): J1 -8.522139978595078e-05, J2 0.0, J3 -0.00012784534192178398, J4 7.66992598073557e-05, J5 0.0, J6 -0.00011504888971103355, J7 0.0001533985196147114. All within 0.009° of 0, so the template write did not disturb the zero.

### A7 (continued). Hand-move check (torque off)
- Claude recorded mechPos (0x7019) of all 7 motors in a loop: one `robstride-read-param` call per motor, about 7.2 s per sweep, failed reads written as ERR. Meanwhile the human moved one joint at a time, in order J1 to J7, holding about 10 s per position.
- Raw data: [hand-move-check-20261211-1709.csv](hand-move-check-20261211-1709.csv) (t_s from the recorder start; values in rad), sha256 `0c691d50b25fe012a2810e4ec5c8c4d524088e9f6d6f0b3537a43ad4a845bfde`. 40 sweeps, 0 ERR.
- Peak readings per joint:

  | Joint | Negative peak (deg) | Positive peak (deg) | Notes |
  |---|---|---|---|
  | J1 | -31.19 | +28.78 | both directions |
  | J2 | — | +19.21 | lifting the upper arm reads positive. This is the only direction possible from zero, and it matches the URDF range [0, 3.14]. |
  | J3 | — | +31.17 | lifting the forearm reads positive, matching the URDF range [0, 3.14] |
  | J4 | -30.18 | +25.77 | both directions |
  | J5 | -28.69 | +22.76 | both directions |
  | J6 | -32.54 | +25.07 | both directions |
  | J7 (gripper) | -1.03 | +85.28 | opening reads positive. -1.03 when squeezed shut. |

- Results:
  - **ID-to-joint mapping:** each large change appeared on the motor with the joint's own number, in the order the human moved them, so motor n is on joint n. Smaller simultaneous changes on other joints have mechanical causes. J3 stayed lifted (about 31°) during the J4 moves. J3 was lifted again (10-14°) and J5 moved by about 2° while the human handled the wrist. Other joints moved by less than 0.5°.
  - **No wrap:** every move below zero read as a small negative angle. No value was near ±360° (6.28 rad), consistent with `zero_sta` = 1.
  - **Signs:** J2, J3 and the gripper move positive in the only direction available from zero, which agrees with the URDF. Whether motor and URDF signs agree for J1, J4, J5 and J6 is not tested here; that is `foundation.md` step 8a.
  - Result: pass.

### Windows reference reading for Phase B
After the hand moves the arm was left slightly off zero. Read at 2026-12-11 17:14:07 with the gateway stopped. **Leave the arm untouched until the Ubuntu check (B4).** B4 must read the same values, which tests the new host against the same encoder state.

| Motor | mechPos (rad) | (deg) |
|---|---|---|
| 1 | 0.019856533035635948 | 1.138 |
| 2 | -0.0008095999364741147 | -0.046 |
| 3 | 0.00882040150463581 | 0.505 |
| 4 | -0.02254951000213623 | -1.292 |
| 5 | 0.06063060835003853 | 3.474 |
| 6 | -0.02323981560766697 | -1.332 |
| 7 | -0.01787087880074978 | -1.024 |

## Phase A summary (Windows 11, 2026-12-11)
- PCAN-USB driver installed. `hivelab` env with motorbridge 0.6.1. All 7 motors on IDs 1-7 (A4 not needed).
- Zero set in Studio (A6) at the URDF zero pose, placed by hand with a spirit level. Joint 6 was first found half a turn off and corrected before zeroing. The pre-zero readings preserve the offsets from the factory zero.
- Seeed's default parameter template written after the zero (A5, Seeed's order). Verified against the template and the previous export.
- Zero verified: within 0.004° after a power cycle, unchanged by the template write, and the hand-move check passed (A7).
- Open: K3 tolerance (0.01 rad suggested, not confirmed; the power-cycle results are about 130× inside it), `canTimeout` = 0 (decide before the first powered move), and the J1/J4/J5/J6 sign check against the URDF (`foundation.md` 8a).

## Additional checks after Phase A (2026-12-11, evening)

### Joint direction (motor sign against the URDF), torque off
- Method: positive directions were derived from the URDF joint axes at q = 0 (`ReBot_Arm_RS.urdf` at `7faab15`, axes in the base frame):
  - J1 axis −z: clockwise seen from above.
  - J4 axis −y: gripper tip up.
  - J5 axis +z: anticlockwise seen from above.
  - J6 axis −x: anticlockwise looking from the base towards the tip.

  The human moved each joint about 20° in that direction and back, holding about 10 s, in the order J1, J4, J6, J5 (J6 before J5, as the human reported). Claude recorded with the same read-only loop as the hand-move check.
- A first 20-minute recording captured no moves (the human was away). It doubles as a stability record: the untouched arm stayed within about 0.03° of the 17:14 reference on all joints over 168 sweeps with 0 ERR.
- Raw data: [direction-check-20261211-1820.csv](direction-check-20261211-1820.csv), sha256 `49875c847111ead5a141816d5b51b4e20cb1597cd5dfc11bd7f87db784a32c00`. 40 sweeps, 0 ERR.

  | Joint | Reading in the URDF-positive direction | Motor-to-URDF sign |
  |---|---|---|
  | J1 | +36.1° | +1 |
  | J2 | +19.2° (hand-move check, only possible direction) | +1 |
  | J3 | +31.2° (hand-move check, only possible direction) | +1 |
  | J4 | +37.5° | +1 |
  | J5 | +46.3° | +1 |
  | J6 | +54.4° | +1 |
  | J7 gripper | +85.3° when opening (hand-move check) | opening is positive |

- Result: motor and URDF signs agree on all six arm joints. Caveat: this assumes each joint was moved in the direction instructed; the recording cannot tell the direction independently. MeshCat (`foundation.md` 8a) will cross-check it visually.

### A spurious read
- In this recording, at t = 230.34 s, motor 5 returned **1.7488769498478957e-18 rad**. The reads 7.2 s before and after both returned 0.04245295748114586 rad, identical to all digits, and J5 was not being moved. The CLI exited 0 with no warning.
- Evidence that it is not physical: real readings are whole multiples of the joint's encoder step (2π/163840 = 3.835e-5 rad for RS00; 2π/147456 = 4.261e-5 rad for RS06, e.g. J5 0.04245 = 1107 steps). 1.7e-18 rad is not.
- Scan of all four recordings (1890 reads) for one-sample spikes that return to the previous value: 2 found.
  - This one.
  - J1 at t = 187.46 s in the hand-move check (0.0419 between 0.0162 and 0.0176 rad). That is a whole 983 RS06 steps, so it is most likely a real bump of the base by hand.
- Estimated rate of silently wrong `robstride-read-param` values: about 1 in 1900 reads. Cause unknown; a reply matched to the wrong request is a guess, not checked.
- Consequence: a read can be wrong while reporting success. Readings must be validated (see `foundation.md` risks), never trusted from a single sample. No conclusion in this log rests on a single read: the zero and power-cycle checks agree with their neighbouring or repeated reads.

### Reference reading for Phase B (replaces the 17:14 reading)
The arm was put back near the zero pose by hand after the direction check. Read twice at 2026-12-11 18:32:46 with the gateway stopped. **Leave the arm untouched until B4.**

| Motor | Read 1 (rad) | Read 2 (rad) | (deg) |
|---|---|---|---|
| 1 | -0.012697948142886162 | -0.01257011666893959 | -0.72 |
| 2 | -0.001235703588463366 | -0.001278314390219748 | -0.07 |
| 3 | -0.0023435752373188734 | -0.0023861990775913 | -0.14 |
| 4 | 0.0025694251526147127 | 0.0024927258491516113 | 0.14 |
| 5 | 0.04195437580347061 | 0.04214615747332573 | 2.41 |
| 6 | 0.03727574273943901 | 0.03719904646277428 | 2.13 |
| 7 | -0.01794757880270481 | -0.01794757880270481 | -1.03 |
