# Plan: robot setup

Status: Phase A done on Windows (2026-12-11, `docs/hardware/b601-bringup-log.md`). Phase B (Ubuntu) is next. Revised 2026-12-14: K3 decided, resolved questions closed.
Branch: `sci-robot-setup`. Scope: set up the unified `hivelab` Python 3.13 environment and bring the arm to a known, verified state (motor IDs, motor parameters, zero) with no powered motion. `foundation.md` (M0/M1) follows once B4 passes.

**State on 2026-12-14** (section 0 below describes the repository as it was on 2026-12-11):
- Done: the template rename and the `hivelab` env (Python 3.13, `motorbridge==0.6.1`), commit `e50a7bd`; Phase A, with 7/7 motors on IDs 1-7 and the zero verified after a power cycle; joint signs in `tests/known_answers/robot_geometry.csv`; all 59 rows of `tests/known_answers/robot_limits.csv`, decided by you on 2026-12-11 and 2026-12-14.
- Next: Phase B (B1-B4) on Ubuntu 24.04.

## 0. Brief

### What already exists

The repository is on branch `sci-robot-setup` (branched from `main` after commit `95cd27a`, `fill starter documents and add foundation plan`) and is still at the starter-template stage:

- **Package and tests (template placeholder):** `src/my_project/__init__.py` and `tests/test_smoke.py` only define and import `my_project`; `src/hivelab/` does not exist yet.
- **Project config:** `pyproject.toml` (`name = "my-project"`, `requires-python = ">=3.14"`, Ruff `D` NumPy-style docstrings, pytest markers `slow`, `gpu`, `hardware`), `environment.yml` (`name: my-project`, `python=3.14`, `numpy`, `pandas`, `pytest`, `hypothesis`, `ruff`, `pre-commit`, `pip`, `-e .`), `.no-mistakes.yaml` (`conda run -n my-project ...`), and `.pre-commit-config.yaml` (Ruff lint/format, 2000 KB max file size, private-key check, `nbstripout`, and a local `protect-known-answers` hook guarding `tests/known_answers/*` except `README.md`).
- **Existing draft plan and templates:** `docs/plans/foundation.md` is an unapproved draft plan (2026-12-10, skipped Gemini brief) covering environment setup (`feat/setup`) and M0/M1 (`sci-guarded-move`: URDF model, safety gate, min-jerk trajectory, `ArmBackend`/`SimArm`, `move_joints`, `MotorBridgeArm`, MeshCat mirror/CLI, and attended hardware bring-up). Two human-owned CSV templates sit beside it: `docs/plans/foundation_robot_limits_TEMPLATE.csv` and `docs/plans/foundation_robot_geometry_TEMPLATE.csv`.
- **Empty/stub directories:** `tests/known_answers/`, `docs/adr/`, `data/`, `refs/`, and `notebooks/` contain only their `README.md` files. All contents of `data/` and `refs/` (except their `README.md`s) are gitignored; neither the URDF meshes nor the reference repos in `refs/README.md` are present on disk yet.
- **Rules and conventions:** `AGENTS.md`, `CLAUDE.md`, `.agents/rules/gemini-role.md`, and `README.md` define the safety rules, SI units, agent workflow, and hardware specs.

### Which files are involved

- **Context and existing plan/templates to read or reconcile:**
  - `AGENTS.md` (hardware specs, units/frames, scientific and robot safety rules)
  - `docs/plans/foundation.md` (prior draft M0/M1 architecture, ADRs 0001–0006, and step breakdown)
  - `docs/plans/foundation_robot_limits_TEMPLATE.csv` and `docs/plans/foundation_robot_geometry_TEMPLATE.csv`
  - `data/README.md` and `refs/README.md` (mesh locations, run provenance, pinned upstream commits)
- **Template/config files to update (if package & env setup is part of this plan):**
  - `pyproject.toml`, `environment.yml`, `.no-mistakes.yaml`, `.pre-commit-config.yaml`
  - `src/my_project/__init__.py` -> `src/hivelab/...` and `tests/test_smoke.py`
- **Expected new/target files (exact module split to be decided in Design):**
  - `src/hivelab/assets/rebot_b601_rs/` (`ReBot_Arm_RS.urdf` from `Seeed-Projects/reBot-DevArm` commit `7faab15`, `SOURCE.md`, CERN-OHL-W-2.0 licence)
  - `src/hivelab/robot/`, `src/hivelab/safety/`, `src/hivelab/arm/`, and related tests in `tests/`
  - `tests/known_answers/robot_limits.csv` and `tests/known_answers/robot_geometry.csv` (human-populated)
  - `docs/adr/0001-*.md`..`0006-*.md` (if ADRs proposed in `foundation.md` are created here)
  - Ignored local data/refs fetched outside git: `data/robot_model/rebot_b601_rs/meshes/` and `refs/code/` (`reBot-DevArm`, `motorbridge`, `wrc`, etc.)

### Constraints

- **Hardware and OS:**
  - Arm is a Seeed reBot B601-RS (6 revolute joints + 1-motor gripper; RS06 on joints 1–3, RS00 on joints 4–6 and gripper; 1 Mbit/s CAN via PCAN-USB; motor IDs 1–7, host ID `0xFD`; 48 V supply).
  - Control host is a Windows 11 laptop (`foundation.md` / `AGENTS.md`). Seeed docs assume Ubuntu and `motorbridge` marks its Windows PCAN backend as experimental (`can0` maps to `PCAN_USBBUS1`). MotorBridge Studio and its gateway must be closed before opening CAN (shared host ID `0xFD`).
  - `pin` on PyPI has no Windows wheels; Pinocchio must come from `conda-forge`. `reBotArm_control_py` requires Python `<3.12` and has no `LICENSE` file in the repo, so it is read-only reference in `refs/` and never installed/imported.
  - Visual/collision STL meshes total 81 MB (15 files exceed the 2000 KB pre-commit limit), so they live in gitignored `data/robot_model/rebot_b601_rs/meshes/`. URDF loading, kinematics, and the safety gate must work without meshes.
- **Safety and scientific rules (`AGENTS.md`):**
  - Every motion command must pass through one gate (`hivelab.safety`), and only the arm backend talks to `motorbridge`.
  - Safety limits come strictly from human-owned `tests/known_answers/robot_limits.csv` — never from URDF limits, Seeed defaults, or guesses (URDF, Seeed wiki, and LeRobot limits disagree).
  - Fail closed: stale feedback, timeout, limit breach, or unknown state stops motion and raises; never clamp targets silently.
  - Code must never set motor zero, write motor IDs or parameters, run `lerobot-calibrate`, call `motorbridge-cli` commands that enable motors, or call the Seeed LeRobot follower's `disconnect()` / `safe_zero()` with labware on deck.
  - SI units internally (`rad`, `rad/s`, `m`, `m/s`, `s`, `N·m`, `kg`) with unit suffixes in identifiers; `T_a_b` poses relative to `base_link`, TCP frame `gripper_end`; degrees only at edges.
  - `tests/known_answers/` values are human-owned (protected by pre-commit hook). Hardware tests are marked `hardware` and run only with the human present; all other tests run against a simulated arm.
- **Workflow and style:**
  - Branch `sci-robot-setup` triggers `sci-` branch rules (Claude `sci-review` on diff + `no-mistakes` gate before GitHub).
  - `.gitattributes` enforces LF line endings; Ruff enforces line length 100 and NumPy docstrings in `src/`.

### Open questions

**All resolved or moved by 2026-12-14:**
1. Scope: this plan covers the environment and the bring-up; `foundation.md` is the M0/M1 plan and follows it. The rename landed in commit `e50a7bd`.
2. Python 3.13 everywhere (`e50a7bd`). The Pinocchio pin is decided in `foundation.md` step 0.
3. Control computer: Windows for Phase A, Ubuntu 24.04 from 2026-12-14 (Phase B). Arm: IDs 1-7 online and zeroed (A3, A6, A7), gripper fitted and zeroed closed (K2). Stop behaviour: `fault,stop_behaviour = hold`, with torque off at 125 °C and from the physical 48 V E-stop (your decision, 2026-12-14). Wrist camera, leader arm and licence stay open in `foundation.md` section 1; setup does not need them.
4. `robot_limits.csv` is filled (2026-12-14). `robot_geometry.csv` holds the joint signs; offsets and TCP checks come in `foundation.md` step 8a. `motorbridge` is in `refs/code/` at `7aabc98`. `reBot-DevArm` and `wrc` wait for survey decision C1; the meshes go to `data/` in `foundation.md` step 1.

The original questions, kept for the record:

1. **Relationship and scope vs. `docs/plans/foundation.md`:** `foundation.md` already drafts step 0 (`feat/setup`) and steps 1–7 (`sci-guarded-move`) for M0 + M1. Should `docs/plans/robot-setup.md` narrow `sci-robot-setup` to a specific subset (e.g., package/env setup + URDF/limits + read-only M0 bring-up/MeshCat mirror) or replace/absorb `foundation.md` as the formal `handoff-plan`? Also confirm whether the `my_project` -> `hivelab` rename happens on `sci-robot-setup` or a separate setup branch first.
2. **Python version conflict:** `pyproject.toml` and `environment.yml` currently specify Python `3.14`, whereas `AGENTS.md` / `foundation.md` specify Python `3.13` (with `pinocchio=3.9` and `motorbridge==0.6.1`). Which Python and Pinocchio versions should `environment.yml` pin for Windows?
3. **Unanswered hardware/configuration questions from `foundation.md` Section 1:**
   - **Control computer:** Confirm starting on the Windows 11 laptop (with Ubuntu fallback) vs. Ubuntu from day one.
   - **Arm & gripper state:** Are motor IDs 1–7 online and zeroed in MotorBridge Studio, and is the RS00 gripper fitted yet?
   - **Emergency stop & stop behaviour:** What physical e-stop is fitted (Bleeder Module, mains switch, none), and what should `fault,stop_behaviour` be (`hold`, `damp`, or `torque_off`), given joints 2–3 drop under gravity without torque?
   - **Wrist camera & leader arm:** RealSense D405 vs. D435 (affects mounts/URDF if included in setup), and whether a reBot Arm 102 leader is present.
   - **Package licence:** MIT, BSD-3, or Apache-2.0 for `hivelab`.
4. **Human reference values and local refs:** Before code using limits or geometry runs, the human needs to populate `tests/known_answers/robot_limits.csv` (from `foundation_robot_limits_TEMPLATE.csv`) and `tests/known_answers/robot_geometry.csv` (either pre-measured or recorded during M0 read-only bring-up). Also confirm whether `refs/code/` (`reBot-DevArm` at `7faab15`, `motorbridge` at `7aabc98`, `wrc` at `723121f`) and `data/robot_model/rebot_b601_rs/meshes/` should be fetched locally before implementation.

## 1. Goal

Bring the B601-RS to a known, recorded state in a unified `hivelab` Python 3.13 environment: all 7 motors answer on IDs 1-7, carry verified motor parameters, and their zero survives a power cycle. Do it on Windows now and re-verify it on Ubuntu 24.04 from Monday 2026-12-14, without any powered motion.

Answers to the brief's open questions, given your review feedback:
- Q1: `foundation.md` follows this plan. The rename is done (`e50a7bd`).
- Q2: Unified project Python version is set to `3.13` (in conda env `hivelab`, with `motorbridge==0.6.1` pinned).
- Q3 and Q4: answered as listed under "Open questions" in section 0 (2026-12-14).

## 2. Known answers needed (from you, with their source)

| # | Value | Why it is needed | Source / Current Status |
|---|---|---|---|
| K1 | Did the arm arrive assembled, or as a kit that you assembled? | A kit may have motors still on the factory ID 127, which means writing IDs (step A4) | **Answered:** Arrived factory-assembled (A3 scans 1-7 to verify; skip A4 unless IDs are missing/wrong). |
| K2 | The zero pose for joints 1-6, and whether the gripper is zeroed open or closed | Zero is set wherever the arm sits when you press the button. Neither Seeed's agent guide nor its getting-started wiki says what that pose is. | **Answered:** Unpowered at zero position, gripper closed (matches Seeed wiki; photograph in A6/A7). |
| K3 | Tolerance for the power-cycle check, in rad | Step A7 decides "the zero persisted" if every motor reads within this value of 0 after a power cycle, with the arm unmoved. B4 uses the same value against the Windows readings. | **Answered 2026-12-14: 0.01 rad** (about 0.57°), your decision. Seeed's docs give no number (only "near 0.0"); 0.01 rad was Claude's suggestion, well above encoder noise. |
| K4 | Approval to write Studio's "reBot Arm RobStride default parameter template" to all 7 motors | It overwrites motor-side parameters, which may include the CAN timeout and current and speed limits. Those later decide what a motor does if the host goes silent. | **Answered:** Hold — read and inspect Studio factory vs. template values in A5 first before deciding whether to write. |

These are not added to `tests/known_answers/` because no code reads them yet. They go into the bring-up log (D4).

## 3. Design decisions

**D1. We follow Seeed's order (environment, IDs, zero), split by AGENTS.md with guided validation.**
The agent installs software, runs only read-only bus commands, and prints exact step-by-step instructions (what command to run or what value to enter in which Studio field) so the human can validate and execute every write (IDs, motor parameters, zero).
- Rejected: the agent runs `motorbridge-cli id-set`, as Seeed's guide says. Our AGENTS.md forbids agents writing motor IDs or parameters. Also, `refs/README.md` already records the guide as "a human bring-up checklist, not instructions for agents in this repo". The agent cannot see which motor is plugged in, and a wrong ID write is hard to undo.
- Agent allowlist for this plan. The agent may run only `motorbridge-cli --help`, `motorbridge-cli scan --vendor robstride ...` and `motorbridge-cli robstride-read-param ...`. I checked all three in the motorbridge v0.6.1 source:
  - `scan` sends a ping and a parameter read (default 0x7019).
  - `robstride-read-param` only reads and then closes.
  - Neither enables a motor.

  The agent may also start and stop `motorbridge-gateway`, but it never sends commands through the gateway. Every other `motorbridge-cli` subcommand is off-limits, including `run`, `id-set` and `robstride-write-param`.

**D2. We write on Windows now and re-verify on Ubuntu on Monday.**
IDs, parameters and zero are stored in the motors, so the OS that writes them does not matter. Seeed documents every step for Windows.
- Studio reads each parameter back after writing it, and step A7 checks the zero with a power cycle. Those two checks cover the risk from motorbridge's "experimental" Windows PCAN backend.
- Reading the same zero on Ubuntu on Monday is a free cross-check of both the motors and the new host.
- Rejected: waiting for Ubuntu before any write. That is safer only if Windows PCAN misbehaves, and step A3 would show that before anything is written. If A3 fails on Windows, we stop and do Phase A on Ubuntu instead.

**D3. Unified project conda env `hivelab` with Python 3.13 and the latest `motorbridge` (`0.6.1` on PyPI).**
- Python 3.13 is the chosen project version; PyPI `motorbridge` `0.6.1` (latest release as of 2026-12-11) provides `cp313-win_amd64` Windows wheels.
- Using one `hivelab` environment lets us start populating package dependencies cleanly from `environment.yml`, while pinning/recording the exact installed `motorbridge` version in the bring-up log keeps Windows and Ubuntu identical.
- Rejected (revised from initial draft): a separate `rebot` Python 3.12 env, which duplicated setup before creating `hivelab`.

**D4. The record is a committed bring-up log, `docs/hardware/b601-bringup-log.md`, in place of Seeed's `memory/local-machine-env.md`.**
- Each dated entry gives: OS, motorbridge version, the raw scan output, the IDs, the parameter values before and after the template, the zero-pose source and photo, and the A7/B4 readings.
- The zero-pose photo goes to `data/hardware/` (not in git), with a row in `data/README.md`.
- Rejected: Seeed's local memory file. It holds machine paths, not provenance, and it would vanish with the Windows install on Monday.

**D5. No powered motion in this plan.**
Setup is done when IDs, parameters and zero are verified with torque off.
- The first powered move happens later, through `hivelab.safety`, after you fill `robot_limits.csv` (`foundation.md` step 8b).
- Rejected: Studio's enable and motion controls, and Seeed's LeRobot examples. They have no limits from you and no collision check, and `safe_zero()` drives every joint to zero.

**D6. We check the zero by reading position, never by moving to zero.**
- The agent reads RobStride parameter 0x7019 (mechPos, in rad) on each motor, with torque off.
- Rejected: enabling the motors and commanding q = 0, which would be motion.

## 4. Steps

There is no code to write, so there are no unit tests. The checks below are the tests, and their output goes into the log.

Labels:
- **[You]**: actions only you take (hardware, drivers, writes).
- **[Claude]**: agent commands from the D1 allowlist, each run after you say go. Gemini could run these too, but this is an interactive session, so it is simpler if Claude does.

Each step lists what to do, a **Check** (what must be true to continue) and a **Record** (what goes in the log).

### Phase A: Windows 11, now

**A0. [You — Completed 2026-12-11] Pre-power safety, repeated before every power-on**
- The base is clamped with 2 clamps of at least 3 inches.
- Cables follow Seeed's wiki: CAN H is the red wire, CAN L the black.
- Connect or disconnect XT30 and JST cables only with power off. Never hot-plug.
- The PCAN DIP switch is on 120R.
- The deck is empty and the arm rests in a self-supporting pose. With torque off, joints 2-3 fall.
- During writes, stay 1 m clear with the 48 V switch in reach.

**Check:** confirmed done for initial setup; re-verify before every power-on (A3, A7, B4).

**A1. [You — Completed 2026-12-11] Confirm existing Miniconda and PCAN-USB driver**
- Conda: Miniforge is **not** needed. Your existing Miniconda (`conda 26.7.1`) already has `conda-forge` configured as its first channel.
- Driver: `PEAK-System_Driver-Setup.zip` from Seeed's wiki or peak-system.com. Installing it needs admin rights.

**Check:** Device Manager shows "PCAN-USB". If it does not, Seeed's fix is a firmware reflash with DfuSe. That is a firmware write, so stop and we decide together.

**Record:** driver version.

**A2. [Claude — Completed 2026-12-11 on `feat/setup`] Rename template and create the `hivelab` env (Python 3.13)**
- First check `python -m pip config list` for `global.target` (Seeed's Windows pitfall; comment it out if present).
- Ensure `src/my_project`, `pyproject.toml`, `environment.yml`, `.no-mistakes.yaml`, and `tests/test_smoke.py` are renamed to `hivelab` and updated to `python=3.13` + latest `motorbridge` (currently `0.6.1`).
- Create and populate the env:
  ```
  conda env create -f environment.yml   # motorbridge==0.6.1 is pinned in environment.yml
  ```

**Check:** the env's `motorbridge-cli.exe --help` prints help, `pip show motorbridge` reports the installed version (`0.6.1`), and `pytest -q -m "not slow and not hardware"` passes.

**Record:** `pip show motorbridge` and `conda list` versions.

**A3. [You] power on, then [Claude] read-only scan — Completed 2026-12-11: 7/7 on IDs 1-7, so A4 is skipped**
Studio and the gateway must be closed first. They share host ID 0xFD and hold the bus.
```
motorbridge-cli scan --vendor robstride --channel can0 --start-id 1 --end-id 7 --timeout-ms 500
```
(`can0` maps to `PCAN_USBBUS1` on Windows.)

**Check:** `scan done: 7 motor(s) found`, with device_id 1-7.

What next, depending on the result:
- 7 hits: skip A4.
- Some motors missing: you check power, cables and the DIP switch. No scan loops.
- Hits on IDs other than 1-7, or none: go to A4.

**Record:** the raw output.

**A4. [You, only if A3 needs it] Write IDs — Skipped 2026-12-11: not needed (A3)**
Follow Seeed's `write-motor-id.md`.
1. Power off, connect one motor only, power on.
2. Claude scans 1-7 and 126-127 to find its current ID.
3. Claude writes out the exact `id-set` command, and you run it.
4. Claude scans to confirm the new ID answers and the old one does not.

Seeed notes that `store_parameters failed: response ack timeout` (exit code 2) is expected and the ID is still written. Do not retry; scan instead.

**Check:** a final scan with all 7 motors connected gives 7/7.

**Record:** old and new ID per motor, with the joint it sits on.

**A5. [You] Parameter template in MotorBridge Studio — Completed 2026-12-11, after A6 (Seeed's order: zero first). In Studio `401a6c6` the button is "Write Default Params" and it writes at once, with no preview or confirm.**
1. Claude starts the gateway in the background with the command from Studio's Help panel. Seeed's Windows example is `motorbridge-gateway -- --bind 127.0.0.1:9002`. Claude records the PID.
2. In Studio: select `rebot-arm-robstride`, then Prepare 7 Cards, then Scan All Joints.
3. Click **Read Parameters**, which only reads, and export or screenshot the values. This is the factory state, and the only way back.
4. Click Apply Default Template, then Write Parameters.

Do not touch power or cables while it writes.

**Check:** Studio's readback matches for all 7 motors.

**Record:**
- The before and after values.
- The template's name and version, if shown.
- The command Studio used. Note the motor timeout and the current and speed limits in particular.

**A6. [You] Set zero in Studio — Completed 2026-12-11 (joint 6 corrected by half a turn first)**
1. Place the arm, gripper included, in the K2 pose and photograph it.
2. Run Studio's zero calibration.
3. Do not use Studio's enable, jog or motion controls.
4. Then Claude stops the gateway by its PID, not by name. Seeed's Linux `pkill -f ws_gateway` may not match `motorbridge-gateway`.

**Check:** Studio reports success for all 7 motors.

**Record:** the K2 source, the photo file name, and the time.

**A7. [You + Claude] Verify the zero, with torque off throughout — Completed 2026-12-11: pass**
1. Without moving the arm, switch the 48 V off, wait 10 s, then switch it back on.
2. Claude scans (7/7), then reads 0x7019 on each motor:
   ```
   motorbridge-cli robstride-read-param --channel can0 --model rs-06 --motor-id 1 --param-id 0x7019 --type f32
   ```
   Motors 1-3 use `--model rs-06`. Motors 4-7 use `--model rs-00`.
3. You move each joint by hand a few degrees, in each direction it can go, while supporting joints 2-3. Claude reads again after each move.

**Check:**
- After the power cycle, every motor reads within K3 of 0.
- After each hand move, only that motor's reading changes, by a small amount with the right sign.
- No reading is near ±6.28 rad. RobStride can report position as 0..2π instead of −π..π. I believe this is set by its `zero_sta` parameter (0x7029), but that comes from my memory of the RobStride manual, which still needs checking in the datasheet.

**Record:** every reading.

**A8. [Claude] Write the log and commit**
Write `docs/hardware/b601-bringup-log.md` and add the photo row to `data/README.md`. Then propose one commit on `sci-robot-setup` (this plan plus the log) and wait for your go.

### Phase B: Ubuntu 24.04, from Monday 2026-12-14

**B1. [You]** Install Ubuntu natively; Seeed discourages VMs. Then install Miniconda/Miniforge and clone this repo.

**B2. [Claude / Gemini]** Repeat A2 (`hivelab` env from `environment.yml`, Python 3.13 + pinned `motorbridge` version from A2).

**B3. [You] Bring up can0**
These commands need sudo, which the agent cannot type:
```
sudo modprobe peak_usb
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
ip -br link show can0
```

**Check:** can0 shows UP. This setting does not survive a reboot, which is fine for now. Making it persistent is a later convenience.

**B4. [You + Claude] Re-verify**
Run the A0 checklist, then power on with the arm in the zero pose. Claude repeats the A3 scan and the A7 reads, using `--channel can0` on SocketCAN.

**Check:** 7/7 motors, and every reading within K3 of the Windows readings. Also confirm that J2 and J3, folded at rest, read at least -0.02 rad (their lower limits in `robot_limits.csv`): `enable()` refuses a measured pose outside the limits.

**Record:** append a dated entry to the log and commit, after your go.

**Setup is complete when B4 passes.**

## 5. Science-critical

Yes. The zero sets the joint-angle reference for everything that comes later: FK, the safety limits in rad, hand-eye calibration and recorded datasets. AGENTS.md counts calibration as sci-, so the branch stays `sci-robot-setup`. The diff is only the plan and the log, so the sci-review is short. It should check that the log holds the raw outputs and the sources for K2 and K3.

## 6. Risks: what could silently give a wrong answer

- **Zero set at the wrong pose.** Every joint angle would then carry a constant offset, and nothing would raise an error. Mitigations: the K2 pose comes from a named Seeed source, there is a photo, and `foundation.md` step 8a compares the real arm with the URDF in MeshCat. One open point: I have not confirmed that Seeed's zero pose is the URDF's q = 0. If it is not, the offsets go into `robot_geometry.csv`, not into the motors.
- **Zero not retained after power-off.** A7 tests exactly this.
- **Position wrap.** A joint just below zero could read about 6.28 rad. The future safety gate would refuse it, but kinematics code would get it wrong. A7 step 3 tests this.
- **Overwritten factory parameters with no record.** The A5 export before writing prevents it.
- **Two motors on the same ID during A4.** Only one motor is ever connected while an ID is written.
- **A gateway left running.** It holds the bus, so later scans show 0 motors, which looks like a wiring fault. Stopping by PID and closing Studio before every scan prevent it.
- **Different SDK versions on the two OSes.** Both are pinned to 0.6.1.
- **Seeed's beta docs changing.** The plan follows the guide at commit `e49e28c`, the one pinned in `refs/README.md` and still the latest.

## 7. Questions for Claude

- **Repo template rename vs. `sci-robot-setup` scope:** The user asked to forget `foundation.md` for now, use a unified `hivelab` Python 3.13 env, and start filling the package env, believing the `my_project` -> `hivelab` rename was already done. On `sci-robot-setup`, `src/my_project/`, `pyproject.toml`, `environment.yml`, `.no-mistakes.yaml`, and `tests/test_smoke.py` are still named `my_project`/`my-project`. Confirm whether the rename + initial `environment.yml` updates (`python=3.13`, `motorbridge`, etc.) should land as a step on `sci-robot-setup` or a separate setup branch first, and which starter packages belong in `environment.yml` right now.
  - **Resolved:** the rename and the env pin landed in commit `e50a7bd`.
  - **Claude's answer (2026-12-11), kept for the record:**
    - **Branch:** do the rename on its own `feat/setup` branch from `main`, as `foundation.md` step 0 planned. It is routine work (Gemini), and keeping it off this branch means the sci-review only covers the plan and the log. Merge it, then rebase `sci-robot-setup` on `main`. That is trivial because this branch has no commits yet. Do not commit this untracked plan on `feat/setup`.
    - **`environment.yml` now:** only what this plan uses: `python=3.13`, `pip`, the dev tools already listed, and `motorbridge==0.6.1` under `pip:`. Pinocchio and MeshCat wait until `foundation.md` resumes.
    - **Channels:** list only `conda-forge` plus `nodefaults`. The local conda config falls back to `defaults`, and this way both OSes build the env from the same channel.
    - **Pin, don't upgrade:** replace `pip install --upgrade motorbridge` in A2 with the pin in `environment.yml`. As written, `--upgrade` contradicts B2 and the risks section ("both pinned"). If 0.6.2 ships before Monday, Windows and Ubuntu would get different SDKs.
