# hivelab
Can a low-cost, vision-guided workstation built around the Seeed reBot B601-RS arm carry out chemist-validated synthesis steps (vial transfer, liquid dosing, heating, sampling) reliably and safely enough for an AI agent to run closed-loop exploratory chemistry, starting with metal-templated imine assemblies?

## Commands
- Environment: `conda env create -f environment.yml`, then `conda activate hivelab`
- Fast tests: `pytest -q -m "not slow and not hardware"`
- Lint and format: `ruff check . --fix` and `ruff format .`
- The `hivelab` command (`hivelab mirror`): after a change to its entry point in `pyproject.toml`, run `pip install --no-deps --no-build-isolation -e .`

## Fresh machine / Ubuntu setup
- The environment: `environment.yml` (Commands above).
- Files the code needs at run time that are not in git (the robot meshes, and any added later): `data/README.md`, with the commands that fetch each one.
- Third-party code and papers in `refs/`: `refs/README.md`, with the URL and commit of each clone.

## Layout
- src/hivelab/: the package. notebooks/: exploration only, never imported.
- tests/known_answers/: reference values supplied by the human, each with its source.
- docs/plans/: one plan per feature (handoff-plan skill). docs/adr/: key decisions and why.
- data/: not in git; data/README.md says where the data came from.
- refs/: local papers and third-party code, not in git. Read when relevant; never import from it; reused code goes into src/ with its licence and source.

## Project facts
- Arm: reBot B601-RS, 6 revolute joints + a 1-motor gripper. RobStride RS06 on joints 1-3, RS00 on joints 4-6 and the gripper. CAN at 1 Mbit/s through a PCAN-USB adapter; motor IDs 1-7, host ID 0xFD; 48 V supply.
- Motor SDK: `motorbridge` (pip; works in radians). Kinematics: Pinocchio from conda-forge (PyPI `pin` has no Windows wheels). Viewer: MeshCat. Tags: `pupil-apriltags`. Hand-eye: OpenCV.
- Robot model: `ReBot_Arm_RS.urdf` from Seeed-Projects/reBot-DevArm, at the commit recorded next to the copy in `src/hivelab/assets/`. Tool frame: `gripper_end`. Meshes live in data/, not in git.
- Control host: Ubuntu 24.04, native, for everything that talks to the arm (ADR-0002, decided 2026-12-14). The Windows 11 laptop is for offline development and simulation only; motorbridge's Windows PCAN backend is marked experimental.
- LeRobot is used only for WP2 (datasets, SmolVLA). Its robot actions and observations are in degrees.
- Seeed's joint limits disagree between the URDF, the wiki and the LeRobot plugin. None of them is a safety limit for this station.

## Units and frames
- Inside the code, SI: rad, rad/s, m, m/s, s, N·m, kg. Chemistry: volumes in µL, concentrations in mol/L, temperatures in °C.
- The unit goes in the name: `q_rad`, `v_max_rad_s`, `tcp_xyz_m`, `volume_ul`, `conc_mol_l`, `temp_c`.
- Degrees only at the edges (LeRobot adapter, human-facing output), converted in one place.
- `T_a_b` is the pose of frame b in frame a (4x4 homogeneous, metres). The base frame is the URDF `base_link`.
- Robotics naming follows Lynch & Park (*Modern Robotics*, 2017): *joint space* (`joint_*`, the joint coordinates q₁…q₆) and *task space* (`task_space_*`, tool-frame pose and velocity; §2.5). *Arm clearance* (`arm_clearance_*`) is this project's own name, not theirs: it keeps joints 3-6 clear of the table, an obstacle constraint in the sense of their Ch. 10. The MIT gains, the park pose, pose A and the error tolerances keep their names, without `joint_`. Reserve *workspace* strictly for the robot's physical reachable set (§2.5), never for a chosen limit region.

## Scientific rules for this project
- Three-bucket constants rule: (1) human safety limits and bench measurements live only in `tests/known_answers/*.csv` (agents may add tests around them, never change expected values); (2) fixed station, hardware and physical constants live only in `src/hivelab/constants.py` (never redefined or re-exported in feature modules); (3) pure mathematical identities and algorithm-local guards stay private next to their formula.
- Every function that computes a quantity gets a known-answer or invariant test.
- Units in names and docstrings; physical constants with their source.
- Fail loudly: no silent fallbacks; report counts of dropped or filled values.
- Fix random seeds; save a provenance file next to every result.

## Robot safety rules
- Every motion command passes through `hivelab.safety` (one gate), and only the arm backend talks to motorbridge.
- Safety limits (joint ranges, speeds, task-space and arm-clearance bounds, gripper torque, stop behaviour) come from the human (tests/known_answers/robot_limits.csv), never from a guess, the URDF or Seeed defaults.
- Fail closed: stale feedback, a timeout, a limit breach or an unknown state stops motion and raises. Never clamp a target into range silently.
- Never set motor zero, write motor IDs or motor parameters, run `lerobot-calibrate`, or use a `motorbridge-cli` command that enables motors. The human does these in MotorBridge Studio.
- Never call the Seeed LeRobot follower's `disconnect()` or `safe_zero()` with labware on the deck: they drive the arm to zero with no collision check.
- Hardware tests are marked `hardware` and run only with the human present. Everything else runs against the simulated arm.

## Workflow
- Who does what: agent-roles skill. Plans: handoff-plan skill. Science review: sci-review skill on sci- branches.
- Anything that changes motion limits, speeds, task-space or arm-clearance bounds, calibration or stop behaviour is a sci- branch.
