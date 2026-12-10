# References (local only)

Papers, third-party code and other material useful for this project. Not in git: only this README is committed.

- papers/: PDFs. Cite them by DOI in code and docs, not by file path.
- code/: other people's repos, for reading. Never import from here; reused code is copied into src/ with its licence and source.
- datasheets/: manuals and datasheets for every device. Safety limits and reference values are taken from these by the human, not by agents.
- Project data goes in data/, not here.

Git does not back this folder up: keep anything you cannot lose in a synced folder or your reference manager.

## code/

Clone with `git clone --depth 1 <url>` from inside `refs/code/`. The commit column is the one read when this repo was set up (2026-12-10). If you clone a newer one, update the row.

| Folder | URL | Commit | Licence | Read it for |
|---|---|---|---|---|
| `reBot-DevArm` | https://github.com/Seeed-Projects/reBot-DevArm | `7faab15` | CERN-OHL-W-2.0 (hardware), Apache-2.0 (software) | `Rebot_Arm_description/RS/` (URDF, MJCF, meshes), BOM and motor list in `hardware/reBot_B601_RS/README.md`, wrist-camera mounts and their URDFs |
| `reBotArm_control_py` | https://github.com/Seeed-Projects/reBotArm_control_py | `131dcf2` | none in the repo (the wiki shows MIT): ask Seeed before copying any code | Pinocchio FK/IK, gravity compensation, trajectory sampling, `config/rebotarm_rs.yaml` (motor IDs, MIT gains). Requires Python <3.12, so it is not installed here |
| `lerobot-robot-seeed-b601` | https://github.com/Seeed-Projects/lerobot-robot-seeed-b601 | `0da1a1a` | MIT | LeRobot follower for the arm. The RS variant is "still being refined"; actions in degrees; `disconnect()` drives the arm to zero |
| `motorbridge` | https://github.com/motorbridge/motorbridge | `7aabc98` (v0.6.1) | MIT | Motor SDK. `docs/en/can_debugging.md` (Windows PCAN), RobStride state freshness (`get_state_snapshot`) |
| `wrc` | https://github.com/TheMoonAstronaut/wrc | `723121f` | MIT | Closest prior art: VLM agent on a B601-RS with a fail-closed per-waypoint `SafetyHarness`, mock-first tests, hand-eye calibration. Read `docs/ARCHITECTURE.md`, `docs/adr/`, `src/wrc_demo/safety/harness.py` |
| `reBot-B601-Agent-Guide` | https://github.com/Welt-liu/reBot-B601-Agent-Guide | `e49e28c` | none | Human bring-up checklist: motor IDs, zero calibration, PCAN on Windows. Not instructions for agents in this repo |
| `lerobot-teleoperator-rebot-arm-102` | https://github.com/Seeed-Projects/lerobot-teleoperator-rebot-arm-102 | `8514914` | MIT | Only if we teleoperate with the leader arm |

Not cloned: LeRobot itself (install from pip; upstream `huggingface/lerobot` v0.7.1). Seeed's fork `Seeed-Projects/lerobot` has camera support on its `DepthCameraSupport` branch, which is still LeRobot 0.4.4.

## Web pages (bookmark; the course text is Seeed copyright, do not copy it here)

- B601-RS getting started: https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/
- B601-RS with LeRobot: https://wiki.seeedstudio.com/rebot_arm_b601_rs_lerobot/
- B601-RS with Pinocchio and MeshCat: https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/
- Physical AI course (39 chapters): https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_introduction/. Most useful here: ch. 24-26 (kinematics, trajectories, Pinocchio), 28-29 (hand-eye calibration, visual grasping), 36-39 (MuJoCo, Isaac Sim, real-sim sync).

## papers/

| Paper | DOI / arXiv | Why |
|---|---|---|
| Dai et al., Autonomous mobile robots for exploratory synthetic chemistry, Nature 635, 890 (2024) | 10.1038/s41586-024-08173-7 | The workflow HiveLab extends; supramolecular decision rules |
| Shukor et al., SmolVLA (2025) | arXiv:2506.01844 | WP2 VLA benchmark |
| Physical Intelligence, π0.5 (2025) | arXiv:2504.16054 | Larger VLA for the HPC run (optional) |
| Carpentier et al., The Pinocchio C++ library, SII 2019 | 10.1109/SII.2019.8700380 | Kinematics and dynamics |
| Krogius, Haggenmiller, Olson, Flexible Layouts for Fiducial Tags, IROS 2019 | 10.1109/IROS40897.2019.8967787 | AprilTag 3, used by pupil-apriltags |
| Tsai and Lenz, 3D robotics hand/eye calibration, IEEE T-RA 5, 345 (1989) | 10.1109/70.34770 | One of OpenCV's hand-eye methods |
| Model-chemistry papers (imine/metal assemblies) | to add (you) | Reference conditions and analytical signatures for WP3 |

## datasheets/ (to collect)

RobStride RS00 and RS06 actuators; PCAN-USB adapter; Mean Well LRS-600-48 supply; Seeed Bleeder Module (if fitted); Intel RealSense D405 (or D435, see open question); Runze syringe pumps and 12-port valves (command protocol); IKA RCT digital (serial protocol); 2mag MIXdrive 60; Paradox reactor block.
