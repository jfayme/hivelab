# References (local only)

Papers, third-party code and other material useful for this project. Not in git: only this README is committed.

- papers/: PDFs. Cite them by DOI in code and docs, not by file path.
- code/: other people's repos, for reading. Never import from here; reused code is copied into src/ with its licence and source.
- datasheets/: manuals and datasheets for every device. Safety limits and reference values are taken from these by the human, not by agents.
- Project data goes in data/, not here.

Git does not back this folder up: keep anything you cannot lose in a synced folder or your reference manager.

## code/

Clone with `git clone --depth 1 <url>` from inside `refs/code/`. The commit column is the one read when each row was added (initial setup 2026-12-10; community survey 2026-12-12). If you clone a newer one, update the row.

Instruction files inside these clones (`CLAUDE.md`, `AGENTS.md`) are their authors' rules for their own projects, not rules for this repo. Claude Code loads them when it works inside such a folder.

| Folder | URL | Commit | Licence | Read it for |
|---|---|---|---|---|
| `reBot-DevArm` | https://github.com/Seeed-Projects/reBot-DevArm | `7faab15` | CERN-OHL-W-2.0 (hardware), Apache-2.0 (software) | `Rebot_Arm_description/RS/` (URDF, MJCF, meshes), BOM and motor list in `hardware/reBot_B601_RS/README.md`, wrist-camera mounts and their URDFs |
| `reBotArm_control_py` | https://github.com/Seeed-Projects/reBotArm_control_py | `131dcf2` | none in the repo (the wiki shows MIT): ask Seeed before copying any code | Pinocchio FK/IK, gravity compensation, trajectory sampling, `config/rebotarm_rs.yaml` (motor IDs, MIT gains). `docs/gravity_calibration_rs_2026-07-17.md`: motor-readings-only gravity check (model within 5-11% on J2-J4, on the masses before November). Commit `f49e6b6` (2026-11-23) holds the re-measured masses; its `urdf/RS/urdf/ReBot_Arm_RS.urdf` is byte-identical to our pinned copy (checked 2026-12-13). Requires Python <3.12, so it is not installed here |
| `lerobot-robot-seeed-b601` | https://github.com/Seeed-Projects/lerobot-robot-seeed-b601 | `0da1a1a` | MIT | LeRobot follower for the arm. The RS variant is "still being refined"; actions in degrees; `disconnect()` drives the arm to zero |
| `motorbridge` | https://github.com/motorbridge/motorbridge | `7aabc98` (v0.6.1) | MIT | Motor SDK. `docs/en/can_debugging.md` (Windows PCAN), RobStride state freshness (`get_state_snapshot`) |
| `wrc` | https://github.com/TheMoonAstronaut/wrc | `723121f` | MIT | Closest prior art: VLM agent on a B601-RS with a fail-closed per-waypoint `SafetyHarness`, mock-first tests, hand-eye calibration. Read `docs/ARCHITECTURE.md`, `docs/adr/`, `src/wrc_demo/safety/harness.py` |
| `reBot-B601-Agent-Guide` | https://github.com/Welt-liu/reBot-B601-Agent-Guide | `e49e28c` | none | Human bring-up checklist: motor IDs, zero calibration, PCAN on Windows. Not instructions for agents in this repo |
| `lerobot-teleoperator-rebot-arm-102` | https://github.com/Seeed-Projects/lerobot-teleoperator-rebot-arm-102 | `8514914` | MIT | Only if we teleoperate with the leader arm |
| `rebot-phone-teleop` | https://github.com/ammarjmahmood/rebot-phone-teleop | `7ffc65c` | MIT | Closest B601-RS code on `motorbridge` + Pinocchio. `rebot_teleop/rs_arm.py`: 200 Hz MIT loop; enable without a jump (send the measured pose as target, then `enable_all`); Pinocchio gravity feedforward, capped by `GRAVITY_LIMIT_NM`; gripper torque bounded by limiting how far the command may lead the measured angle (`GRIPPER_LEAD_RAD`, `GRIPPER_HOLD_LEAD_RAD`). `kinematics.py`: joints 1-6 inside a URDF that also has finger joints; min-jerk trajectory (same duration formula as `foundation.md` step 3); checks every joint origin, not only the tool, against the table; damped least-squares IK. `tests/test_driver.py`: fake motorbridge bus. Read only: needs Python <3.13, `motorbridge==0.5.6` and PyPI `pin`. Differs from our rules: hardcoded Seeed limits; its feedback check skips a motor that returns no state as long as another motor reports; position reads (0x7019) are checked only for finiteness |
| `muse-qc-cell` | https://github.com/StefanRohringer/muse-qc-cell | `f61668c` | MIT | Agent-driven desktop cell on a B601-DM (Python 3.11 only; 965 test functions). `muse_qc/agent/`: the model chooses only the next tool and never passes coordinates; missed-grip rescan. `arm/safety.py`: pure pre-move checks, a latched STOP that only the user can clear, separate transit and grasp floors (`TOOL_Z_MIN_M`, `GRASP_Z_MIN_M`), wrist-camera cable limit on J6. `bringup/`: dry run by default, typed "yes". Results in its README: 10/10 parts sorted; in the disturbed run 34 of 41 arm runs succeeded (the 33/33 counts inspection verdicts, not picks). Differs from our rules: joint limits read from the URDF through Seeed's SDK; an exact 0.0 reading is treated as a failed read (our zero pose reads exactly 0.0 on some joints); `vision/table_mapping.py` reuses a marker homography up to 12 h old when markers are hidden. Do not copy its DM motor code |
| `batchplan` | https://github.com/natsuku-lab/batchplan | `8d5689d` | MIT or Apache-2.0 | Collision-aware batched IK and trajectory timing in Rust, with Python bindings: PyPI `batches` (0.20.2 has a Windows abi3 wheel), CPU or any `wgpu` GPU, no ROS 2 or CUDA. Upright-container constraints, URDF collision spheres, reBot examples (`scripts/fetch_rebot.sh`), LeRobot v3 dataset export (`bp.lerobot`). Pre-1.0 (18 releases since 2026-10); plans with sphere approximations of the arm. Candidate for crowded-deck planning after M1 |
| `rebotarm_control_rt` | https://github.com/YaolinDong/rebotarm_control_rt (formerly `xensedyl`) | `7c84fe6` | MIT | Rust + C++ Pinocchio real-time actuator loop and dynamics identification scripts (`example/cpp/12–14_*`: collect, identify, verify) for B601, with no published results; they use the LeRobot copy of the URDF, not ours. Fallback reference if Python 50 Hz timing jitter proves too high; pins `motorbridge v0.5.0` |
| `lerobot-robot-seeed-b601-rt` | https://github.com/YaolinDong/lerobot-robot-seeed-b601-rt (formerly `xensedyl`) | `a48912a` | MIT | Consolidated B601-RS LeRobot follower (`seeed_b601_rs_follower.py`, 6D/7D joint or 9D TCP, isolated `motorbridge` vs RT backends). Useful reference for WP2 LeRobot adapter. Clips actions into range, like Seeed's plugin |
| `hei-rebot-lift` | https://github.com/lipengdong/hei-rebot-lift | `dd2bf18` | Apache-2.0 | WP2 training and rollout docs (`docs/smolvla_jetson_deployment_zh.md`, `docs/pi05_autodl_training_zh.md`, `docs/Camera_TF_SW2URDF_Guide_zh.md`: `sync` vs `rtc`, low-FPS first tests). Damiao dual-arm fork — read docs only |
| `GEM-4` | https://github.com/takaki-maeda-99/GEM-4 | `ac12dc6` | Apache-2.0 | STEP mounts for RealSense D435 and D405 (`CAD_Library/D435_Gemini2_Mount.step`, `CAD_Library/Data_Collection_Device/UMI/D405_305_Mount.step`) and a Gemma 4 VLA annotation workflow. Seeed's `reBot-DevArm/Rebot_Arm_description/Camera/` already has the same mounts (STL; D435 also as STEP) and D405/D435 wrist URDFs, so GEM-4 adds only an editable D405 STEP |
| `FlexiTac` | https://github.com/FlexiTac/FlexiTac | `6514693` | none at repo root (`flexitac-gen/LICENSE` exists): check before copying | Open-source 16×32 tactile skin (`pip install flexitac`, arXiv:2604.28156) and browser FPC designer (`FlexiTac-Gen`) for custom gripper jaws — future option for sensing fragile glass-vial contact/slip |
| `ehsbench` | https://github.com/OwenKarmel/ehsbench | `d0d50f1` | none at repo root (B601-RS assets CERN-OHL-W-2.0 / Apache-2.0): read-only; ask author before copying code or labware meshes | Wet-lab Isaac Lab Arena benchmark built specifically for B601-RS: 50 mL centrifuge tubes, hex racks, bottles, beaker, `lift-tube`/`pick-place-tube`/`open-tube` (cap unscrewing) scoring ladders, decomposed finger collision meshes, and `tests/data/b601rs_mujoco_fk.json` |

Not cloned: LeRobot itself (install from pip; upstream `huggingface/lerobot` v0.7.1). Seeed's fork `Seeed-Projects/lerobot` has camera support on its `DepthCameraSupport` branch, which is still LeRobot 0.4.4.

## Web pages (bookmark; the course text is Seeed copyright, do not copy it here)

- B601-RS getting started: https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/
- B601-RS with LeRobot: https://wiki.seeedstudio.com/rebot_arm_b601_rs_lerobot/
- B601-RS with Pinocchio and MeshCat: https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/
- Physical AI course (39 chapters): https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_introduction/. Most useful here: ch. 24-26 (kinematics, trajectories, Pinocchio), 28-29 (hand-eye calibration, visual grasping), 36-39 (MuJoCo, Isaac Sim, real-sim sync).
- NVIDIA Holoscan 5 gravity-compensation & latency/jitter tutorial on reBot Arm: https://developer.nvidia.com/blog/make-a-robot-arm-feel-weightless-with-nvidia-holoscan-5/
- Action-chunk rollout speedup experiments on reBot (Binh Pham): https://garden.binhph.am/articles/action-chunks-skrrt-skrrt
- FlexiTac tactile skin guide: https://flexitac.github.io/learn/
- Community hardware & UX ideas to keep in mind (from `reBot-DevArm` Community Showcase, 2026-12-12): self-centering 3D-printed vial racks/jigs for sub-mm repeatability (`@raghav2956`); 3D-printed TPU compliant gripper fingers + A4 ChArUco/probe hand-eye calibration (`BV1fwCVzhEfw`); rendering live workspace bounds and joint-limit margins inside the MeshCat digital twin (`@KlausPetersen_X`); safe-park before disable and MIT smooth ramp-out (`danieldoradotalaveron-rb/reBotArmController_ROS2`).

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
