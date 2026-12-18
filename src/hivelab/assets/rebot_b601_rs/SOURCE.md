# Source of ReBot_Arm_RS.urdf

- **File:** `ReBot_Arm_RS.urdf`, the kinematic and inertial model of the reBot B601-RS arm.
- **URL:** https://github.com/Seeed-Projects/reBot-DevArm
- **Commit:** `7faab1530837914ad58af5a159111f7781a6a2c5`
- **Upstream path:** `Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf`
- **sha256:** `537a2f5a4ba71eeefe49f09fb9f56379f63635f44835147a4e44da3cac944425`
- **Licence:** CERN-OHL-W-2.0, © 2026 Seeed Studio Co., Ltd. The full text is in `LICENSE` next to this file, copied verbatim from the repository root at the same commit.
- **Copied:** 2026-12-16, by Claude, from `refs/code/reBot-DevArm` (Inc 2 of `docs/plans/foundation.md`).
- **Modified:** no. The file is byte-identical to upstream, including its mixed CRLF/LF line endings; `.gitattributes` marks it `-text` so git never converts them.
- **Meshes:** not copied. The URDF's mesh paths (`../meshes/...`) point to files kept in `data/robot_model/rebot_b601_rs/meshes/` (see `data/README.md`). `hivelab.robot.model` loads the kinematics and inertias without them.
