"""``hivelab.constants`` is the one home of the station constants (sub-plan 07p, D6).

Values already pinned next to their use are not repeated here: ``GRAVITY_M_S2``
(test_robot_model), ``CONTROL_PERIOD_S`` (test_trajectory) and the three protocol ranges
(test_backend_contract).
"""

import ast
import dataclasses
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from hivelab import constants
from hivelab.constants import FLOOR_FIRST_JOINT, JOINT_NAMES, N_JOINTS, TCP_FRAME
from hivelab.robot.model import URDF_PATH, joint_origins_m
from hivelab.safety.gate import SafetyViolation, check_target
from hivelab.safety.limits import load_limits

_REPO = Path(__file__).resolve().parents[1]
_CONSTANTS_FILE = Path(constants.__file__).resolve()
_CONSTANT_NAMES = {name for name in vars(constants) if name.isupper()}


def _syntax_tree(path: Path) -> ast.Module:
    return ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def test_the_module_holds_exactly_the_eleven_station_constants() -> None:
    assert _CONSTANT_NAMES == {
        "N_JOINTS",
        "JOINT_NAMES",
        "TCP_FRAME",
        "GRAVITY_M_S2",
        "CONTROL_PERIOD_S",
        "RUNLOG_COMMIT_PERIOD_S",
        "RUNLOG_BYTES_PER_S",
        "PROTOCOL_Q_MAX_RAD",
        "PROTOCOL_DQ_MAX_RAD_S",
        "PROTOCOL_TAU_MAX_NM",
        "FLOOR_FIRST_JOINT",
    }


def test_every_array_constant_is_read_only() -> None:
    arrays_seen = 0
    for name in _CONSTANT_NAMES:
        value = getattr(constants, name)
        if isinstance(value, np.ndarray):
            assert not value.flags.writeable, name
            arrays_seen += 1
    assert arrays_seen == 3  # the three protocol ranges


def test_joint_names_and_tool_frame_match_the_urdf() -> None:
    # Walk the URDF chain from the tool frame down to the base and keep the moving joints.
    joint_above_link = {}
    for joint in ET.parse(URDF_PATH).getroot().findall("joint"):
        joint_above_link[joint.find("child").get("link")] = joint

    assert TCP_FRAME == "gripper_end"  # AGENTS.md, project facts
    link = TCP_FRAME
    moving_joints = []
    while link != "base_link":
        joint = joint_above_link[link]
        if joint.get("type") != "fixed":
            moving_joints.append(joint.get("name"))
        link = joint.find("parent").get("link")

    assert tuple(reversed(moving_joints)) == JOINT_NAMES
    assert N_JOINTS == len(JOINT_NAMES)


def test_floor_first_joint_is_the_first_joint_whose_height_can_change() -> None:
    # 1-based: FLOOR_FIRST_JOINT = 3 means joint3, at row 2 of joint_origins_m.
    assert JOINT_NAMES[FLOOR_FIRST_JOINT - 1] == "joint3"

    limits = load_limits()
    rng = np.random.default_rng(0)
    heights_m = []
    for _ in range(200):
        q_rad = rng.uniform(limits.joint_position_min_rad, limits.joint_position_max_rad)
        heights_m.append(joint_origins_m(q_rad)[:, 2])
    height_range_m = np.ptp(np.array(heights_m), axis=0)

    # The joints before it never move up or down, so a floor check on them would be empty.
    np.testing.assert_allclose(height_range_m[: FLOOR_FIRST_JOINT - 1], 0.0, atol=1e-12)
    assert height_range_m[FLOOR_FIRST_JOINT - 1] > 0.01


def test_arm_clearance_floor_is_checked_on_joints_3_to_6_only() -> None:
    # With the floor above the whole arm, every checked joint is reported: an off-by-one
    # in FLOOR_FIRST_JOINT would add joint2 or lose joint3.
    limits = dataclasses.replace(load_limits(), arm_clearance_joint_z_min_m=10.0)
    with pytest.raises(SafetyViolation) as exc_info:
        check_target(np.zeros(N_JOINTS), limits)

    reported = []
    for reason in exc_info.value.reasons:
        if "arm_clearance_joint_z_min_m" in reason:
            reported.append(reason.split()[0])
    assert reported == ["joint3", "joint4", "joint5", "joint6"]


def test_constants_module_imports_only_the_standard_library_and_numpy() -> None:
    # Keeps it free of import cycles: it can never depend on the rest of hivelab (D6).
    allowed = set(sys.stdlib_module_names) | {"numpy"}
    for node in ast.walk(_syntax_tree(_CONSTANTS_FILE)):
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert alias.name.split(".")[0] in allowed, alias.name
        elif isinstance(node, ast.ImportFrom):
            assert node.module.split(".")[0] in allowed, node.module


def test_constants_are_imported_from_constants_and_never_redefined() -> None:
    # D6, no re-exports: a second import path or a local copy could silently drift.
    source_files = sorted((_REPO / "src" / "hivelab").rglob("*.py"))
    test_files = sorted((_REPO / "tests").glob("*.py"))
    assert source_files and test_files
    problems = []

    for path in source_files + test_files:
        for node in ast.walk(_syntax_tree(path)):
            if isinstance(node, ast.ImportFrom) and node.module != "hivelab.constants":
                for alias in node.names:
                    if alias.name in _CONSTANT_NAMES:
                        problems.append(f"{path.name}: imports {alias.name} from {node.module}")

    # A private copy such as _FLOOR_FIRST_JOINT counts as a redefinition too.
    for path in source_files:
        if path.resolve() == _CONSTANTS_FILE:
            continue
        for node in ast.walk(_syntax_tree(path)):
            is_assignment = isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store)
            if is_assignment and node.id.lstrip("_") in _CONSTANT_NAMES:
                problems.append(f"{path.name}: assigns {node.id}")

    assert problems == []
