"""Gate 2 criterion tests on the committed Pose A rows (sub-plan 09c)."""

import numpy as np
import pytest

from hivelab.constants import CONTROL_PERIOD_S, N_JOINTS
from hivelab.mirror import preview_pose
from hivelab.motion.trajectory import min_jerk_trajectory
from hivelab.safety.gate import SafetyViolation, check_path, check_target
from hivelab.safety.limits import load_limits


def test_pose_a_is_distinct_from_park_and_passes_gate_2_bidirectionally() -> None:
    """Committed pose_a_rad differs from park_pose_rad and passes check_target and park <-> A."""
    limits = load_limits()
    zeros = np.zeros(N_JOINTS, dtype=float)

    # Pre-check note 3: ensure park <-> A checks are non-vacuous (> 0 waypoints).
    assert not np.allclose(limits.pose_a_rad, limits.park_pose_rad)

    check_target(limits.pose_a_rad, limits)

    q_to_a, dq_to_a = min_jerk_trajectory(limits.park_pose_rad, limits.pose_a_rad, limits)
    assert len(q_to_a) > 0
    check_path(limits.park_pose_rad, zeros, q_to_a, dq_to_a, CONTROL_PERIOD_S, limits)

    q_to_park, dq_to_park = min_jerk_trajectory(limits.pose_a_rad, limits.park_pose_rad, limits)
    assert len(q_to_park) == len(q_to_a) > 0
    check_path(limits.pose_a_rad, zeros, q_to_park, dq_to_park, CONTROL_PERIOD_S, limits)

    assert preview_pose(limits.pose_a_rad, limits) == (
        "pose: passes check_target",
        f"path to the park pose ({len(q_to_park)} waypoints): passes check_path",
    )


def test_pose_a_gate_2_check_is_non_trivial_when_perturbed_beyond_limits() -> None:
    """Negative check verifying check_target and preview_pose refuse an out-of-limit pose copy."""
    limits = load_limits()
    bad_pose = limits.pose_a_rad.copy()
    bad_pose[1] = limits.joint_position_max_rad[1] + 0.05

    with pytest.raises(SafetyViolation):
        check_target(bad_pose, limits)

    lines = preview_pose(bad_pose, limits)
    assert lines[0] == "pose: refused by check_target:"
