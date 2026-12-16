"""Kinematic and gravity model of the reBot B601-RS arm, built from Seeed's URDF.

All quantities are SI: angles in rad, lengths in m, torques in N·m. The base frame is
the URDF ``base_link``, and ``T_a_b`` is the pose of frame b in frame a (4x4, metres).
The model computes for any finite joint angles; joint ranges are checked by the
safety gate, not here. Each function raises ValueError for a wrong shape or a
non-finite angle, and TypeError for bool or non-numeric angles.
"""

import functools
import importlib.resources
from pathlib import Path

import numpy as np
import pinocchio as pin

JOINT_NAMES: tuple[str, ...] = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
TCP_FRAME = "gripper_end"

# Pinocchio's default gravity (Model.gravity981). The known-answer torques in
# tests/known_answers/robot_gravity.csv were computed with it: with standard gravity
# (9.80665) the zero-pose J3 torque would be 6.978 N·m, outside its 0.001 tolerance.
GRAVITY_M_S2 = 9.81

URDF_PATH = Path(
    importlib.resources.files("hivelab").joinpath("assets/rebot_b601_rs/ReBot_Arm_RS.urdf")
)

# The URDF also models the two gripper fingers as sliding joints; they are locked.
_FINGER_JOINT_NAMES = ("gripper_joint1", "gripper_joint2")


@functools.cache
def _load_model() -> tuple[pin.Model, int]:
    """Build the six-joint arm model once; return it with the tool frame's id."""
    full_model = pin.buildModelFromUrdf(str(URDF_PATH))

    # Pinocchio returns an out-of-range id for a missing name instead of raising,
    # so every name used below is checked first.
    for name in (*JOINT_NAMES, *_FINGER_JOINT_NAMES):
        if not full_model.existJointName(name):
            raise ValueError(f"{URDF_PATH.name} has no joint named {name!r}")
    if not full_model.existFrame(TCP_FRAME):
        raise ValueError(f"{URDF_PATH.name} has no frame named {TCP_FRAME!r}")

    # Lock both fingers at 0 m so the model has exactly the six arm joints. Their mass
    # stays in the model, and their opening does not change gravity torques because
    # the two fingers move symmetrically.
    finger_ids = [full_model.getJointId(name) for name in _FINGER_JOINT_NAMES]
    model = pin.buildReducedModel(full_model, finger_ids, pin.neutral(full_model))
    model_joint_names = tuple(model.names)[1:]  # names[0] is Pinocchio's fixed "universe"
    if model_joint_names != JOINT_NAMES:
        raise ValueError(f"expected joints {JOINT_NAMES}, the model has {model_joint_names}")

    # The names alone do not fix the size: Pinocchio gives a URDF "continuous" joint two
    # configuration values (cos and sin of the angle). So check nq and nv, and check that
    # the tool frame survived the reduction, on the model that is actually returned.
    n_joints = len(JOINT_NAMES)
    if model.nq != n_joints or model.nv != n_joints:
        raise ValueError(f"expected nq = nv = {n_joints}, got nq = {model.nq}, nv = {model.nv}")
    if not model.existFrame(TCP_FRAME):
        raise ValueError(f"the reduced model has no frame named {TCP_FRAME!r}")

    # Set gravity explicitly, so a change of Pinocchio's default cannot shift the torques.
    model.gravity.linear = np.array([0.0, 0.0, -GRAVITY_M_S2])
    return model, model.getFrameId(TCP_FRAME)


def _checked_q(q_rad: np.ndarray) -> np.ndarray:
    """Return q_rad as a float array; raise unless it holds six finite real angles."""
    q = np.asarray(q_rad)

    # NumPy would quietly read True as 1.0 rad and the string "0.5" as 0.5 rad, so only
    # integer or float input is accepted. NumPy does not count bool as an integer type.
    is_integer = np.issubdtype(q.dtype, np.integer)
    is_float = np.issubdtype(q.dtype, np.floating)
    if not (is_integer or is_float):
        raise TypeError(f"q_rad must hold real numbers, got dtype {q.dtype}")
    q = q.astype(float)

    if q.shape != (len(JOINT_NAMES),):
        raise ValueError(f"q_rad must have shape ({len(JOINT_NAMES)},), got {q.shape}")
    if not np.all(np.isfinite(q)):
        raise ValueError(f"q_rad must be finite, got {q}")
    return q


def fk_tcp(q_rad: np.ndarray) -> np.ndarray:
    """Pose of the tool frame ``gripper_end`` in the base frame.

    Parameters
    ----------
    q_rad : np.ndarray
        Angles of joints 1-6, shape (6,), in rad.

    Returns
    -------
    np.ndarray
        ``T_base_tcp``, shape (4, 4): rotation and translation (m) of the tool frame.
    """
    q = _checked_q(q_rad)
    model, tcp_frame_id = _load_model()
    data = model.createData()
    pin.framesForwardKinematics(model, data, q)
    return np.array(data.oMf[tcp_frame_id].homogeneous)


def joint_origins_m(q_rad: np.ndarray) -> np.ndarray:
    """Positions of the origins of joints 1-6 in the base frame.

    Parameters
    ----------
    q_rad : np.ndarray
        Angles of joints 1-6, shape (6,), in rad.

    Returns
    -------
    np.ndarray
        Shape (6, 3), in m; row ``k - 1`` is the origin of joint k.
    """
    q = _checked_q(q_rad)
    model, _ = _load_model()
    data = model.createData()
    pin.forwardKinematics(model, data, q)
    return np.array([data.oMi[model.getJointId(name)].translation for name in JOINT_NAMES])


def gravity_torque_nm(q_rad: np.ndarray) -> np.ndarray:
    """Torque each joint must apply to hold the empty arm still against gravity.

    This is Pinocchio's generalized gravity g(q), in the URDF joint convention; the
    motor-side sign is applied later, through ``motor_to_urdf_sign``. No payload.

    Parameters
    ----------
    q_rad : np.ndarray
        Angles of joints 1-6, shape (6,), in rad.

    Returns
    -------
    np.ndarray
        Shape (6,), in N·m; entry ``k - 1`` is joint k.
    """
    q = _checked_q(q_rad)
    model, _ = _load_model()
    data = model.createData()
    return np.array(pin.computeGeneralizedGravity(model, data, q))
