"""Kinematic and gravity model of the reBot B601-RS arm, built from Seeed's URDF.

All quantities are SI: angles in rad, lengths in m, torques in N·m. The base frame is
the URDF ``base_link``, and ``T_a_b`` is the pose of frame b in frame a (4x4, metres).
The model computes for any finite joint angles; joint ranges are checked by the
safety gate, not here. Each function raises ValueError for a wrong shape or a
non-finite angle, and TypeError for bool or non-numeric angles.

``fk_origins_gravity`` gives the tool pose, the joint origins and g(q) from one
forward-kinematics pass, for the safety gate, which needs all three for every waypoint.
"""

import functools
import importlib.resources
import threading
from pathlib import Path

import numpy as np
import pinocchio as pin

from hivelab.arm.backend import checked_joint_array
from hivelab.constants import GRAVITY_M_S2, JOINT_NAMES, TCP_FRAME

URDF_PATH = Path(
    importlib.resources.files("hivelab").joinpath("assets/rebot_b601_rs/ReBot_Arm_RS.urdf")
)

# The URDF also models the two gripper fingers as sliding joints; they are locked.
_FINGER_JOINT_NAMES = ("gripper_joint1", "gripper_joint2")

# One Pinocchio Data per thread, reused by every call (see _model_and_data).
_per_thread = threading.local()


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


def _model_and_data() -> tuple[pin.Model, pin.Data, int]:
    """Return the model, this thread's reusable Data, and the tool frame's id."""
    model, tcp_frame_id = _load_model()
    # Creating a Data took longer than the algorithms that fill it (2026-12-18 audit:
    # 38 times slower over a move's checks), so each thread keeps one. The algorithms
    # used here recompute from q every field they return, so a reused Data gives the
    # same numbers as a new one, bit for bit (checked on seeded inputs, 2026-12-18).
    # One per thread, because two threads filling one Data would mix their results.
    data = getattr(_per_thread, "data", None)
    if data is None:
        data = model.createData()
        _per_thread.data = data
    return model, data, tcp_frame_id


def _joint_origins(model: pin.Model, data: pin.Data) -> np.ndarray:
    """Read the joint origins, (6, 3) in m, from a Data after forward kinematics."""
    return np.array([data.oMi[model.getJointId(name)].translation for name in JOINT_NAMES])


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
    q = checked_joint_array("q_rad", q_rad, finite=True)
    model, data, tcp_frame_id = _model_and_data()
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
    q = checked_joint_array("q_rad", q_rad, finite=True)
    model, data, _ = _model_and_data()
    pin.forwardKinematics(model, data, q)
    return _joint_origins(model, data)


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
    q = checked_joint_array("q_rad", q_rad, finite=True)
    model, data, _ = _model_and_data()
    return np.array(pin.computeGeneralizedGravity(model, data, q))


def fk_origins_gravity(q_rad: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return ``fk_tcp``, ``joint_origins_m`` and ``gravity_torque_nm`` at q, in one pass.

    The same numbers as the three functions, from one forward-kinematics pass: the
    safety gate needs all three for every waypoint.

    Parameters
    ----------
    q_rad : np.ndarray
        Angles of joints 1-6, shape (6,), in rad.

    Returns
    -------
    T_base_tcp : np.ndarray
        Shape (4, 4), as ``fk_tcp``.
    joint_origins_m : np.ndarray
        Shape (6, 3), in m, as ``joint_origins_m``.
    gravity_nm : np.ndarray
        Shape (6,), in N·m, as ``gravity_torque_nm``.
    """
    q = checked_joint_array("q_rad", q_rad, finite=True)
    model, data, tcp_frame_id = _model_and_data()
    # framesForwardKinematics runs forward kinematics (the joint origins, data.oMi), then
    # places the frames (the tool, data.oMf).
    pin.framesForwardKinematics(model, data, q)
    T_base_tcp = np.array(data.oMf[tcp_frame_id].homogeneous)
    origins_m = _joint_origins(model, data)
    gravity_nm = np.array(pin.computeGeneralizedGravity(model, data, q))
    return T_base_tcp, origins_m, gravity_nm
