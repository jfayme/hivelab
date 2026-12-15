"""Numpy model of the B601-RS read from its URDF, and the limits decided on 2026-12-14.

Shared by the scripts in this folder. Heights are from the base_link origin: the bottom face of
base_link.STL is at z = 0, so the table is at z = 0 if the base sits directly on it.
"""

import xml.etree.ElementTree as ET
from itertools import product
from pathlib import Path

import numpy as np

# Gravity, m/s^2: Pinocchio's default Model.gravity981, which Seeed's zero-pose torques also use.
GRAVITY_M_S2 = 9.81
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
TOOL_FRAME = "gripper_end"

# Limits as decided on 2026-12-14 (tests/known_answers/robot_limits.csv). FF_CAP_NM holds the
# joint-2 cap before that day's decision (12 N*m; now 16), as the analyses were run with it.
Q_MIN_RAD = np.array([-2.5307, -0.02, -0.02, -1.3963, -1.5708, -1.5708])
Q_MAX_RAD = np.array([2.5307, 2.9671, 3.14, 1.3963, 1.5708, 1.5708])
V_MAX_RAD_S = 0.35
BOX_M = {"x": (0.05, 0.53), "y": (-0.5, 0.5), "z": (0.10, 0.65)}
REACH_M, KEEPOUT_M, JOINT_FLOOR_M = 0.5278, 0.16, 0.08
FF_CAP_NM = np.array([12, 12, 12, 4, 4, 4.0])
KP_NM_RAD = np.array([50, 100, 100, 40, 40, 40.0])


def rpy_matrix(roll, pitch, yaw):
    """Return the rotation matrix of a URDF roll-pitch-yaw triple."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def axis_angle_matrix(axis, angle_rad):
    """Return the rotation by angle_rad about axis (Rodrigues' formula)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle_rad) * k + (1 - np.cos(angle_rad)) * k @ k


def origin_transform(element):
    """Return the 4x4 transform of a URDF <origin> element (identity if absent)."""
    T = np.eye(4)
    if element is not None:
        T[:3, :3] = rpy_matrix(*[float(v) for v in element.get("rpy", "0 0 0").split()])
        T[:3, 3] = [float(v) for v in element.get("xyz", "0 0 0").split()]
    return T


def read_stl_points(path, voxel_m=0.004):
    """Return the vertices of a binary STL, thinned to one per voxel_m cube."""
    data = path.read_bytes()
    n_triangles = int(np.frombuffer(data[80:84], "<u4")[0])
    if len(data) != 84 + 50 * n_triangles:
        raise ValueError(f"{path} is not a binary STL of {n_triangles} triangles")
    record = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    vertices = np.frombuffer(data[84:], record)["v"].reshape(-1, 3).astype(float)
    _, keep = np.unique(np.round(vertices / voxel_m).astype(np.int64), axis=0, return_index=True)
    return vertices[keep]


class ArmModel:
    """Forward kinematics and gravity torques of the arm, read from its URDF."""

    def __init__(self, urdf_path):
        self.root = ET.parse(urdf_path).getroot()
        self.joints = list(self.root.iter("joint"))
        joint_by_name = {j.get("name"): j for j in self.joints}
        self.axes = {
            n: np.array([float(v) for v in joint_by_name[n].find("axis").get("xyz").split()])
            for n in JOINT_NAMES
        }

        # Mass and centre of mass of each link, in its own frame.
        self.inertial = {}
        for link in self.root.iter("link"):
            inertial = link.find("inertial")
            if inertial is not None:
                mass_kg = float(inertial.find("mass").get("value"))
                com_m = origin_transform(inertial.find("origin"))[:3, 3]
                self.inertial[link.get("name")] = (mass_kg, com_m)

        # Links carried by each joint: everything at or below its child link.
        children = {}
        for j in self.joints:
            children.setdefault(j.find("parent").get("link"), []).append(
                j.find("child").get("link")
            )

        def subtree(link):
            out = [link]
            for child in children.get(link, []):
                out += subtree(child)
            return out

        self.below = {n: subtree(joint_by_name[n].find("child").get("link")) for n in JOINT_NAMES}
        self.total_mass_kg = sum(m for m, _ in self.inertial.values())

    def frames(self, q_rad):
        """Return link frames and joint frames (before rotation) in base_link, as 4x4 arrays."""
        links, joint_frames = {"base_link": np.eye(4)}, {}
        angles = dict(zip(JOINT_NAMES, q_rad, strict=True))
        pending = list(self.joints)
        while pending:
            for j in list(pending):
                parent = j.find("parent").get("link")
                if parent not in links:
                    continue
                T = links[parent] @ origin_transform(j.find("origin"))
                joint_frames[j.get("name")] = T
                if j.get("type") in ("revolute", "continuous"):
                    rotation = np.eye(4)
                    axis = [float(v) for v in j.find("axis").get("xyz").split()]
                    rotation[:3, :3] = axis_angle_matrix(axis, angles.get(j.get("name"), 0.0))
                    T = T @ rotation
                links[j.find("child").get("link")] = T
                pending.remove(j)
        return links, joint_frames

    def joint_axis_and_origin(self, joint_frames, name):
        """Return a joint's axis (unit vector) and origin, both in base_link."""
        T = joint_frames[name]
        return T[:3, :3] @ self.axes[name], T[:3, 3]

    def gravity_torque_nm(self, q_rad):
        """Return the torque each joint needs to hold the arm still, N*m (sign as Pinocchio g)."""
        links, joint_frames = self.frames(q_rad)
        tau = np.zeros(6)
        for k, name in enumerate(JOINT_NAMES):
            axis, joint_origin = self.joint_axis_and_origin(joint_frames, name)
            for link in self.below[name]:
                if link in self.inertial:
                    mass_kg, com_m = self.inertial[link]
                    com_world = links[link][:3, :3] @ com_m + links[link][:3, 3]
                    weight = np.array([0, 0, -mass_kg * GRAVITY_M_S2])
                    tau[k] -= axis @ np.cross(com_world - joint_origin, weight)
        return tau

    def payload_lever_nm_kg(self, q_rad):
        """Return the extra joint torque per kg of payload at the tool point, N*m/kg."""
        links, joint_frames = self.frames(q_rad)
        tool = links[TOOL_FRAME][:3, 3]
        lever = np.zeros(6)
        for k, name in enumerate(JOINT_NAMES):
            axis, joint_origin = self.joint_axis_and_origin(joint_frames, name)
            lever[k] = -axis @ np.cross(tool - joint_origin, np.array([0, 0, -GRAVITY_M_S2]))
        return lever

    def joint_points_m(self, q_rad):
        """Return the origins of joints 1-6 (6, 3) and the tool point (3,), in base_link."""
        links, joint_frames = self.frames(q_rad)
        origins = np.array([joint_frames[n][:3, 3] for n in JOINT_NAMES])
        return origins, links[TOOL_FRAME][:3, 3]

    def tool_speed_max_m_s(self, q_rad, eps_rad=1e-6):
        """Return the largest tool speed with every joint at +-V_MAX_RAD_S (64 sign patterns)."""
        tool = self.joint_points_m(q_rad)[1]
        columns = [
            (self.joint_points_m(q_rad + eps_rad * np.eye(6)[i])[1] - tool) / eps_rad
            for i in range(6)
        ]
        jacobian = np.column_stack(columns)
        speeds = [
            np.linalg.norm(jacobian @ (V_MAX_RAD_S * np.array(signs)))
            for signs in product((-1, 1), repeat=6)
        ]
        return max(speeds)

    def collision_points_m(self, mesh_dir):
        """Return each moving link's collision-mesh points in its own frame (not base or link1)."""
        points = {}
        for link in self.root.iter("link"):
            collision = link.find("collision")
            if collision is None or link.get("name") in ("base_link", "link1"):
                continue
            T = origin_transform(collision.find("origin"))
            filename = Path(collision.find("geometry/mesh").get("filename")).name
            vertices = read_stl_points(Path(mesh_dir) / filename)
            points[link.get("name")] = vertices @ T[:3, :3].T + T[:3, 3]
        return points

    def lowest_body_point_m(self, q_rad, collision_points):
        """Return the lowest z of any collision-mesh point at pose q_rad."""
        links, _ = self.frames(q_rad)
        lowest = [
            (pts @ links[name][:3, :3].T + links[name][:3, 3])[:, 2].min()
            for name, pts in collision_points.items()
        ]
        return min(lowest)


def passes(arm, q_rad):
    """Return True if a pose passes the decided M1 checks.

    The checks: tool box, reach and keep-out on the tool point only, and the origins of joints
    3-6 at least JOINT_FLOOR_M above the table. Joint ranges are not checked here: the poses
    are sampled inside them.
    """
    joint_origins, tool = arm.joint_points_m(q_rad)
    radius = np.hypot(tool[0], tool[1])
    in_box = all(BOX_M[a][0] <= tool[i] <= BOX_M[a][1] for i, a in enumerate("xyz"))
    in_ring = KEEPOUT_M <= radius <= REACH_M
    above_floor = joint_origins[2:, 2].min() >= JOINT_FLOOR_M
    return bool(in_box and in_ring and above_floor)
