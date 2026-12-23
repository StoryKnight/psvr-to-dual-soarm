"""SO-101 kinematics with Placo when available and a URDF DLS fallback."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


ASSET_URDF = Path(__file__).resolve().parent / "assets" / "so101_new_calib.urdf"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINT_LIMITS_DEG = {
    "shoulder_pan": (-110.0, 110.0),
    "shoulder_lift": (-100.0, 100.0),
    "elbow_flex": (-96.8, 96.8),
    "wrist_flex": (-95.0, 95.0),
    "wrist_roll": (-157.2, 162.8),
    "gripper": (-10.0, 100.0),
}


def default_urdf_path() -> str:
    return str(ASSET_URDF)


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()


def _origin_transform(xyz: list[float], rpy: list[float]) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, :3] = _rpy_matrix(*rpy)
    transform[:3, 3] = xyz
    return transform


def _axis_transform(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    transform = np.eye(4)
    if np.linalg.norm(axis) == 0:
        return transform
    transform[:3, :3] = Rotation.from_rotvec(axis / np.linalg.norm(axis) * angle_rad).as_matrix()
    return transform


class UrdfChainKinematics:
    def __init__(self, urdf_path: str, target_frame_name: str = "gripper_frame_link") -> None:
        self.urdf_path = urdf_path
        self.target_frame_name = target_frame_name
        self.joint_names = list(ARM_JOINTS)
        self._joints = self._load_chain(urdf_path, target_frame_name)

    def _load_chain(self, urdf_path: str, target_frame_name: str) -> list[dict]:
        root = ET.parse(urdf_path).getroot()
        joints = []
        child_to_joint = {}
        for joint in root.findall("joint"):
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            origin = joint.find("origin")
            xyz = [0.0, 0.0, 0.0]
            rpy = [0.0, 0.0, 0.0]
            if origin is not None:
                if "xyz" in origin.attrib:
                    xyz = [float(v) for v in origin.attrib["xyz"].split()]
                if "rpy" in origin.attrib:
                    rpy = [float(v) for v in origin.attrib["rpy"].split()]
            axis_el = joint.find("axis")
            axis = np.array([0.0, 0.0, 1.0])
            if axis_el is not None and "xyz" in axis_el.attrib:
                axis = np.array([float(v) for v in axis_el.attrib["xyz"].split()], dtype=float)
            child_to_joint[child] = {
                "name": joint.attrib["name"],
                "type": joint.attrib["type"],
                "parent": parent,
                "child": child,
                "xyz": xyz,
                "rpy": rpy,
                "axis": axis,
            }
        link = target_frame_name
        chain = []
        while link in child_to_joint:
            joint = child_to_joint[link]
            chain.append(joint)
            link = joint["parent"]
        chain.reverse()
        return chain

    def forward_kinematics(self, joint_pos_deg: np.ndarray) -> np.ndarray:
        angles = {
            name: np.deg2rad(float(joint_pos_deg[i]))
            for i, name in enumerate(self.joint_names)
        }
        transform = np.eye(4)
        for joint in self._joints:
            transform = transform @ _origin_transform(joint["xyz"], joint["rpy"])
            if joint["type"] in {"revolute", "continuous"}:
                angle = angles.get(joint["name"], 0.0)
                transform = transform @ _axis_transform(joint["axis"], angle)
        return transform

    def inverse_kinematics(
        self,
        current_joint_pos: np.ndarray,
        desired_ee_pose: np.ndarray,
        position_weight: float = 1.0,
        orientation_weight: float = 0.01,
        max_iters: int = 12,
    ) -> np.ndarray:
        q = np.array(current_joint_pos[: len(self.joint_names)], dtype=float)
        target_pos = desired_ee_pose[:3, 3]
        target_rot = Rotation.from_matrix(desired_ee_pose[:3, :3])
        for _ in range(max_iters):
            current = self.forward_kinematics(q)
            pos_err = target_pos - current[:3, 3]
            rot_err = (target_rot * Rotation.from_matrix(current[:3, :3]).inv()).as_rotvec()
            err = np.concatenate([position_weight * pos_err, orientation_weight * rot_err])
            jac = np.zeros((6, len(self.joint_names)))
            eps = 0.25
            for i in range(len(self.joint_names)):
                dq = q.copy()
                dq[i] += eps
                posed = self.forward_kinematics(dq)
                dpos = (posed[:3, 3] - current[:3, 3]) / np.deg2rad(eps)
                drot = (
                    Rotation.from_matrix(posed[:3, :3]) * Rotation.from_matrix(current[:3, :3]).inv()
                ).as_rotvec() / np.deg2rad(eps)
                jac[:3, i] = position_weight * dpos
                jac[3:, i] = orientation_weight * drot
            damping = 0.05
            step = jac.T @ np.linalg.solve(jac @ jac.T + damping * np.eye(6), err)
            q = q + np.rad2deg(step)
            q = self.clip_joints(q)
            if np.linalg.norm(pos_err) < 1e-4 and np.linalg.norm(rot_err) < 1e-3:
                break
        result = np.array(current_joint_pos, dtype=float)
        result[: len(self.joint_names)] = q
        return result

    def clip_joints(self, joint_pos_deg: np.ndarray) -> np.ndarray:
        clipped = np.array(joint_pos_deg, dtype=float)
        for i, name in enumerate(self.joint_names):
            lo, hi = JOINT_LIMITS_DEG[name]
            clipped[i] = float(np.clip(clipped[i], lo, hi))
        return clipped


class So101Kinematics:
    def __init__(self, urdf_path: str | None = None, prefer_placo: bool = True) -> None:
        self.urdf_path = urdf_path or default_urdf_path()
        self.joint_names = list(ARM_JOINTS)
        self._backend = UrdfChainKinematics(self.urdf_path)
        self.backend_name = "urdf_dls"
        if prefer_placo:
            try:
                from lerobot.model.kinematics import RobotKinematics

                self._backend = RobotKinematics(
                    urdf_path=self.urdf_path,
                    target_frame_name="gripper_frame_link",
                    joint_names=self.joint_names,
                )
                self.backend_name = "placo"
            except Exception as exc:
                print(f"Placo IK unavailable ({exc}); using URDF DLS fallback.")

    def forward_kinematics(self, joint_pos_deg: np.ndarray) -> np.ndarray:
        return self._backend.forward_kinematics(joint_pos_deg)

    def inverse_kinematics(self, current_joint_pos: np.ndarray, desired_ee_pose: np.ndarray) -> np.ndarray:
        solved = self._backend.inverse_kinematics(
            current_joint_pos=current_joint_pos,
            desired_ee_pose=desired_ee_pose,
            position_weight=1.0,
            orientation_weight=0.05,
        )
        solved = np.array(solved, dtype=float)
        for i, name in enumerate(self.joint_names):
            lo, hi = JOINT_LIMITS_DEG[name]
            solved[i] = float(np.clip(solved[i], lo, hi))
        return solved


def degrees_to_action(joint_deg: float, name: str, use_degrees: bool) -> float:
    if use_degrees and name != "gripper":
        return float(joint_deg)
    lo, hi = JOINT_LIMITS_DEG[name]
    ratio = 0.0 if hi == lo else (joint_deg - lo) / (hi - lo)
    if name == "gripper":
        return float(np.clip(ratio * 100.0, 0.0, 100.0))
    return float(np.clip(ratio * 200.0 - 100.0, -100.0, 100.0))


def action_to_degrees(value: float, name: str, use_degrees: bool) -> float:
    if use_degrees and name != "gripper":
        return float(value)
    lo, hi = JOINT_LIMITS_DEG[name]
    if name == "gripper":
        return float(lo + (np.clip(value, 0.0, 100.0) / 100.0) * (hi - lo))
    return float(lo + ((np.clip(value, -100.0, 100.0) + 100.0) / 200.0) * (hi - lo))
