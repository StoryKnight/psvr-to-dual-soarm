"""SteamVR to robot frame mapping and per-arm clutch logic."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation


# SteamVR: +X right, +Y up, -Z forward
# Robot:   +X forward, +Y left, +Z up
R_VR_TO_ROBOT = np.array(
    [
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=float,
)


def vr_pose_to_robot(pos: list[float] | np.ndarray, quat_wxyz: list[float] | np.ndarray) -> tuple[np.ndarray, Rotation]:
    pos_vr = np.asarray(pos, dtype=float)
    quat = np.asarray(quat_wxyz, dtype=float)
    rot_vr = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]])
    pos_robot = R_VR_TO_ROBOT @ pos_vr
    rot_robot = Rotation.from_matrix(R_VR_TO_ROBOT @ rot_vr.as_matrix() @ R_VR_TO_ROBOT.T)
    return pos_robot, rot_robot


def clamp_workspace(pos: np.ndarray, bounds: dict[str, list[float]]) -> np.ndarray:
    lower = np.asarray(bounds["min"], dtype=float)
    upper = np.asarray(bounds["max"], dtype=float)
    return np.minimum(np.maximum(pos, lower), upper)


@dataclass
class ArmClutch:
    scale: float = 0.5
    grip_threshold: float = 0.5
    workspace: dict[str, list[float]] = field(
        # Covers the SO-101 reach. The old x max of 0.45 m stopped about 3 cm short of full extension.
        default_factory=lambda: {"min": [0.02, -0.40, 0.02], "max": [0.50, 0.40, 0.52]}
    )
    engaged: bool = False
    vr_anchor_pos: np.ndarray | None = None
    vr_anchor_rot: Rotation | None = None
    robot_anchor_pos: np.ndarray | None = None
    robot_anchor_rot: Rotation | None = None
    target_pos: np.ndarray | None = None
    target_rot: Rotation | None = None

    def update(
        self,
        hand: dict,
        robot_pos: np.ndarray,
        robot_rot: Rotation,
    ) -> tuple[np.ndarray, Rotation, bool]:
        if self.target_pos is None:
            self.target_pos = robot_pos.copy()
            self.target_rot = robot_rot
        grip_value = float(hand.get("grip", 0.0))
        release_threshold = max(0.0, self.grip_threshold - 0.15)
        grip = grip_value >= (release_threshold if self.engaged else self.grip_threshold)
        valid = bool(hand.get("valid", False))
        if not valid or not grip:
            self.engaged = False
            return self.target_pos, self.target_rot, False

        vr_pos, vr_rot = vr_pose_to_robot(hand["pos"], hand["quat_wxyz"])
        if not self.engaged:
            self.engaged = True
            self.vr_anchor_pos = vr_pos
            self.vr_anchor_rot = vr_rot
            self.robot_anchor_pos = robot_pos.copy()
            self.robot_anchor_rot = robot_rot
            self.target_pos = robot_pos.copy()
            self.target_rot = robot_rot
            return self.target_pos, self.target_rot, True

        assert self.vr_anchor_pos is not None
        assert self.vr_anchor_rot is not None
        assert self.robot_anchor_pos is not None
        assert self.robot_anchor_rot is not None
        delta = self.scale * (vr_pos - self.vr_anchor_pos)
        target_pos = clamp_workspace(self.robot_anchor_pos + delta, self.workspace)
        target_rot = (vr_rot * self.vr_anchor_rot.inv()) * self.robot_anchor_rot
        self.target_pos = target_pos
        self.target_rot = target_rot
        return target_pos, target_rot, True
