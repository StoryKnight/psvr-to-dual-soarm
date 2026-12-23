"""Bimanual clutch, IK, gripper mapping, and joint safety."""

from __future__ import annotations

import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import ARM_JOINTS, So101Kinematics, action_to_degrees, degrees_to_action
from .mapping import ArmClutch


SIDES = ("left", "right")
ALL_JOINTS = ARM_JOINTS + ["gripper"]


def action_keys(arms: str = "both", bimanual_keys: bool | None = None) -> list[str]:
    sides = SIDES if arms == "both" else (arms,)
    use_prefix = arms == "both" if bimanual_keys is None else bimanual_keys
    keys = []
    for side in sides:
        for joint in ALL_JOINTS:
            keys.append(f"{side}_{joint}.pos" if use_prefix else f"{joint}.pos")
    return keys


class BimanualPipeline:
    def __init__(
        self,
        urdf_path: str | None = None,
        scale: float = 0.5,
        grip_threshold: float = 0.5,
        ema_alpha: float = 0.35,
        max_deg_per_sec: float = 45.0,
        use_degrees: bool = True,
        arms: str = "both",
        bimanual_keys: bool | None = None,
        joint_signs: dict[str, float] | None = None,
        joint_offsets: dict[str, float] | None = None,
        home_deg: dict[str, float] | None = None,
        prefer_placo: bool = True,
    ) -> None:
        self.use_degrees = use_degrees
        self.arms = arms
        self.bimanual_keys = arms == "both" if bimanual_keys is None else bimanual_keys
        self.ema_alpha = ema_alpha
        self.max_deg_per_sec = max_deg_per_sec
        self.joint_signs = joint_signs or {}
        self.joint_offsets = joint_offsets or {}
        self.home_deg = home_deg or {joint: 0.0 for joint in ARM_JOINTS} | {"gripper": 100.0}
        self.sides = SIDES if arms == "both" else (arms,)
        self.kinematics = {side: So101Kinematics(urdf_path, prefer_placo=prefer_placo) for side in self.sides}
        self.clutch = {side: ArmClutch(scale=scale, grip_threshold=grip_threshold) for side in self.sides}
        self.joints_deg = {
            side: np.array([self.home_deg[joint] for joint in ALL_JOINTS], dtype=float) for side in self.sides
        }
        self._last_time = time.perf_counter()

    def current_action(self) -> dict[str, float]:
        action: dict[str, float] = {}
        for side in self.sides:
            for i, joint in enumerate(ALL_JOINTS):
                value = self.joints_deg[side][i]
                if joint == "gripper":
                    key = f"{side}_{joint}.pos" if self.bimanual_keys else f"{joint}.pos"
                    action[key] = float(np.clip(value, 0.0, 100.0))
                    continue
                signed = value * self.joint_signs.get(f"{side}_{joint}", 1.0)
                signed += self.joint_offsets.get(f"{side}_{joint}", 0.0)
                key = f"{side}_{joint}.pos" if self.bimanual_keys else f"{joint}.pos"
                action[key] = degrees_to_action(signed, joint, self.use_degrees)
        return action

    def step(self, packet: dict[str, Any] | None) -> dict[str, float]:
        now = time.perf_counter()
        dt = max(now - self._last_time, 1e-3)
        self._last_time = now
        if packet is None or packet.get("stale"):
            return self.current_action()

        for side in self.sides:
            hand = packet.get(side, {})
            arm_deg = self.joints_deg[side][:5]
            ee = self.kinematics[side].forward_kinematics(arm_deg)
            robot_pos = ee[:3, 3].copy()
            robot_rot = Rotation.from_matrix(ee[:3, :3])
            target_pos, target_rot, engaged = self.clutch[side].update(hand, robot_pos, robot_rot)
            if engaged and bool(hand.get("valid", False)):
                desired = np.eye(4)
                desired[:3, :3] = target_rot.as_matrix()
                desired[:3, 3] = target_pos
                solved = self.kinematics[side].inverse_kinematics(arm_deg, desired)
                proposed = self.joints_deg[side].copy()
                proposed[:5] = solved[:5]
                self.joints_deg[side] = self._filter(self.joints_deg[side], proposed, dt)
            trigger = float(hand.get("trigger", 0.0)) if hand.get("valid", False) else None
            if trigger is not None:
                # Trigger 0 opens, 1 closes. LeRobot gripper actions are 0-100.
                gripper = 100.0 * (1.0 - trigger)
                proposed = self.joints_deg[side].copy()
                proposed[5] = gripper
                self.joints_deg[side] = self._filter(self.joints_deg[side], proposed, dt)
        return self.current_action()

    def apply_feedback(self, feedback: dict[str, Any]) -> None:
        for side in self.sides:
            if self.clutch[side].engaged:
                continue
            for i, joint in enumerate(ALL_JOINTS):
                key = f"{side}_{joint}.pos" if self.bimanual_keys else f"{joint}.pos"
                if key in feedback:
                    if joint == "gripper":
                        self.joints_deg[side][i] = float(feedback[key])
                    else:
                        self.joints_deg[side][i] = action_to_degrees(float(feedback[key]), joint, self.use_degrees)

    def _filter(self, previous: np.ndarray, proposed: np.ndarray, dt: float) -> np.ndarray:
        blended = self.ema_alpha * proposed + (1.0 - self.ema_alpha) * previous
        max_delta = self.max_deg_per_sec * dt
        delta = np.clip(blended - previous, -max_delta, max_delta)
        return previous + delta
