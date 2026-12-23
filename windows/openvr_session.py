"""OpenVR session for PSVR2 pose and SteamVR Input sampling."""

from __future__ import annotations

import ctypes
import math
from pathlib import Path
from typing import Any

import openvr

from protocol import empty_hand


ACTIONS_DIR = Path(__file__).resolve().parent / "actions"
ACTION_MANIFEST = ACTIONS_DIR / "actions.json"


def matrix_to_quat_wxyz(m) -> list[float]:
    r00, r01, r02 = float(m[0][0]), float(m[0][1]), float(m[0][2])
    r10, r11, r12 = float(m[1][0]), float(m[1][1]), float(m[1][2])
    r20, r21, r22 = float(m[2][0]), float(m[2][1]), float(m[2][2])
    trace = r00 + r11 + r22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r21 - r12) / s
        y = (r02 - r20) / s
        z = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        w = (r21 - r12) / s
        x = 0.25 * s
        y = (r01 + r10) / s
        z = (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        w = (r02 - r20) / s
        x = (r01 + r10) / s
        y = 0.25 * s
        z = (r12 + r21) / s
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        w = (r10 - r01) / s
        x = (r02 + r20) / s
        y = (r12 + r21) / s
        z = 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    return [w / norm, x / norm, y / norm, z / norm]


class OpenVRSession:
    def __init__(self) -> None:
        self.vr = None
        self.vr_input = None
        self.app_type = None
        self._action_set = None
        self._handles: dict[str, int] = {}
        self.input_ready = False

    def connect(self) -> None:
        last_error: Exception | None = None
        for app_type in (openvr.VRApplication_Background, openvr.VRApplication_Overlay):
            try:
                self.vr = openvr.init(app_type)
                self.app_type = app_type
                self._init_input()
                if self.input_ready or app_type == openvr.VRApplication_Overlay:
                    return
                print("SteamVR Input did not activate as a background app; retrying as overlay.")
                self.close()
            except Exception as exc:  # noqa: BLE001 - OpenVR raises typed init errors
                last_error = exc
                self.close()
        if self.vr is None:
            raise RuntimeError(
                "OpenVR init failed. Start SteamVR with the PSVR2 headset powered on, then retry."
            ) from last_error

    def close(self) -> None:
        if self.vr is not None:
            openvr.shutdown()
            self.vr = None
            self.vr_input = None

    def _init_input(self) -> None:
        try:
            self.vr_input = openvr.VRInput()
            self.vr_input.setActionManifestPath(str(ACTION_MANIFEST))
            self._action_set = self.vr_input.getActionSetHandle("/actions/teleop")
            for name in (
                "left_trigger",
                "right_trigger",
                "left_grip",
                "right_grip",
                "left_menu",
                "right_menu",
            ):
                self._handles[name] = self.vr_input.getActionHandle(f"/actions/teleop/in/{name}")
            self.input_ready = True
        except Exception as exc:  # noqa: BLE001
            self.input_ready = False
            print(f"SteamVR Input unavailable ({exc}); poses will still stream, buttons stay at rest.")

    def _update_actions(self) -> None:
        if not self.input_ready or self.vr_input is None or self._action_set is None:
            return
        active = openvr.VRActiveActionSet_t()
        active.ulActionSet = self._action_set
        active.ulRestrictedToDevice = openvr.k_ulInvalidInputValueHandle
        active.ulSecondaryActionSet = 0
        active.nPriority = 0
        sets = (openvr.VRActiveActionSet_t * 1)(active)
        self.vr_input.updateActionState(sets)

    def _analog(self, name: str) -> float:
        if not self.input_ready or self.vr_input is None:
            return 0.0
        data = self.vr_input.getAnalogActionData(self._handles[name], openvr.k_ulInvalidInputValueHandle)
        if not data.bActive:
            return 0.0
        return max(0.0, min(1.0, float(data.x)))

    def _digital(self, name: str) -> bool:
        if not self.input_ready or self.vr_input is None:
            return False
        data = self.vr_input.getDigitalActionData(self._handles[name], openvr.k_ulInvalidInputValueHandle)
        return bool(data.bActive and data.bState)

    def poll_events(self) -> bool:
        """Return False if SteamVR asked the app to quit."""
        if self.vr is None:
            return False
        event = openvr.VREvent_t()
        while self.vr.pollNextEvent(event):
            if event.eventType == openvr.VREvent_Quit:
                self.vr.acknowledgeQuit_Exiting()
                return False
        return True

    def _hand_side(self, index: int) -> str | None:
        role = self.vr.getControllerRoleForTrackedDeviceIndex(index)
        if role == openvr.TrackedControllerRole_LeftHand:
            return "left"
        if role == openvr.TrackedControllerRole_RightHand:
            return "right"
        labels = []
        for prop in (openvr.Prop_SerialNumber_String, openvr.Prop_ModelNumber_String):
            try:
                labels.append(self.vr.getStringTrackedDeviceProperty(index, prop).lower())
            except Exception:
                continue
        joined = " ".join(labels)
        if "left" in joined:
            return "left"
        if "right" in joined:
            return "right"
        return None

    def sample(self) -> dict[str, dict[str, Any]]:
        if self.vr is None:
            raise RuntimeError("OpenVR session is not connected")
        self._update_actions()
        poses = self.vr.getDeviceToAbsoluteTrackingPose(
            openvr.TrackingUniverseStanding, 0, openvr.k_unMaxTrackedDeviceCount
        )
        hands = {"left": empty_hand(), "right": empty_hand()}
        for index in range(openvr.k_unMaxTrackedDeviceCount):
            if self.vr.getTrackedDeviceClass(index) != openvr.TrackedDeviceClass_Controller:
                continue
            side = self._hand_side(index)
            if side is None:
                continue
            pose = poses[index]
            hand = empty_hand()
            hand["valid"] = bool(pose.bPoseIsValid and self.vr.isTrackedDeviceConnected(index))
            if hand["valid"]:
                matrix = pose.mDeviceToAbsoluteTracking
                hand["pos"] = [float(matrix[0][3]), float(matrix[1][3]), float(matrix[2][3])]
                hand["quat_wxyz"] = matrix_to_quat_wxyz(matrix)
            hand["trigger"] = self._analog(f"{side}_trigger")
            hand["grip"] = self._analog(f"{side}_grip")
            hand["menu"] = self._digital(f"{side}_menu")
            hands[side] = hand
        return hands
