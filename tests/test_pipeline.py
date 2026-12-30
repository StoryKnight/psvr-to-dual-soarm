import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "windows"))
sys.path.insert(0, str(ROOT / "lerobot_teleoperator_psvr2"))

from protocol import decode_packet, encode_packet, make_packet
from lerobot_teleoperator_psvr2.kinematics import So101Kinematics
from lerobot_teleoperator_psvr2.mapping import vr_pose_to_robot
from lerobot_teleoperator_psvr2.pipeline import BimanualPipeline, action_keys
from lerobot_teleoperator_psvr2.receiver import PoseReceiver


def test_packet_roundtrip():
    packet = make_packet(
        7,
        {"valid": True, "pos": [0.1, 1.0, -0.2], "quat_wxyz": [1, 0, 0, 0], "trigger": 0.2, "grip": 0.8, "menu": False},
        {"valid": False, "pos": [0, 0, 0], "quat_wxyz": [1, 0, 0, 0], "trigger": 0.0, "grip": 0.0, "menu": False},
        ts=1.5,
    )
    decoded = decode_packet(encode_packet(packet))
    assert decoded["seq"] == 7
    assert decoded["left"]["grip"] == 0.8


def test_axis_remap_forward():
    # SteamVR -Z is robot +X
    pos, _rot = vr_pose_to_robot([0.0, 0.0, -0.2], [1.0, 0.0, 0.0, 0.0])
    assert np.allclose(pos, [0.2, 0.0, 0.0])


def test_fk_ik_roundtrip():
    kin = So101Kinematics(prefer_placo=False)
    q = np.array([10.0, -15.0, 20.0, -5.0, 8.0])
    pose = kin.forward_kinematics(q)
    solved = kin.inverse_kinematics(q, pose)
    pose2 = kin.forward_kinematics(solved[:5])
    assert np.linalg.norm(pose[:3, 3] - pose2[:3, 3]) < 0.01


def test_action_keys_match_bimanual_follower():
    keys = action_keys("both")
    assert keys[0] == "left_shoulder_pan.pos"
    assert "left_gripper.pos" in keys
    assert "right_wrist_roll.pos" in keys
    assert len(keys) == 12
    assert action_keys("left") == [
        "shoulder_pan.pos",
        "shoulder_lift.pos",
        "elbow_flex.pos",
        "wrist_flex.pos",
        "wrist_roll.pos",
        "gripper.pos",
    ]


def test_clutch_moves_when_grip_held():
    pipeline = BimanualPipeline(arms="both", prefer_placo=False, max_deg_per_sec=180.0, ema_alpha=1.0)
    rest = pipeline.current_action()
    packet = {
        "stale": False,
        "left": {
            "valid": True,
            "pos": [0.0, 1.0, -0.3],
            "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "trigger": 0.0,
            "grip": 1.0,
            "menu": False,
        },
        "right": {
            "valid": True,
            "pos": [0.2, 1.0, -0.3],
            "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "trigger": 1.0,
            "grip": 0.0,
            "menu": False,
        },
    }
    pipeline.step(packet)
    moved = {
        "stale": False,
        "left": {
            "valid": True,
            "pos": [0.0, 1.0, -0.4],
            "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "trigger": 0.0,
            "grip": 1.0,
            "menu": False,
        },
        "right": packet["right"],
    }
    action = pipeline.step(moved)
    assert action["left_shoulder_pan.pos"] != rest["left_shoulder_pan.pos"] or action["left_elbow_flex.pos"] != rest["left_elbow_flex.pos"]
    assert rest["right_gripper.pos"] == 0.0
    assert action["right_gripper.pos"] > rest["right_gripper.pos"]


def test_stalled_step_clamps_joint_delta():
    pipeline = BimanualPipeline(arms="left", prefer_placo=False, max_deg_per_sec=45.0, ema_alpha=1.0)
    packet = {
        "stale": False,
        "left": {
            "valid": True,
            "pos": [0.0, 1.0, -0.3],
            "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "trigger": 0.0,
            "grip": 1.0,
            "menu": False,
        },
        "right": {
            "valid": False,
            "pos": [0.0, 0.0, 0.0],
            "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "trigger": 0.0,
            "grip": 0.0,
            "menu": False,
        },
    }
    pipeline.step(packet)
    before = pipeline.current_action()
    time.sleep(0.2)
    packet["left"]["pos"] = [0.0, 1.0, -0.5]
    after = pipeline.step(packet)
    max_delta = 45.0 * 0.05 + 1e-6
    for key in ("shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos", "wrist_flex.pos", "wrist_roll.pos"):
        assert abs(after[key] - before[key]) <= max_delta


def test_continuous_stream_moves_arm():
    import socket

    receiver = PoseReceiver(port=5566)
    pipeline = BimanualPipeline(arms="left", prefer_placo=False)
    rest = pipeline.current_action()
    idle = {"valid": False, "pos": [0, 0, 0], "quat_wxyz": [1, 0, 0, 0], "trigger": 0.0, "grip": 0.0, "menu": False}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    seen = set()
    receiver.start()
    try:
        # No gap in the stream ever reaches the receiver's 50 ms socket timeout.
        for seq in range(60):
            left = {
                "valid": True,
                "pos": [0.0, 1.0, -0.3 - 0.002 * seq],
                "quat_wxyz": [1, 0, 0, 0],
                "trigger": 1.0,
                "grip": 1.0,
                "menu": False,
            }
            sock.sendto(encode_packet(make_packet(seq, left, idle)), ("127.0.0.1", 5566))
            time.sleep(1 / 60)
            packet = receiver.latest()
            if packet is not None and not packet["stale"]:
                seen.add(packet["seq"])
            action = pipeline.step(packet)
    finally:
        receiver.stop()
        sock.close()
    assert len(seen) > 50
    assert abs(action["shoulder_lift.pos"] - rest["shoulder_lift.pos"]) > 1.0
    assert action["gripper.pos"] > 20.0


def test_partial_trigger_opens_gripper_part_way():
    pipeline = BimanualPipeline(arms="left", prefer_placo=False)
    packet = {
        "stale": False,
        "left": {
            "valid": True,
            "pos": [0.0, 1.0, -0.3],
            "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "trigger": 0.25,
            "grip": 0.0,
            "menu": False,
        },
        "right": {"valid": False, "pos": [0, 0, 0], "quat_wxyz": [1, 0, 0, 0], "trigger": 0.0, "grip": 0.0, "menu": False},
    }
    action = pipeline.step(packet)
    assert action["gripper.pos"] == 25.0
    packet["left"]["trigger"] = 0.0
    assert pipeline.step(packet)["gripper.pos"] == 0.0


def test_feedback_seeds_joints_until_clutch():
    pipeline = BimanualPipeline(arms="left", prefer_placo=False)
    pipeline.apply_feedback({"shoulder_lift.pos": 20.0, "gripper.pos": 40.0})
    action = pipeline.current_action()
    assert action["shoulder_lift.pos"] == 20.0
    assert action["gripper.pos"] == 40.0


def test_workspace_allows_forward_reach():
    from lerobot_teleoperator_psvr2.mapping import ArmClutch

    clutch = ArmClutch()
    assert clutch.workspace["max"][0] >= 0.48


def test_watchdog_marks_stale():
    receiver = PoseReceiver(port=5565, watchdog_s=0.05)
    receiver.start()
    try:
        import socket

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        packet = make_packet(1, {"valid": True, "pos": [0, 1, 0], "quat_wxyz": [1, 0, 0, 0], "trigger": 0, "grip": 0, "menu": False}, {"valid": True, "pos": [0, 1, 0], "quat_wxyz": [1, 0, 0, 0], "trigger": 0, "grip": 0, "menu": False})
        sock.sendto(encode_packet(packet), ("127.0.0.1", 5565))
        sock.close()
        deadline = time.time() + 1.0
        latest = None
        while time.time() < deadline:
            latest = receiver.latest()
            if latest is not None:
                break
            time.sleep(0.01)
        assert latest is not None
        assert latest["stale"] is False
        time.sleep(0.08)
        stale = receiver.latest()
        assert stale is not None
        assert stale["stale"] is True
        assert stale["left"]["valid"] is False
    finally:
        receiver.stop()
