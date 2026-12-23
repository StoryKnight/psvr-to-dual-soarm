"""Shared pose-packet helpers for the Windows publisher."""

from __future__ import annotations

import json
import time
from typing import Any


EMPTY_HAND = {
    "valid": False,
    "pos": [0.0, 0.0, 0.0],
    "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
    "trigger": 0.0,
    "grip": 0.0,
    "menu": False,
}


def empty_hand() -> dict[str, Any]:
    return {
        "valid": False,
        "pos": [0.0, 0.0, 0.0],
        "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
        "trigger": 0.0,
        "grip": 0.0,
        "menu": False,
    }


def make_packet(seq: int, left: dict[str, Any], right: dict[str, Any], ts: float | None = None) -> dict[str, Any]:
    return {
        "ts": time.time() if ts is None else ts,
        "seq": seq,
        "left": left,
        "right": right,
    }


def encode_packet(packet: dict[str, Any]) -> bytes:
    return json.dumps(packet, separators=(",", ":")).encode("utf-8")


def decode_packet(payload: bytes) -> dict[str, Any]:
    packet = json.loads(payload.decode("utf-8"))
    if not isinstance(packet, dict):
        raise ValueError("packet must be a JSON object")
    for key in ("ts", "seq", "left", "right"):
        if key not in packet:
            raise ValueError(f"packet missing {key}")
    return packet
