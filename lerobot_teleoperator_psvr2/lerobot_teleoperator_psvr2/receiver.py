"""Latest-frame-wins UDP receiver for PSVR2 pose packets."""

from __future__ import annotations

import json
import socket
import threading
import time
from typing import Any


class PoseReceiver:
    def __init__(self, host: str = "0.0.0.0", port: int = 5555, watchdog_s: float = 0.25) -> None:
        self.host = host
        self.port = port
        self.watchdog_s = watchdog_s
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest: dict[str, Any] | None = None
        self._latest_mono = 0.0

    def start(self) -> None:
        if self._thread is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.settimeout(0.05)
        self._sock = sock
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._sock is not None:
            self._sock.close()
        self._thread = None
        self._sock = None

    def latest(self) -> dict[str, Any] | None:
        with self._lock:
            if self._latest is None:
                return None
            age = time.monotonic() - self._latest_mono
            packet = dict(self._latest)
        if age > self.watchdog_s:
            packet["stale"] = True
            packet["left"] = {**packet["left"], "valid": False}
            packet["right"] = {**packet["right"], "valid": False}
        else:
            packet["stale"] = False
        packet["age_s"] = age
        return packet

    def _run(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            newest = None
            while True:
                try:
                    payload, _addr = self._sock.recvfrom(65535)
                except socket.timeout:
                    break
                except OSError:
                    return
                try:
                    packet = json.loads(payload.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    continue
                if not isinstance(packet, dict) or "left" not in packet or "right" not in packet:
                    continue
                newest = packet
            if newest is not None:
                with self._lock:
                    self._latest = newest
                    self._latest_mono = time.monotonic()
