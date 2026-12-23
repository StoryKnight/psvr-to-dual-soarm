"""World-locked SteamVR overlay for robot camera streams.

Pose publishing stays independent of this module. The overlay is enabled only
when the publisher is started with --camera.
"""

from __future__ import annotations

import io
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

import openvr
from PIL import Image, ImageDraw, ImageFont


def _identity_transform(x: float, y: float, z: float) -> openvr.HmdMatrix34_t:
    transform = openvr.HmdMatrix34_t()
    transform.m[0][0] = 1.0
    transform.m[0][1] = 0.0
    transform.m[0][2] = 0.0
    transform.m[0][3] = x
    transform.m[1][0] = 0.0
    transform.m[1][1] = 1.0
    transform.m[1][2] = 0.0
    transform.m[1][3] = y
    transform.m[2][0] = 0.0
    transform.m[2][1] = 0.0
    transform.m[2][2] = 1.0
    transform.m[2][3] = z
    return transform


def _test_pattern(label: str, width: int = 640, height: int = 360) -> Image.Image:
    image = Image.new("RGB", (width, height), (18, 22, 28))
    draw = ImageDraw.Draw(image)
    draw.rectangle((12, 12, width - 12, height - 12), outline=(80, 180, 255), width=3)
    draw.text((28, 28), f"PSVR2 camera overlay\n{label}", fill=(230, 230, 230), font=ImageFont.load_default())
    stamp = time.strftime("%H:%M:%S")
    draw.text((28, height - 40), stamp, fill=(180, 220, 180), font=ImageFont.load_default())
    return image


class MjpegClient:
    def __init__(self, url: str) -> None:
        self.url = url
        self._latest: Image.Image | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def latest(self) -> Image.Image | None:
        with self._lock:
            return None if self._latest is None else self._latest.copy()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=2.0) as response:
                    buffer = b""
                    while not self._stop.is_set():
                        chunk = response.read(4096)
                        if not chunk:
                            break
                        buffer += chunk
                        start = buffer.find(b"\xff\xd8")
                        end = buffer.find(b"\xff\xd9")
                        if start != -1 and end != -1 and end > start:
                            jpeg = buffer[start : end + 2]
                            buffer = buffer[end + 2 :]
                            image = Image.open(io.BytesIO(jpeg)).convert("RGB")
                            with self._lock:
                                self._latest = image
            except Exception:
                time.sleep(0.25)


class CameraOverlay:
    def __init__(self, sources: list[str]) -> None:
        self.sources = sources
        self._overlay = None
        self._handles: list[int] = []
        self._clients: list[MjpegClient | None] = []
        self._tmpdir = Path(tempfile.mkdtemp(prefix="psvr2_overlay_"))
        self._last_update = 0.0

    def start(self) -> None:
        self._overlay = openvr.VROverlay()
        for index, source in enumerate(self.sources):
            handle = self._overlay.createOverlay(f"psvr2.camera.{index}", f"PSVR2 Camera {index + 1}")
            self._overlay.setOverlayWidthInMeters(handle, 0.55)
            x = -0.35 + (0.7 * index)
            transform = _identity_transform(x, 1.35, -1.2)
            self._overlay.setOverlayTransformAbsolute(handle, openvr.TrackingUniverseStanding, transform)
            self._overlay.showOverlay(handle)
            self._handles.append(handle)
            if source == "test":
                self._clients.append(None)
            else:
                client = MjpegClient(source)
                client.start()
                self._clients.append(client)

    def update(self) -> None:
        if self._overlay is None:
            return
        now = time.perf_counter()
        if now - self._last_update < 0.05:
            return
        self._last_update = now
        for index, handle in enumerate(self._handles):
            client = self._clients[index]
            if client is None:
                image = _test_pattern(self.sources[index])
            else:
                image = client.latest() or _test_pattern(f"waiting for {self.sources[index]}")
            path = self._tmpdir / f"cam_{index}.png"
            image.save(path)
            self._overlay.setOverlayFromFile(handle, str(path))

    def close(self) -> None:
        for client in self._clients:
            if client is not None:
                client.stop()
        if self._overlay is not None:
            for handle in self._handles:
                try:
                    self._overlay.destroyOverlay(handle)
                except Exception:
                    pass
        self._handles.clear()
        self._clients.clear()
