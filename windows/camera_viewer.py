"""Windows camera viewer for Desktop+ headset capture.

Each view is a separate desktop window with a stable title. Desktop+ should
capture those windows with Graphics Capture. Pose UDP stays independent.
"""

from __future__ import annotations

import argparse
import io
import threading
import time
import tkinter as tk
import urllib.request
from typing import Any

from PIL import Image, ImageDraw, ImageFont, ImageTk

VIEW_TITLES = {
    "overhead": "PSVR2 Overhead",
    "left_wrist": "PSVR2 Left Wrist",
    "right_wrist": "PSVR2 Right Wrist",
}
DEFAULT_VIEWS = tuple(VIEW_TITLES)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="PSVR2 Desktop+ camera viewer")
    parser.add_argument("--base-url", required=True, help="Linux MJPEG base URL, e.g. http://<LINUX_IP>:5566")
    parser.add_argument("--view", action="append", choices=DEFAULT_VIEWS, default=[], help="View to open. Repeat for more.")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    return parser.parse_args()


def stream_url(base_url: str, view: str) -> str:
    return f"{base_url.rstrip('/')}/cam/{view}"


def waiting_frame(label: str, width: int, height: int) -> Image.Image:
    image = Image.new("RGB", (width, height), (18, 22, 28))
    draw = ImageDraw.Draw(image)
    draw.rectangle((12, 12, width - 12, height - 12), outline=(80, 180, 255), width=3)
    draw.text((28, 28), f"{label}\nwaiting for stream", fill=(230, 230, 230), font=ImageFont.load_default())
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


class CameraWindow:
    def __init__(self, master: tk.Tk, view: str, url: str, width: int, height: int, x: int, y: int) -> None:
        self.view = view
        self.title = VIEW_TITLES[view]
        self.width = width
        self.height = height
        self.client = MjpegClient(url)
        self.window = tk.Toplevel(master)
        self.window.title(self.title)
        self.window.geometry(f"{width}x{height}+{x}+{y}")
        self.window.configure(bg="#12161c")
        self.label = tk.Label(self.window, bg="#12161c", bd=0)
        self.label.pack(fill=tk.BOTH, expand=True)
        self._photo: Any = None
        self.client.start()

    def refresh(self) -> None:
        image = self.client.latest() or waiting_frame(self.title, self.width, self.height)
        if image.size != (self.width, self.height):
            image = image.resize((self.width, self.height))
        self._photo = ImageTk.PhotoImage(image)
        self.label.configure(image=self._photo)

    def close(self) -> None:
        self.client.stop()
        self.window.destroy()


def main() -> int:
    args = parse_args()
    views = args.view or list(DEFAULT_VIEWS)
    root = tk.Tk()
    root.withdraw()
    windows = []
    for index, view in enumerate(views):
        windows.append(
            CameraWindow(
                root,
                view,
                stream_url(args.base_url, view),
                args.width,
                args.height,
                40 + (index * 40),
                40 + (index * 40),
            )
        )
        print(f"{VIEW_TITLES[view]} <- {stream_url(args.base_url, view)}")
    print("Capture these window titles in Desktop+ with Graphics Capture.")

    def tick() -> None:
        for window in windows:
            window.refresh()
        root.after(50, tick)

    def on_close() -> None:
        for window in windows:
            window.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    for window in windows:
        window.window.protocol("WM_DELETE_WINDOW", on_close)
    tick()
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
