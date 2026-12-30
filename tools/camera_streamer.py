"""Stream robot cameras as MJPEG for the Windows Desktop+ viewer.

This process is separate from pose UDP. Start it on the Linux arm host, then
open the Windows viewer and capture those windows in Desktop+.
"""

from __future__ import annotations

import argparse
import io
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw, ImageFont

DEFAULT_VIEWS = ("overhead", "left_wrist", "right_wrist")
REOPEN_AFTER_S = 2.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MJPEG camera streamer for PSVR2 Desktop+ viewer")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5566)
    parser.add_argument("--camera", action="append", default=[], help="OpenCV camera index or path")
    parser.add_argument("--name", action="append", default=[], help="Stream name for each camera")
    parser.add_argument("--overhead", help="Overhead camera index or path")
    parser.add_argument("--left-wrist", help="Left wrist camera index or path")
    parser.add_argument("--right-wrist", help="Right wrist camera index or path")
    parser.add_argument("--test-pattern", action="store_true", help="Serve generated frames instead of hardware cameras")
    parser.add_argument("--list", action="store_true", help="List OpenCV camera indices and exit")
    parser.add_argument("--fps", type=int, default=10, help="Capture and stream rate. Lower values use less USB bandwidth.")
    parser.add_argument("--width", type=int, default=320, help="Capture width. The viewer windows stay the same size.")
    parser.add_argument("--height", type=int, default=240, help="Capture height. The viewer windows stay the same size.")
    return parser.parse_args()


def camera_backend() -> int:
    import cv2

    return cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY


def open_capture(source: int | str):
    import cv2

    capture = cv2.VideoCapture(source, camera_backend())
    if not capture.isOpened():
        capture.release()
        capture = cv2.VideoCapture(source)
    return capture


def list_cameras(max_index: int = 10) -> list[int]:
    found = []
    for index in range(max_index):
        capture = open_capture(index)
        if capture.isOpened():
            found.append(index)
        capture.release()
    return found


def resolve_sources(args: argparse.Namespace) -> tuple[list[str], list[str], bool]:
    named = [
        ("overhead", args.overhead),
        ("left_wrist", args.left_wrist),
        ("right_wrist", args.right_wrist),
    ]
    selected = [(name, source) for name, source in named if source is not None]
    if selected:
        return [source for _, source in selected], [name for name, _ in selected], False
    if args.test_pattern or not args.camera:
        names = args.name or list(DEFAULT_VIEWS)
        return [], names, True
    names = args.name or [f"cam{i}" for i in range(len(args.camera))]
    if len(names) != len(args.camera):
        raise ValueError("Each --camera needs a matching --name, or omit --name to use cam0, cam1, ...")
    return list(args.camera), names, False


def placeholder_jpeg(label: str, width: int = 640, height: int = 360) -> bytes:
    image = Image.new("RGB", (width, height), (16, 20, 24))
    draw = ImageDraw.Draw(image)
    draw.rectangle((12, 12, width - 12, height - 12), outline=(80, 180, 255), width=3)
    draw.text((24, 24), f"{label}\nwaiting for camera", fill=(230, 230, 230), font=ImageFont.load_default())
    buffer = io.BytesIO()
    image.save(buffer, format="JPEG", quality=70)
    return buffer.getvalue()


def fourcc_name(capture) -> str:
    import cv2

    fourcc = int(capture.get(cv2.CAP_PROP_FOURCC)) & 0xFFFFFFFF
    return fourcc.to_bytes(4, "little").decode("ascii", "replace")


def configure_capture(capture, width: int, height: int, fps: int) -> None:
    import cv2

    # MJPG keeps the camera from sending uncompressed frames over USB.
    # Set it again after the frame size, because some cameras reset the format then.
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    capture.set(cv2.CAP_PROP_FPS, fps)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if fourcc_name(capture) != "MJPG":
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        capture.set(cv2.CAP_PROP_FPS, fps)


def warmup_capture(capture, attempts: int = 12) -> bool:
    for _ in range(attempts):
        ok, frame = capture.read()
        if ok and frame is not None:
            return True
        time.sleep(0.05)
    return False


class FrameSource:
    def __init__(
        self,
        cameras: list[str],
        names: list[str],
        test_pattern: bool,
        fps: int,
        width: int = 640,
        height: int = 480,
    ) -> None:
        self.fps = max(fps, 1)
        self.width = width
        self.height = height
        self.test_pattern = test_pattern or not cameras
        self.names = names or list(DEFAULT_VIEWS)
        self.captures = []
        self.sources: list[int | str] = []
        self._latest: list[bytes | None] = [None] * len(self.names)
        self._locks = [threading.Lock() for _ in self.names]
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        if not self.test_pattern:
            import cv2

            for name, camera in zip(self.names, cameras, strict=True):
                source: int | str = int(camera) if str(camera).isdigit() else camera
                capture = open_capture(source)
                if not capture.isOpened():
                    raise RuntimeError(f"Unable to open camera {camera} for {name}")
                configure_capture(capture, self.width, self.height, self.fps)
                warmed = warmup_capture(capture)
                actual_w = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
                actual_h = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
                pixel_format = fourcc_name(capture)
                actual_fps = capture.get(cv2.CAP_PROP_FPS)
                warning = ""
                if pixel_format != "MJPG":
                    warning = " (not MJPG, this camera is using extra USB bandwidth)"
                elif actual_fps > self.fps + 1:
                    warning = f" (camera stayed above the requested {self.fps}fps)"
                print(
                    f"{name}: opened camera {camera} at {actual_w}x{actual_h} {pixel_format} {actual_fps:.0f}fps"
                    f"{'' if warmed else ' (no warmup frame yet)'}{warning}"
                )
                self.captures.append(capture)
                self.sources.append(source)
            for index in range(len(self.captures)):
                thread = threading.Thread(target=self._grab_loop, args=(index,), daemon=True)
                thread.start()
                self._threads.append(thread)

    def jpeg(self, name: str) -> bytes:
        if self.test_pattern:
            image = Image.new("RGB", (640, 360), (16, 20, 24))
            draw = ImageDraw.Draw(image)
            draw.rectangle((12, 12, 628, 348), outline=(80, 180, 255), width=3)
            draw.text((24, 24), f"{name}\n{time.strftime('%H:%M:%S')}", fill=(230, 230, 230), font=ImageFont.load_default())
            buffer = io.BytesIO()
            image.save(buffer, format="JPEG", quality=70)
            return buffer.getvalue()
        index = self.names.index(name)
        latest = self._latest[index]
        if latest is not None:
            return latest
        return placeholder_jpeg(name, self.width, self.height)

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=1.0)
        for capture in self.captures:
            capture.release()
        self.captures.clear()
        self._threads.clear()

    def _reopen(self, index: int) -> None:
        with self._locks[index]:
            self.captures[index].release()
            capture = open_capture(self.sources[index])
            if capture.isOpened():
                configure_capture(capture, self.width, self.height, self.fps)
            self.captures[index] = capture

    def _grab_loop(self, index: int) -> None:
        import cv2

        period = 1.0 / self.fps
        name = self.names[index]
        last_frame = time.monotonic()
        reported = False
        while not self._stop.is_set():
            started = time.perf_counter()
            with self._locks[index]:
                ok, frame = self.captures[index].read()
            if ok and frame is not None:
                last_frame = time.monotonic()
                if reported:
                    print(f"{name}: frames resumed", flush=True)
                    reported = False
                encoded_ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                if encoded_ok:
                    self._latest[index] = encoded.tobytes()
            elif time.monotonic() - last_frame > REOPEN_AFTER_S:
                if not reported:
                    print(f"{name}: no frames from camera {self.sources[index]}, reopening until it recovers", flush=True)
                    reported = True
                # Show the placeholder instead of a frozen image that looks live.
                self._latest[index] = None
                self._reopen(index)
                last_frame = time.monotonic()
            sleep_s = period - (time.perf_counter() - started)
            if sleep_s > 0:
                time.sleep(sleep_s)


def make_handler(source: FrameSource):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in ("/", "/cams"):
                body = "\n".join(f"/cam/{name}" for name in source.names).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/plain")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if not path.startswith("/cam/"):
                self.send_error(404)
                return
            name = path.split("/cam/", 1)[1]
            if name not in source.names:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            period = 1.0 / source.fps
            try:
                while True:
                    jpeg = source.jpeg(name)
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n")
                    time.sleep(period)
            except (BrokenPipeError, ConnectionResetError):
                return

        def log_message(self, format: str, *args) -> None:  # noqa: A003
            return

    return Handler


def main() -> int:
    args = parse_args()
    if args.list:
        cameras = list_cameras()
        if not cameras:
            print("No OpenCV cameras found")
            return 1
        for index in cameras:
            print(index)
        return 0
    cameras, names, test_pattern = resolve_sources(args)
    source = FrameSource(
        cameras,
        names,
        test_pattern or args.test_pattern,
        args.fps,
        width=args.width,
        height=args.height,
    )
    server = ThreadingHTTPServer((args.host, args.port), make_handler(source))
    print(f"MJPEG streams on http://{args.host}:{args.port}/cams")
    for name in source.names:
        print(f"  http://{args.host}:{args.port}/cam/{name}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStreamer stopped")
    finally:
        server.server_close()
        source.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
