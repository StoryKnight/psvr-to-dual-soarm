"""Stream robot cameras as MJPEG for the Windows Desktop+ viewer.

This process is separate from pose UDP. Start it on the Linux arm host, then
open the Windows viewer and capture those windows in Desktop+.
"""

from __future__ import annotations

import argparse
import io
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw, ImageFont

DEFAULT_VIEWS = ("overhead", "left_wrist", "right_wrist")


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
    parser.add_argument("--fps", type=int, default=20)
    return parser.parse_args()


def list_cameras(max_index: int = 10) -> list[int]:
    import cv2

    found = []
    for index in range(max_index):
        capture = cv2.VideoCapture(index)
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


class FrameSource:
    def __init__(self, cameras: list[str], names: list[str], test_pattern: bool, fps: int) -> None:
        self.fps = max(fps, 1)
        self.test_pattern = test_pattern or not cameras
        self.names = names or list(DEFAULT_VIEWS)
        self.captures = []
        if not self.test_pattern:
            import cv2

            for camera in cameras:
                source: int | str = int(camera) if camera.isdigit() else camera
                capture = cv2.VideoCapture(source)
                if not capture.isOpened():
                    raise RuntimeError(f"Unable to open camera {camera}")
                self.captures.append(capture)

    def jpeg(self, name: str) -> bytes:
        if self.test_pattern:
            image = Image.new("RGB", (640, 360), (16, 20, 24))
            draw = ImageDraw.Draw(image)
            draw.rectangle((12, 12, 628, 348), outline=(80, 180, 255), width=3)
            draw.text((24, 24), f"{name}\n{time.strftime('%H:%M:%S')}", fill=(230, 230, 230), font=ImageFont.load_default())
            buffer = io.BytesIO()
            image.save(buffer, format="JPEG", quality=70)
            return buffer.getvalue()
        import cv2

        index = self.names.index(name)
        ok, frame = self.captures[index].read()
        if not ok:
            raise RuntimeError(f"Camera {name} returned no frame")
        ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if not ok:
            raise RuntimeError(f"Failed to encode camera {name}")
        return encoded.tobytes()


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
    source = FrameSource(cameras, names, test_pattern or args.test_pattern, args.fps)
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
        for capture in source.captures:
            capture.release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
