"""Stream robot or test-pattern cameras as MJPEG for the PSVR2 headset overlay.

This process is separate from pose UDP. Start it on the Linux arm host, then
launch the Windows publisher with --camera http://<linux-ip>:5566/cam/top
"""

from __future__ import annotations

import argparse
import io
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw, ImageFont


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MJPEG camera streamer for PSVR2 overlay")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5566)
    parser.add_argument("--camera", action="append", default=[], help="OpenCV camera index or path")
    parser.add_argument("--name", action="append", default=[], help="Stream name for each camera")
    parser.add_argument("--test-pattern", action="store_true", help="Serve generated frames instead of hardware cameras")
    parser.add_argument("--fps", type=int, default=20)
    return parser.parse_args()


class FrameSource:
    def __init__(self, cameras: list[str], names: list[str], test_pattern: bool, fps: int) -> None:
        self.fps = max(fps, 1)
        self.test_pattern = test_pattern or not cameras
        self.names = names or [f"cam{i}" for i in range(max(len(cameras), 1))]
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
    names = args.name or (["test"] if args.test_pattern or not args.camera else [f"cam{i}" for i in range(len(args.camera))])
    source = FrameSource(args.camera, names, args.test_pattern, args.fps)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(source))
    print(f"MJPEG stream on http://{args.host}:{args.port}/cam/{source.names[0]}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStreamer stopped")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
