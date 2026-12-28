"""Publish PSVR2 Sense poses and inputs from Windows 11 SteamVR."""

from __future__ import annotations

import argparse
import socket
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from camera_overlay import CameraOverlay
from openvr_session import OpenVRSession
from protocol import encode_packet, make_packet


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="PSVR2 SteamVR pose publisher")
    parser.add_argument("--target-ip", default="127.0.0.1", help="Linux arm-host IP for UDP pose packets")
    parser.add_argument("--port", type=int, default=5555, help="UDP port for pose packets")
    parser.add_argument("--rate-hz", type=float, default=60.0, help="Publish rate")
    parser.add_argument("--dry-run", action="store_true", help="Print packets instead of sending UDP")
    parser.add_argument(
        "--camera",
        action="append",
        default=[],
        help="Camera overlay source. Repeat for multiple views. Use 'test' or an MJPEG URL.",
    )
    parser.add_argument("--duration", type=float, default=0.0, help="Optional run time in seconds")
    return parser.parse_args()


def format_hand(name: str, hand: dict) -> str:
    pos = hand["pos"]
    return (
        f"{name}: valid={hand['valid']} "
        f"pos=({pos[0]:+.3f},{pos[1]:+.3f},{pos[2]:+.3f}) "
        f"trig={hand['trigger']:.2f} grip={hand['grip']:.2f} menu={int(hand['menu'])}"
    )


def main() -> int:
    args = parse_args()
    session = OpenVRSession()
    overlay = None
    sock = None
    try:
        session.connect()
        print(
            f"OpenVR connected as {'overlay' if session.app_type == 2 else 'background'}; "
            f"SteamVR Input={'on' if session.input_ready else 'off'}"
        )
        initial = session.sample()
        if not initial["left"]["valid"] or not initial["right"]["valid"]:
            print(
                "Sense controllers are not both tracked. Press the PS button on each "
                "controller and keep them in the headset cameras."
            )
        if args.camera:
            overlay = CameraOverlay(args.camera)
            overlay.start()
            print(f"Camera overlay enabled: {args.camera}")
        if args.dry_run:
            print("Dry run: printing only. Nothing is sent to the arm host.")
        else:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            print(f"Sending poses to {args.target_ip}:{args.port}")
        period = 1.0 / max(args.rate_hz, 1.0)
        seq = 0
        start = time.perf_counter()
        next_tick = start
        while True:
            if not session.poll_events():
                print("SteamVR requested quit")
                break
            hands = session.sample()
            packet = make_packet(seq, hands["left"], hands["right"])
            if args.dry_run:
                print(f"seq={seq} {format_hand('L', hands['left'])} | {format_hand('R', hands['right'])}")
            elif sock is not None:
                sock.sendto(encode_packet(packet), (args.target_ip, args.port))
            if overlay is not None:
                overlay.update()
            seq += 1
            if args.duration > 0 and (time.perf_counter() - start) >= args.duration:
                break
            next_tick += period
            sleep_s = next_tick - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.perf_counter()
    except KeyboardInterrupt:
        print("\nPublisher stopped")
    finally:
        if overlay is not None:
            overlay.close()
        if sock is not None:
            sock.close()
        session.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
