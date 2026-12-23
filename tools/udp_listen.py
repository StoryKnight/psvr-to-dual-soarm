"""Listen for PSVR2 UDP pose packets and report rate, sequence gaps, and watchdog state."""

from __future__ import annotations

import argparse
import json
import socket
import time


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="PSVR2 UDP pose listener")
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--watchdog-s", type=float, default=0.25)
    parser.add_argument("--duration", type=float, default=0.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.bind, args.port))
    sock.settimeout(0.05)
    print(f"Listening on {args.bind}:{args.port}")
    last_seq = None
    last_rx = None
    count = 0
    gaps = 0
    start = time.perf_counter()
    try:
        while True:
            now = time.perf_counter()
            try:
                payload, addr = sock.recvfrom(65535)
            except socket.timeout:
                if last_rx is not None and (time.time() - last_rx) > args.watchdog_s:
                    print(f"watchdog: no packet for {time.time() - last_rx:.3f}s")
                    last_rx = None
                if args.duration > 0 and (now - start) >= args.duration:
                    break
                continue
            packet = json.loads(payload.decode("utf-8"))
            seq = int(packet["seq"])
            if last_seq is not None and seq > last_seq + 1:
                gaps += seq - last_seq - 1
            last_seq = seq
            last_rx = time.time()
            count += 1
            left = packet["left"]
            right = packet["right"]
            print(
                f"from={addr[0]} seq={seq} "
                f"L valid={left['valid']} grip={left['grip']:.2f} trig={left['trigger']:.2f} | "
                f"R valid={right['valid']} grip={right['grip']:.2f} trig={right['trigger']:.2f}"
            )
            if args.duration > 0 and (time.perf_counter() - start) >= args.duration:
                break
    except KeyboardInterrupt:
        print("\nListener stopped")
    finally:
        sock.close()
    elapsed = max(time.perf_counter() - start, 1e-6)
    print(f"received={count} gaps={gaps} rate={count / elapsed:.1f} Hz")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
