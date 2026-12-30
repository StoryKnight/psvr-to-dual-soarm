"""Drive the bimanual pipeline from live UDP packets without commanding arms."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

PLUGIN_ROOT = Path(__file__).resolve().parents[1] / "lerobot_teleoperator_psvr2"
if str(PLUGIN_ROOT) not in sys.path:
    sys.path.insert(0, str(PLUGIN_ROOT))

from lerobot_teleoperator_psvr2.pipeline import BimanualPipeline
from lerobot_teleoperator_psvr2.receiver import PoseReceiver


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="PSVR2 teleop dry-run")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--arms", choices=("left", "right", "both"), default="both")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--prefer-placo", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--print-hz", type=float, default=5.0)
    return parser.parse_args()


def format_hand(label: str, hand: dict, clutch) -> str:
    x, y, z = (float(v) for v in hand.get("pos", (0.0, 0.0, 0.0)))
    state = "off" if clutch is None else "HELD" if clutch.engaged else "open"
    return (
        f"{label} valid={hand.get('valid')} pos=({x:+.2f},{y:+.2f},{z:+.2f}) "
        f"grip={float(hand.get('grip', 0.0)):.2f} trig={float(hand.get('trigger', 0.0)):.2f} clutch={state}"
    )


def main() -> int:
    args = parse_args()
    print("Arm joints change only while L1/R1 is held (clutch=HELD). L2/R2 opens the gripper; released is closed.")
    receiver = PoseReceiver(port=args.port)
    pipeline = BimanualPipeline(arms=args.arms, prefer_placo=args.prefer_placo)
    receiver.start()
    print(f"Dry-run listening on UDP {args.port}; IK backend={pipeline.kinematics[pipeline.sides[0]].backend_name}")
    start = time.perf_counter()
    next_print = start
    print_period = 1.0 / max(args.print_hz, 0.1)
    try:
        while True:
            packet = receiver.latest()
            action = pipeline.step(packet)
            now = time.perf_counter()
            if now >= next_print:
                stale = None if packet is None else packet.get("stale")
                left = {} if packet is None else packet.get("left", {})
                right = {} if packet is None else packet.get("right", {})
                seq = None if packet is None else packet.get("seq")
                age_s = None if packet is None else packet.get("age_s")
                preview = " ".join(f"{k}={v:.1f}" for k, v in action.items())
                age_txt = "none" if age_s is None else f"{float(age_s):.3f}s"
                print(
                    f"seq={seq} age={age_txt} stale={stale} "
                    f"{format_hand('L', left, pipeline.clutch.get('left'))} "
                    f"{format_hand('R', right, pipeline.clutch.get('right'))} "
                    f"{preview}",
                    flush=True,
                )
                next_print = now + print_period
            if args.duration > 0 and (now - start) >= args.duration:
                break
            time.sleep(1 / 60)
    except KeyboardInterrupt:
        print("\nDry-run stopped")
    finally:
        receiver.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
