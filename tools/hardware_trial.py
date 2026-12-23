"""Single-arm or dual-arm trial helper.

Without --live this consumes UDP packets and prints joint actions only.
With --live it shells out to lerobot-teleoperate / lerobot-record on the arm host.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-ARM101 PSVR2 trial helper")
    parser.add_argument("--arms", choices=("left", "right", "both"), default="left")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--live", action="store_true", help="Run lerobot-teleoperate against real arms")
    parser.add_argument("--record", action="store_true", help="Run lerobot-record instead of teleoperate")
    parser.add_argument("--left-port", default="/dev/ttyACM0")
    parser.add_argument("--right-port", default="/dev/ttyACM1")
    parser.add_argument("--fps", type=int, default=30)
    return parser.parse_args()


def dry_run(args: argparse.Namespace) -> int:
    script = Path(__file__).resolve().parent / "plugin_dry_run.py"
    return subprocess.call(
        [
            sys.executable,
            str(script),
            "--port",
            str(args.port),
            "--arms",
            args.arms,
            "--duration",
            str(args.duration),
        ]
    )


def live(args: argparse.Namespace) -> int:
    command = "lerobot-record" if args.record else "lerobot-teleoperate"
    cli = [
        command,
        "--teleop.type=psvr2_bimanual",
        f"--teleop.udp_port={args.port}",
        f"--teleop.arms={args.arms}",
        "--teleop.scale=0.5",
        "--teleop.max_deg_per_sec=45",
        f"--fps={args.fps}",
    ]
    if args.arms == "both":
        cli.extend(
            [
                "--robot.type=bi_so_follower",
                f"--robot.left_arm_config.port={args.left_port}",
                f"--robot.right_arm_config.port={args.right_port}",
            ]
        )
    else:
        port = args.left_port if args.arms == "left" else args.right_port
        cli.extend(["--robot.type=so101_follower", f"--robot.port={port}"])
    if args.record:
        cli.extend(
            [
                "--dataset.repo_id=local/psvr2_trial",
                "--dataset.root=./datasets/psvr2_trial",
                "--dataset.num_episodes=1",
                "--dataset.episode_time_s=15",
                "--dataset.single_task=PSVR2 teleop trial",
                "--dataset.push_to_hub=false",
                "--dataset.no_stamp=true",
            ]
        )
    print("Running:", " ".join(cli))
    return subprocess.call(cli)


def main() -> int:
    args = parse_args()
    if args.live or args.record:
        return live(args)
    return dry_run(args)


if __name__ == "__main__":
    raise SystemExit(main())
