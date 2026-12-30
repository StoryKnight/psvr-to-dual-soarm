# psvr-to-dual-soarm

PSVR2 Sense controllers on Windows 11 SteamVR teleoperate a dual SO-ARM101 setup through LeRobot.

Windows publishes raw controller poses. The Linux arm host runs the `psvr2_bimanual` teleoperator, solves IK, and commands `bi_so_follower`.

## Windows publisher

Start SteamVR with the headset and both Sense controllers tracked, then:

```powershell
.\.venv\Scripts\python.exe windows\psvr2_publisher.py --dry-run
.\.venv\Scripts\python.exe windows\psvr2_publisher.py --target-ip <LINUX_IP> --port 5555
```

`--dry-run` only prints controller values. It sends nothing, so the arms move only with the `--target-ip` command.

Hold L1/R1 to clutch. L2/R2 close the grippers.

`--camera` still drives the optional OpenVR overlay. For troubleshooting, use the Desktop+ viewer windows instead:

```powershell
.\.venv\Scripts\python.exe windows\camera_viewer.py --base-url http://<LINUX_IP>:5566
```

## Linux teleoperator

```bash
pip install 'lerobot[kinematics,serial-motors,dataset]'
pip install -e ./lerobot_teleoperator_psvr2
python tools/udp_listen.py --port 5555
python tools/plugin_dry_run.py --port 5555
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/ttyACM0 \
  --teleop.type=psvr2_bimanual \
  --teleop.udp_port=5555 \
  --teleop.arms=left \
  --teleop.scale=0.5 \
  --teleop.max_deg_per_sec=45
```

After the single-arm trial:

```bash
lerobot-teleoperate \
  --robot.type=bi_so_follower \
  --robot.left_arm_config.port=/dev/ttyACM0 \
  --robot.right_arm_config.port=/dev/ttyACM1 \
  --teleop.type=psvr2_bimanual \
  --teleop.udp_port=5555 \
  --teleop.arms=both
```

Record with `python tools/hardware_trial.py --arms both --record` or `lerobot-record` and the same robot/teleop flags.

## Camera overlay stream

Pose UDP stays on port 5555. Camera video uses port 5566.

On the arm host, list cameras if needed, then stream the overhead and both wrist views:

```bash
python tools/camera_streamer.py --list
python tools/camera_streamer.py --overhead 0 --left-wrist 2 --right-wrist 4 --port 5566
```

The streamer asks each camera for MJPG at 320x240 and 10 fps, so three cameras fit on one USB 2 hub. The viewer windows stay 640x360. Use `--width 640 --height 480 --fps 15` for the larger capture if the cameras are on separate USB controllers.


For a no-hardware check:

```bash
python tools/camera_streamer.py --test-pattern --port 5566
```

On Windows, open the three Desktop+ capture windows:

```powershell
.\.venv\Scripts\python.exe windows\camera_viewer.py --base-url http://<LINUX_IP>:5566
```

The windows are titled `PSVR2 Overhead`, `PSVR2 Left Wrist`, and `PSVR2 Right Wrist`. In Desktop+, add one overlay per window, set Capture Method to Graphics Capture, and select that window as the source.
