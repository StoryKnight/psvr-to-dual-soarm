# psvr-to-dual-soarm

PSVR2 Sense controllers on Windows 11 SteamVR teleoperate a dual SO-ARM101 setup through LeRobot.

Windows publishes raw controller poses. The Linux arm host runs the `psvr2_bimanual` teleoperator, solves IK, and commands `bi_so_follower`.

## Windows publisher

Start SteamVR with the headset and both Sense controllers tracked, then:

```powershell
.\.venv\Scripts\python.exe windows\psvr2_publisher.py --dry-run
.\.venv\Scripts\python.exe windows\psvr2_publisher.py --target-ip <LINUX_IP> --port 5555
```

Hold L1/R1 to clutch. L2/R2 close the grippers.

`--camera` is reserved for the headset overlay. Use `test` or an MJPEG URL:

```powershell
.\.venv\Scripts\python.exe windows\psvr2_publisher.py --dry-run --camera test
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

On the arm host:

```bash
python tools/camera_streamer.py --test-pattern --port 5566
```

Then on Windows:

```powershell
.\.venv\Scripts\python.exe windows\psvr2_publisher.py --target-ip <LINUX_IP> --camera http://<LINUX_IP>:5566/cam/test
```
