# lerobot_teleoperator_psvr2

LeRobot plugin that receives PSVR2 Sense poses from the Windows publisher and emits `bi_so_follower` joint actions.

```bash
pip install -e .
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/ttyACM0 \
  --teleop.type=psvr2_bimanual \
  --teleop.udp_port=5555 \
  --teleop.arms=left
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
