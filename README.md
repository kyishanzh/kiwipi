# kiwipi

## SSH Keyboard Teleop

Run from the same Python environment where LeRobot is installed:

```bash
conda activate lerobot
python scripts/ssh_keyboard_teleop.py \
  --robot.type=lekiwi \
  --robot.port=/dev/ttyACM0 \
  --robot.id=kiwipi
```

Or call that environment's Python directly:

```bash
/home/kyz/miniforge3/envs/lerobot/bin/python scripts/ssh_keyboard_teleop.py \
  --robot.type=lekiwi \
  --robot.port=/dev/ttyACM0 \
  --robot.id=kiwipi
```

Use `so100_follower` or `so101_follower` instead of `lekiwi` for a standalone SO arm.

Controls:

```text
shoulder_pan   a / d
shoulder_lift  s / w
elbow_flex     q / e
wrist_flex     f / r
wrist_roll     g / t
gripper        h / y

space          refresh target from current robot position
p              print current target
?              print help
x              exit
```

Start with small nudges. Defaults are `--step-deg=2`, `--gripper-step=2`, and
`--max-relative-target=5`.
