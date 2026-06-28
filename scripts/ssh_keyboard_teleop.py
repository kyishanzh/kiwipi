#!/usr/bin/env python3
"""SSH-friendly keyboard jogging for LeRobot SO/LeKiwi follower arms.

This intentionally avoids pynput and reads single keys from the controlling
terminal, so it works in a plain SSH session.
"""

from __future__ import annotations

import argparse
import select
import sys
import termios
import time
import tty
from contextlib import contextmanager
from dataclasses import dataclass

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
from lerobot.robots.so_follower import (
    SO100Follower,
    SO100FollowerConfig,
    SO101Follower,
    SO101FollowerConfig,
)


MOTOR_KEYS = {
    "a": ("shoulder_pan", -1),
    "d": ("shoulder_pan", 1),
    "w": ("shoulder_lift", 1),
    "s": ("shoulder_lift", -1),
    "e": ("elbow_flex", 1),
    "q": ("elbow_flex", -1),
    "r": ("wrist_flex", 1),
    "f": ("wrist_flex", -1),
    "t": ("wrist_roll", 1),
    "g": ("wrist_roll", -1),
    "y": ("gripper", 1),
    "h": ("gripper", -1),
}


HELP = """
SSH keyboard teleop

  shoulder_pan   a / d
  shoulder_lift  s / w
  elbow_flex     q / e
  wrist_flex     f / r
  wrist_roll     g / t
  gripper        h / y

  space          refresh target from current robot position
  p              print current target
  ?              print this help
  x              exit
  Ctrl-C         exit
"""


@dataclass(frozen=True)
class RobotFactory:
    robot_cls: type
    config_cls: type
    motor_prefix: str = ""
    include_base_stop: bool = False


ROBOT_FACTORIES = {
    "so100_follower": RobotFactory(SO100Follower, SO100FollowerConfig),
    "so101_follower": RobotFactory(SO101Follower, SO101FollowerConfig),
    "lekiwi": RobotFactory(LeKiwi, LeKiwiConfig, motor_prefix="arm_", include_base_stop=True),
}


@contextmanager
def raw_terminal():
    if not sys.stdin.isatty():
        raise RuntimeError("stdin is not a TTY. Run this directly in an interactive SSH terminal.")

    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        yield
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


def read_key(timeout_s: float) -> str | None:
    ready, _, _ = select.select([sys.stdin], [], [], timeout_s)
    if not ready:
        return None
    return sys.stdin.read(1)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot.type", dest="robot_type", choices=ROBOT_FACTORIES, default="so101_follower")
    parser.add_argument("--robot.port", dest="port", required=True)
    parser.add_argument("--robot.id", dest="robot_id", default="ssh_keyboard_follower")
    parser.add_argument("--step-deg", type=float, default=2.0, help="Joint nudge size in degrees.")
    parser.add_argument("--gripper-step", type=float, default=2.0, help="Gripper nudge size in 0-100 units.")
    parser.add_argument(
        "--max-relative-target",
        type=float,
        default=5.0,
        help="LeRobot safety cap for each commanded move. Use a small value for first tests.",
    )
    parser.add_argument("--rate-hz", type=float, default=20.0, help="Keyboard polling rate.")
    parser.add_argument(
        "--no-calibrate",
        action="store_true",
        help="Connect without triggering LeRobot calibration prompts.",
    )
    parser.add_argument(
        "--range-units",
        action="store_true",
        help="Use normalized -100..100 range units for arm joints instead of degrees.",
    )
    return parser.parse_args()


def make_robot(args: argparse.Namespace):
    factory = ROBOT_FACTORIES[args.robot_type]
    config = factory.config_cls(
        port=args.port,
        id=args.robot_id,
        # LeKiwi's current max_relative_target path compares ".pos" action keys
        # against raw motor-name observation keys. This script only sends small
        # per-key nudges, so keep the safety cap local for LeKiwi.
        max_relative_target=None if factory.include_base_stop else args.max_relative_target,
        use_degrees=not args.range_units,
        cameras={},
    )
    return factory.robot_cls(config)


def observation_to_target(observation: dict[str, float], motor_prefix: str = "") -> dict[str, float]:
    return {
        key.removesuffix(".pos"): float(value)
        for key, value in observation.items()
        if key.endswith(".pos") and key.removesuffix(".pos").startswith(motor_prefix)
    }


def print_target(target: dict[str, float]) -> None:
    values = "  ".join(f"{motor}={value:.2f}" for motor, value in target.items())
    print(f"\r{values}", flush=True)


def main() -> int:
    args = parse_args()
    factory = ROBOT_FACTORIES[args.robot_type]
    robot = make_robot(args)
    poll_s = 1.0 / args.rate_hz

    print("Connecting robot...")
    robot.connect(calibrate=not args.no_calibrate)
    target = observation_to_target(robot.get_observation(), factory.motor_prefix)

    print(HELP)
    print_target(target)

    try:
        with raw_terminal():
            while True:
                key = read_key(poll_s)
                if key is None:
                    continue

                if key == "\x03":
                    raise KeyboardInterrupt
                if key == "x":
                    print("\nExiting.")
                    return 0
                if key == " ":
                    target = observation_to_target(robot.get_observation(), factory.motor_prefix)
                    print("\nTarget refreshed from current robot position.")
                    print_target(target)
                    continue
                if key == "p":
                    print()
                    print_target(target)
                    continue
                if key == "?":
                    print(HELP)
                    continue

                if key not in MOTOR_KEYS:
                    continue

                motor_name, direction = MOTOR_KEYS[key]
                motor = f"{factory.motor_prefix}{motor_name}"
                step = args.gripper_step if motor_name == "gripper" else args.step_deg
                if abs(step) > args.max_relative_target:
                    step = args.max_relative_target
                target[motor] += direction * step
                if motor_name == "gripper":
                    target[motor] = min(100.0, max(0.0, target[motor]))

                action = {f"{name}.pos": value for name, value in target.items()}
                if factory.include_base_stop:
                    action.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
                sent = robot.send_action(action)
                target.update(observation_to_target(sent, factory.motor_prefix))
                print_target(target)

                # Give the bus a short quiet period after each command.
                time.sleep(poll_s)
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 130
    finally:
        print("Disconnecting robot...")
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
