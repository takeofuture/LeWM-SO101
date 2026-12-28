#!/usr/bin/env python3
import json, sys
import time

from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig

JOINTS = {
    1: "shoulder_pan.pos",
    2: "shoulder_lift.pos",
    3: "elbow_flex.pos",
    4: "wrist_flex.pos",
    5: "wrist_roll.pos",
    6: "gripper.pos",
}


def print_positions(title, obs):
    print(f"\n{title}")
    for i, name in JOINTS.items():
        unit = "" if i == 6 else " deg"
        print(f"ID{i}  {name:20s} = {obs[name]:8.2f}{unit}")


def load_steps(path):
    with open(path, encoding="utf-8-sig") as f:
        steps = json.load(f)
    if not isinstance(steps, list) or not steps:
        raise ValueError("JSONには空でない配列を指定してください")
    for n, step in enumerate(steps, 1):
        if not isinstance(step, dict) or set(step) != {"id", "angle"}:
            raise ValueError(f"{n}件目には id と angle を指定してください")
        i, delta = step["id"], step["angle"]
        if type(i) is not int or i not in JOINTS:
            raise ValueError(f"{n}件目のidは整数1〜6です")
        if type(delta) not in (int, float) or not -10 <= delta <= 10:
            raise ValueError(f"{n}件目のangleは数値 -10〜10 です")
        print(f"{n}: ID{i} {JOINTS[i]} {delta:+} {'ポイント' if i == 6 else '度'}")
    return steps


def main():
    if len(sys.argv) != 2:
        sys.exit("python 2.test_motor.py motor_steps.json")
    try:
        steps = load_steps(sys.argv[1])
    except (OSError, ValueError) as e:
        sys.exit(str(e))

    robot = SOFollower(SOFollowerRobotConfig(
        port="/dev/ttyACM0", id="takeo_so101", use_degrees=True,
    ))
    if input("開始・終了時にトルクOFF。アームを支持し、ENTERで接続（他は取消）> "):
        return
    robot.connect()
    try:
        robot.bus.disable_torque()
        before = robot.get_observation()
        print_positions("BEFORE", before)
        hold = {name: before[name] for name in JOINTS.values()}
        robot.send_action(hold.copy())
        if input("周囲の安全を確認し、ENTERで全件を連続実行（他は取消）> "):
            return
        robot.bus.enable_torque()
        time.sleep(0.5)
        for n, step in enumerate(steps, 1):
            joint = JOINTS[step["id"]]
            current = robot.get_observation()[joint]
            hold[joint] = current + step["angle"]
            print(f"[{n}/{len(steps)}] {joint} {current:.2f} → {hold[joint]:.2f}")
            robot.send_action(hold.copy())
            time.sleep(2)
            print_positions("AFTER", robot.get_observation())
        input("完了。トルクONで保持中。アームの支持を確認してENTERでOFF > ")
    except (KeyboardInterrupt, EOFError):
        print("\n中断")
    finally:
        try:
            robot.bus.disable_torque()
            print("トルクOFF指令送信")
        finally:
            robot.disconnect()


if __name__ == "__main__":
    main()
