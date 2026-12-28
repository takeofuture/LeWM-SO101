#!/usr/bin/env python3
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


def ask(prompt):
    answer = input(prompt).strip().lower()
    if answer in ("q", "終了"):
        raise SystemExit
    return answer


def main():
    robot = SOFollower(SOFollowerRobotConfig(
        port="/dev/ttyACM0", id="takeo_so101", use_degrees=True,
    ))
    print("開始時と終了時にトルクOFF。アームを支持しておいてください。")
    print("各入力で q または 終了 を入力するとトルクOFFして終了します。")
    ask("支持と周囲の安全を確認してENTERで接続 > ")
    robot.connect()
    try:
        robot.bus.disable_torque()
        enabled = False
        print_positions("現在位置", robot.get_observation())
        while True:
            state = "ON" if enabled else "OFF"
            choice = ask(f"\nトルク{state} ｜ どうする？ 1=動作確認  2=終了（OFF） > ")
            if choice == "2":
                break
            if choice not in ("1", "動作確認"):
                continue
            motor = ask("どのモーター？ ID 1〜6 > ")
            if motor not in ("1", "2", "3", "4", "5", "6"):
                print("IDは1〜6です。")
                continue
            joint = JOINTS[int(motor)]
            unit = "ポイント" if motor == "6" else "度"
            try:
                delta = float(ask(f"{joint} を何{unit}動かす？ 相対量 -10〜+10 > "))
            except ValueError:
                print("数値を入力してください。")
                continue
            if not -10 <= delta <= 10:
                print("1回の移動量は -10〜+10 です。")
                continue

            before = robot.get_observation()
            print_positions("BEFORE", before)
            target = before[joint] + delta
            print(f"ID{motor}  {before[joint]:.2f} → {target:.2f} {unit}")
            if not enabled:
                hold = {name: before[name] for name in JOINTS.values()}
                robot.send_action(hold)
                if ask("初回のみ ENTERでトルクON・移動 / その他で取消 > "):
                    continue
                robot.bus.enable_torque()
                enabled = True
                time.sleep(0.5)
            robot.send_action({**hold, joint: target})
            hold[joint] = target
            time.sleep(2.0)
            print_positions("AFTER", robot.get_observation())
    except (KeyboardInterrupt, EOFError):
        print("\n中断します。")
    finally:
        try:
            robot.bus.disable_torque()
            print("トルクOFF指令を送信しました。")
        finally:
            robot.disconnect()


if __name__ == "__main__":
    main()
