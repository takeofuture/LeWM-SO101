#!/usr/bin/env python3
"""SO-101 STEP09 player. Offline by default. Angles in deg, ID6 in points."""
import argparse, hashlib, json, math, select, sys, time
from pathlib import Path

SEQ = False
NAME = "sequential" if SEQ else "simultaneous"
KEYS = [s+".pos" for s in "shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper".split()]

def check(ok,msg):
    if not ok: raise ValueError(msg)

def unique(items):
    obj=dict(items)
    check(len(obj)==len(items),"JSON duplicate key")
    return obj

def parse(data):
    s=data.decode("utf-8-sig")
    if SEQ:
        rows=json.loads(s,object_pairs_hook=unique)
        check(type(rows) is list,"JSON array required")
    else:
        rows=[json.loads(line,object_pairs_hook=unique) for line in s.splitlines()]
    check(rows,"Empty plan")
    plan=[]
    for n,r in enumerate(rows,1):
        msg=f"Invalid command #{n}"
        check(type(r) is dict,msg)
        if SEQ:
            check(set(r)=={"id","angle"} and type(r["id"]) is int and 1<=r["id"]<=6,msg)
            d=[0]*6
            d[r["id"]-1]=r["angle"]
        else:
            check(set(r)==set("123456"),msg)
            d=[r[str(i)] for i in range(1,7)]
        check(all(type(x) in (float,int) and math.isfinite(x) for x in d),msg)
        plan.append(d)
    return plan

def add(v,d):
    x=[a+b for a,b in zip(v,d)]
    check(all(map(math.isfinite,x)),"Nonfinite target")
    return x

def fmt(v):
    return " ".join(f"{x:+.6f}" for x in v)

def read(robot):
    obs=robot.get_observation()
    v=[float(obs[k]) for k in KEYS]
    check(all(map(math.isfinite,v)),"Invalid observation")
    return v

def send(robot,v):
    sent=robot.send_action(dict(zip(KEYS,v)))
    check(isinstance(sent,dict) and all(abs(float(sent[k])-x)<1e-6 for k,x in zip(KEYS,v)),
          "送信戻り値と指令が不一致。以降の送信を停止")

def yes(prompt):
    return input(prompt+" [Y/N] > ").strip().upper()=="Y"

def finish(robot):
    print("追加指令終了。最後の目標は有効な場合があります。保持保証なし。")
    while True:
        try:
            if yes("支柱で支持し退避済み？ YでトルクOFF"):
                break
        except KeyboardInterrupt:
            print("支持確認待ち")
        except EOFError:
            print("端末切断。支持確認不能。実機状態不明。",file=sys.stderr)
            raise
    robot.bus.disable_torque()
    print("トルクOFF指令完了")
    robot.disconnect()

def play(robot,plan,mode,delay,log):
    robot.connect(calibrate=False)
    robot.bus.disable_torque()
    check(robot.is_calibrated,"実機のキャリブレーションを確認してください")
    base=read(robot)
    print("支持中",fmt(base))
    goal=base.copy()
    for n,d in enumerate(plan,1):
        goal=add(goal,d)
        check(-1e-8<=goal[5]<=100+1e-8,f"#{n} ID6 target {goal[5]} outside 0..100. 初期開口を確認")
    if not yes("支柱あり・周囲退避済み、現在姿勢でトルクON？"):return "cancelled"
    base=read(robot)
    log("hold",target=base)
    send(robot,base)
    robot.bus.enable_torque()
    time.sleep(.6)
    print("ON後",fmt(read(robot)))
    if not yes("保持確認後、可動域外から支柱を撤去。静止・退避確認済み？"):return "cancelled"
    now=read(robot)
    print("開始実測",fmt(now),"\n保持目標",fmt(base))
    log("start",actual=now,baseline=base)
    if mode=="2" and not yes("AUTO開始？ 0+EnterまたはCtrl+Cで追加指令中断"):return "cancelled"
    goal=base.copy()
    for n,d in enumerate(plan,1):
        target=add(goal,d)
        check(0<=target[5]<=100,f"#{n} ID6 outside 0..100")
        print(f"\n{n}/{len(plan)} Δ",fmt(d),"\n目標",fmt(target))
        if mode=="1":
            while True:
                opt=input("Enter/1=実行 2=現在値 0=中断 > ").strip()
                if opt=="0":return "stopped"
                if opt=="2":print("現在値",fmt(read(robot)))
                if opt in ("","1"):break
        elif select.select([sys.stdin],[],[],0)[0]:
            return "stopped"
        before=read(robot)
        print("BEFORE",fmt(before))
        log("before",command=n,delta=d,target=target,actual=before)
        if any(d):send(robot,target)
        goal=target
        if mode=="2":
            if select.select([sys.stdin],[],[],delay)[0]:
                sys.stdin.readline()
                log("interrupted",command=n,actual=read(robot))
                return "stopped"
        else:time.sleep(delay)
        after=read(robot)
        print("AFTER ",fmt(after))
        log("after",command=n,actual=after,error=[x-y for x,y in zip(target,after)])
    return "completed"

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file",type=Path,nargs="?",default=Path(NAME+(".json" if SEQ else ".jsonl")))
    ap.add_argument("--live",action="store_true")
    ap.add_argument("--port",default="/dev/ttyACM0")
    ap.add_argument("--robot-id",default="takeo_so101")
    ap.add_argument("--wait",type=float,default=2.0,help="seconds per command")
    ap.add_argument("--output",type=Path)
    a=ap.parse_args()
    check(math.isfinite(a.wait) and a.wait>0,"--wait must be positive")
    data=a.file.read_bytes()
    plan=parse(data)
    digest=hashlib.sha256(data).hexdigest()
    cfg=a.file.with_name("calibration.json")
    meta=json.loads(cfg.read_text()) if cfg.exists() else {}
    expected=meta.get("output_sha256",{}).get(a.file.name)
    if expected:check(expected==digest,"calibration.json hash mismatch")
    print(NAME,len(plan),"ID1-5 deg / ID6 pt",digest)
    print("最大絶対差分",fmt([max(map(abs,c)) for c in zip(*plan)]))
    if "initial_gripper_pt" in meta:print("FRAME0 ID6 参考値",meta["initial_gripper_pt"])
    if not a.live:
        for n,d in enumerate(plan,1):print(n,d)
        print("OFFLINE 機器接続なし")
        return
    check(sys.stdin.isatty(),"対話端末が必要です")
    print("接続時にトルクが外れる場合があります。落下防止・独立電源遮断を準備。衝突・把持力検出なし。")
    mode=input("1 STEP / 2 AUTO / 0 終了 > ").strip()
    if mode not in ("1","2") or not yes("支柱で支持済み、接続する？"):return
    from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig
    robot=SOFollower(SOFollowerRobotConfig(port=a.port,id=a.robot_id,use_degrees=True))
    out=(a.output or a.file.parent/"runs"/NAME)/str(time.time_ns())
    out.mkdir(parents=True)
    print("記録",out)
    fb=dict(control=NAME,mode=mode,source=str(a.file),sha256=digest,wait=a.wait,
            status="interrupted",events=[],off="unconfirmed")
    with (out/"events.jsonl").open("x",buffering=1) as f:
        def log(event,**fields):
            row=dict(event=event,time_ns=time.time_ns(),**fields)
            fb["events"].append(row)
            f.write(json.dumps(row)+"\n")
        try:
            fb["status"]=play(robot,plan,mode,a.wait,log)
        except (KeyboardInterrupt,Exception) as exc:
            fb["fault"]=repr(exc)
            print("停止",repr(exc))
        finally:
            try:
                if robot.is_connected:
                    finish(robot)
                    fb["off"]="requested"
                else:print("未接続または通信断。トルク状態不明")
            finally:
                (out/"feedback.json").write_text(json.dumps(fb,indent=2))
    print(fb["status"])
    if "fault" in fb:raise SystemExit(1)

if __name__=="__main__":main()
