"""
Teach the dealer positions (no motion from this script).

At start: servo ON (asks first, only from SAFE_OFF / SAFE_STOP) and robot mode MANUAL,
so the robot can be moved by hand guiding (hold the cockpit button) or pendant jog.
Then save the current pose under a name. Every save is written to
dealer_positions.json at once (.bak = previous).

    python3 teach_dealer.py
        <번호>     현재 자세를 그 위치로 저장
        c          현재 관절/TCP/상태 보기
        m          서보 ON + MANUAL 다시 설정
        x <번호>   저장된 위치 삭제
        v          저장된 위치 검사 (validate)
        q          종료
"""
import time

import rclpy
from dsr_msgs2.srv import GetRobotMode, GetRobotState, SetRobotControl, SetRobotMode

from dsr_lab import check_joint
import dealer_common as dc

STATES = {0: "INITIALIZING", 1: "STANDBY", 2: "MOVING", 3: "SAFE_OFF", 4: "TEACHING",
          5: "SAFE_STOP", 6: "EMERGENCY_STOP", 7: "HOMING", 8: "RECOVERY",
          9: "SAFE_STOP2", 10: "SAFE_OFF2", 15: "NOT_READY"}
MODES = {0: "MANUAL", 1: "AUTONOMOUS", 2: "MEASURE"}
STANDBY, SAFE_OFF, TEACHING, SAFE_STOP = 1, 3, 4, 5
# state -> SetRobotControl value that brings it back to STANDBY (servo on)
RESET = {SAFE_OFF: 3,     # CONTROL_RESET_SAFET_OFF
         SAFE_STOP: 2}    # CONTROL_RESET_SAFET_STOP


def robot_status(io):
    st = io.srv(GetRobotState, "/system/get_robot_state", GetRobotState.Request(), 5.0).robot_state
    mode = io.srv(GetRobotMode, "/system/get_robot_mode", GetRobotMode.Request(), 5.0).robot_mode
    return st, mode


def status_text(st, mode):
    return f"state {STATES.get(st, st)}, mode {MODES.get(mode, mode)}"


def prepare_teaching(io):
    """Servo ON (after asking) and MANUAL mode. Never moves the robot."""
    st, mode = robot_status(io)
    print(f"\n[로봇] {status_text(st, mode)}")

    if st in RESET:
        print(f"  서보가 꺼져 있음 ({STATES[st]}). 로봇 주변에 사람/장애물이 없는지 확인하세요.")
        if input("  서보 ON 할까요? [y/N] ").strip().lower() == "y":
            io.srv(SetRobotControl, "/system/set_robot_control",
                   SetRobotControl.Request(robot_control=RESET[st]), 10.0)
            for _ in range(25):                     # servo on takes a moment
                time.sleep(0.2)
                st, mode = robot_status(io)
                if st == STANDBY:
                    break
            print(f"  -> {status_text(st, mode)}")
    elif st not in (STANDBY, TEACHING):
        print(f"  {STATES.get(st, st)} 상태는 여기서 풀 수 없음: 펜던트에서 확인하세요.")

    if st in (STANDBY, TEACHING) and mode != 0:
        io.srv(SetRobotMode, "/system/set_robot_mode", SetRobotMode.Request(robot_mode=0), 5.0)
        st, mode = robot_status(io)
        print(f"  MANUAL 모드로 변경 -> {status_text(st, mode)}")

    if st in (STANDBY, TEACHING) and mode == 0:
        print("  준비됨: 콕핏 버튼을 누른 채 손으로 움직이거나, 펜던트로 jog 하세요.")
    else:
        print("  직접 조종 준비 안 됨: 펜던트에서 상태를 확인한 뒤 m 을 입력하세요.")


def show(data):
    print("\n  #  이름          저장  설명")
    for i, (name, desc) in enumerate(dc.POSES, start=1):
        mark = "  O " if dc.has(data, name) else "  - "
        print(f" {i:2d}  {name:<12} {mark}  {desc}")
        if dc.has(data, name):
            print(f"       joint {dc.fmt(data[name]['joint'])}  ({data[name].get('taught_at', '?')})")


def pick_name(token):
    if token.isdigit() and 1 <= int(token) <= len(dc.NAMES):
        return dc.NAMES[int(token) - 1]
    if token.upper() in dc.NAMES:
        return token.upper()
    return None


def main():
    rclpy.init()
    io = dc.RobotIO("teach_dealer")
    data = dc.load()
    print(__doc__)
    try:
        prepare_teaching(io)
        while True:
            show(data)
            cmd = input("\n> ").strip()
            if cmd == "q":
                break
            if cmd == "m":
                prepare_teaching(io)
                continue
            if cmd == "c":
                q = io.get_joints()
                print(status_text(*robot_status(io)))
                print("joint", dc.fmt(q))
                print("tcp  ", io.get_tcp())
                continue
            if cmd == "v":
                errors, warnings = dc.validate(data)
                for e in errors:
                    print("  ERROR", e)
                for w in warnings:
                    print("  WARN ", w)
                if not errors and not warnings:
                    print("  모든 위치 OK")
                continue
            if cmd.startswith("x "):
                name = pick_name(cmd[2:].strip())
                if name and name in data and input(f"{name} 삭제? [y/N] ").strip() == "y":
                    del data[name]
                    dc.save(data)
                    print(f"  {name} 삭제됨")
                continue

            name = pick_name(cmd)
            if name is None:
                print("  ? 번호, c, x <번호>, v, q 중 하나")
                continue

            q = io.get_joints()
            tcp = io.get_tcp()
            print(f"  {name} <- joint {dc.fmt(q)}")
            print(f"           tcp   {tcp}")
            try:
                check_joint(q)
            except ValueError as e:
                print(f"  저장 안 함: {e}")
                continue
            if dc.has(data, name):
                print(f"  기존 값      {dc.fmt(data[name]['joint'])}")
                if input("  덮어쓸까요? [y/N] ").strip() != "y":
                    continue
            data[name] = {"joint": [round(v, 3) for v in q], "tcp": tcp, "taught_at": dc.stamp()}
            dc.save(data)
            print(f"  {name} 저장됨 -> {dc.PATH}")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        io.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
