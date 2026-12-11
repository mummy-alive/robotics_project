"""
Halli Galli card dealer (Doosan M0609 + Robotiq gripper).

One deal = press the dispenser (again if no card came out) -> pick the card
-> put it at player A or B -> HOME. Positions come from dealer_positions.json
(teach them with teach_dealer.py).

    python3 dealer.py check                   # 위치 파일 검사만 (로봇 연결 불필요)
    python3 dealer.py smoke                   # 접촉 없음: ABOVE 위치만 돌아봄, 동작마다 GO
    python3 dealer.py smoke --full            # A, B 한 번씩 실제 배분, 동작마다 GO
    python3 dealer.py smoke --full --no-go    # 같은 동작을 GO 없이 이어서 (카드 확인은 물음)
    python3 dealer.py action press|pick|place_A|place_B|home   # 한 동작만, 동작마다 GO
                                              # (그리퍼 init 안 함: 먼저 python3 gripper.py init)
    python3 dealer.py goto NAME               # 현재 자세 -> 저장된 위치 하나 (GO)
    python3 dealer.py run                     # 배분 신호를 기다림 (main PC)

  --no-gripper    그리퍼 명령을 출력만 함 (팔만 테스트)

Signal (run mode), from the main PC on the same ROS_DOMAIN_ID:
    /dealer/deal    std_msgs/String   "next"(또는 "") = 순서대로, "A" / "B" = 지정,
                                      "reset" = 다음 순서를 A로, "status" = 상태 보고
    /dealer/status  std_msgs/String   ready / busy / dealing / placed / done / failed / error
                                      (placed A = 카드를 놓은 순간, done A = HOME 복귀 후)
    /halli/dealer_event  std_msgs/String   Open with game_id, deal_seq and slot in Judge mode

    ros2 topic pub --once /dealer/deal std_msgs/msg/String "{data: next}"
    ros2 topic echo /dealer/status
"""
import time
import argparse
import json
import sys
from urllib.parse import quote
from urllib.request import urlopen

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from dsr_msgs2.srv import MoveJoint, MoveLine, MoveStop

from dsr_lab import MAX_STEP_MM, check_joint, check_speed, set_autonomous
import dealer_common as dc
from gripper import Gripper

# ==========================================
# Configuration
# ==========================================
TRAVEL_VEL, TRAVEL_ACC = 60.0, 120.0    # between ABOVE positions / HOME
SLOW_VEL, SLOW_ACC = 20.0, 40.0         # ABOVE <-> DOWN (press, pick, place)

START_TOL = 1.0      # deg: robot must be this close to where we think it is
TARGET_TOL = 0.5     # deg: arrival check
ARRIVE_MARGIN_S = 5.0  # s: extra wait after the expected motion time
MAX_PRESS = 3        # dispenser presses before giving up

LIFT_MM = 100.0                       # after gripping: straight up (base Z) by this much
LIFT_VEL, LIFT_ACC = 150.0, 300.0     # mm/s, mm/s^2
LIFT_TOL_MM = 3.0                     # actual rise must match LIFT_MM within this

# Added to joint 6 at the A/B poses, so the gripper turns the card while moving there.
# Teach A/B without turning the gripper; 0 = no turn.
PLACE_J6_OFFSET = 0
PLACE_POSES = ("A_ABOVE", "A_DOWN", "B_ABOVE", "B_DOWN")

PLAYERS = ("A", "B")


def apply_place_rotation(positions):
    """Copy of the taught positions with PLACE_J6_OFFSET added to joint 6 at A/B."""
    pos = {n: dict(v, joint=list(v["joint"])) if v.get("joint") else dict(v)
           for n, v in positions.items()}
    for n in PLACE_POSES:
        if dc.has(pos, n):
            pos[n]["joint"][5] = round(pos[n]["joint"][5] + PLACE_J6_OFFSET, 3)
    return pos


class Dealer(dc.RobotIO):

    def __init__(self, positions, confirm, gripper_dry):
        super().__init__("halli_galli_dealer")
        self.pos = positions
        self.confirm = confirm          # True: operator types GO before each motion
        self.at = None                  # name of the pose we are at (None = unknown)
        self.on_placed = None           # run mode: called with the player right after the card is released
        self.gripper = Gripper(self, dry=gripper_dry)

    # ---------- motion ----------

    def locate(self):
        """Find which saved pose the robot is at (within START_TOL)."""
        q = self.get_joints()
        saved = [n for n in dc.NAMES if dc.has(self.pos, n)]
        best = min(saved, key=lambda n: dc.max_diff(q, self.pos[n]["joint"]))
        self.at = best if dc.max_diff(q, self.pos[best]["joint"]) <= START_TOL else None
        return self.at, q

    def _check_start(self):
        q = self.get_joints()
        if self.at is None:
            raise RuntimeError("현재 위치를 모름: 먼저 HOME으로 (goto HOME)")
        err = dc.max_diff(q, self.pos[self.at]["joint"])
        if err > START_TOL:
            raise RuntimeError(f"로봇이 {self.at}에 있지 않음 (오차 {err:.2f} deg)")
        return q

    def movej(self, name, slow=False, check_start=True):
        target = check_joint(self.pos[name]["joint"])
        vel, acc = (SLOW_VEL, SLOW_ACC) if slow else (TRAVEL_VEL, TRAVEL_ACC)
        check_speed(vel, acc)
        q = self._check_start() if check_start else self.get_joints()

        print(f"\n[MOVE] {self.at or '?'} -> {name}  ({vel:.0f} deg/s)")
        if self.confirm:
            print("  current", dc.fmt(q))
            print("  target ", dc.fmt(target))
            if input("  Type GO: ").strip() != "GO":
                raise RuntimeError("운영자가 중단함")
            if check_start:
                self._check_start()

        req = MoveJoint.Request(pos=target, vel=vel, acc=acc, time=0.0, radius=0.0,
                                mode=0, blend_type=0, sync_type=0)
        res = self.srv(MoveJoint, "/motion/move_joint", req, timeout=60.0)
        if not res.success:
            self.at = None
            raise RuntimeError(f"MoveJoint -> {name} 실패")

        # MoveJoint can return before the motion ends: wait until the joints reach the target.
        dist = dc.max_diff(q, target)
        deadline = time.monotonic() + dist / vel + 2.0 * vel / acc + ARRIVE_MARGIN_S
        while True:
            err = dc.max_diff(self.get_joints(), target)
            if err <= TARGET_TOL or time.monotonic() > deadline:
                break
            time.sleep(0.05)
        if err > TARGET_TOL:
            self.at = None
            raise RuntimeError(f"{name} 도착 오차 {err:.3f} deg")
        self.at = name

    def lift(self, dz, name):
        """Straight-line move up by dz mm along base Z. The pose reached is kept as `name`
        (only for this run, not saved), so the next movej can check its start."""
        check_speed(LIFT_VEL, LIFT_ACC, linear=True)
        if not 0 < dz <= MAX_STEP_MM:
            raise ValueError(f"lift {dz} mm: 0 < dz <= {MAX_STEP_MM} 이어야 함")
        q = self._check_start()
        tcp0 = self.get_tcp()
        if tcp0 is None:
            raise RuntimeError("TCP를 읽을 수 없어 직선 이동을 하지 않음")

        print(f"\n[LIFT] {self.at} -> 위로 {dz:.0f} mm (Z 직선, {LIFT_VEL:.0f} mm/s)")
        if self.confirm:
            print(f"  tcp z {tcp0[2]:.1f} -> {tcp0[2] + dz:.1f} mm")
            if input("  Type GO: ").strip() != "GO":
                raise RuntimeError("운영자가 중단함")
            self._check_start()

        req = MoveLine.Request(pos=[0.0, 0.0, float(dz), 0.0, 0.0, 0.0],
                               vel=[LIFT_VEL, LIFT_VEL], acc=[LIFT_ACC, LIFT_ACC],
                               time=0.0, radius=0.0, ref=0,      # ref 0 = base frame
                               mode=1, blend_type=0, sync_type=0)  # mode 1 = relative
        res = self.srv(MoveLine, "/motion/move_line", req, timeout=60.0)
        self.at = None
        if not res.success:
            raise RuntimeError("MoveLine (lift) 실패")

        # Same as movej: wait until the rise is reached (or time runs out) before checking.
        deadline = time.monotonic() + dz / LIFT_VEL + 2.0 * LIFT_VEL / LIFT_ACC + ARRIVE_MARGIN_S
        while True:
            tcp1 = self.get_tcp()
            if (tcp1 and abs(tcp1[2] - tcp0[2] - dz) <= LIFT_TOL_MM) or time.monotonic() > deadline:
                break
            time.sleep(0.05)
        time.sleep(0.2)   # let it settle before the final reading
        tcp1 = self.get_tcp()
        rise = tcp1[2] - tcp0[2] if tcp1 else float("nan")
        side = max(abs(tcp1[0] - tcp0[0]), abs(tcp1[1] - tcp0[1])) if tcp1 else float("nan")
        if not (abs(rise - dz) <= LIFT_TOL_MM and side <= LIFT_TOL_MM):
            raise RuntimeError(f"lift 결과 이상: z {rise:.1f} mm 상승, 수평 {side:.1f} mm 이동")
        self.pos[name] = {"joint": self.get_joints()}
        self.at = name
        print(f"  z {rise:.1f} mm 상승 (수평 {side:.1f} mm)")

    def stop(self):
        try:
            self.srv(MoveStop, "/motion/move_stop", MoveStop.Request(stop_mode=2), timeout=5.0)
            print("move_stop 전송")
        except Exception as e:
            print("move_stop 실패:", e)

    # ---------- actions (each ends at a known pose) ----------

    def home(self):
        self.movej("HOME")

    def press_until_card(self, ask=True):
        """Press the dispenser; press again if no card. Then back off to PRESS_AWAY
        (clear of the dispenser). Ends at PRESS_AWAY."""
        self.movej("PRESS_ABOVE")
        got_card = False
        for attempt in range(1, MAX_PRESS + 1):
            print(f"\n== 배분기 누르기 {attempt}/{MAX_PRESS}")
            self.movej("PRESS_DOWN", slow=True)
            self.movej("PRESS_ABOVE", slow=True)
            if not ask:
                got_card = True
                break
            while True:
                ans = input("  카드가 잘 나왔나요? [y]es / [n]o 다시 누르기 / [q]uit: ").strip().lower()
                if ans in ("y", "n", "q"):
                    break
            if ans == "y":
                got_card = True
                break
            if ans == "q":
                raise RuntimeError("운영자가 중단함")
        self.movej("PRESS_AWAY")
        return got_card

    def pick(self):
        """Gripper open -> down -> close -> straight up LIFT_MM. Ends at PICK_LIFT holding the card."""
        self.movej("PICK_ABOVE")
        self.gripper.open()
        self.movej("PICK_DOWN", slow=True)
        self.gripper.close()
        self.lift(LIFT_MM, "PICK_LIFT")

    def place(self, player, on_open=None):
        """Lower the card, release it, then retreat to <player>_ABOVE."""
        self.movej(f"{player}_ABOVE")
        self.movej(f"{player}_DOWN", slow=True)
        self.gripper.open()
        if self.on_placed:
            self.on_placed(player)
        if on_open is not None and not self.gripper.dry:
            on_open()
        self.movej(f"{player}_ABOVE", slow=True)

    def deal(self, player, on_open=None):
        """One full deal from HOME back to HOME. Returns True if a card was placed."""
        if self.at != "HOME":
            raise RuntimeError("배분은 HOME에서만 시작")
        print(f"\n########## 플레이어 {player}에게 배분 ##########")
        if not self.press_until_card():
            print(f"  {MAX_PRESS}번 눌러도 카드가 안 나옴: HOME으로 복귀")
            self.home()
            return False
        self.pick()
        self.place(player, on_open=on_open)
        self.home()
        return True

    def approach_tour(self):
        """Contact-free: HOME -> each ABOVE -> HOME."""
        for route in (["PRESS_ABOVE", "PRESS_AWAY"], ["PICK_ABOVE"], ["A_ABOVE"], ["B_ABOVE"]):
            for name in route:
                self.movej(name)
            self.home()


# ==========================================
# Run mode: wait for deal signals
# ==========================================

class Server:
    def __init__(self, dealer, judge_url=None, game_id=None):
        self.d = dealer
        self.game_id = game_id
        self.judge_status = (f"{judge_url.rstrip('/')}/v1/games/{quote(game_id, safe='')}"
                             if game_id else None)
        self.next_player = "A"
        self.busy = False
        self.error = None
        self.pending = None
        self.last_release_seq = 0
        self.pub = dealer.create_publisher(String, "/dealer/status", 10)
        self.open_pub = dealer.create_publisher(String, "/halli/dealer_event", 10) if game_id else None
        dealer.create_subscription(String, "/dealer/deal", self.on_deal, 10)
        dealer.on_placed = lambda player: self.status(f"placed {player}")

    def status(self, text):
        print(f"[STATUS] {text}")
        self.pub.publish(String(data=text))

    def on_deal(self, msg):
        cmd = msg.data.strip()
        if cmd.lower() == "status":
            self.report()
        elif self.error:
            self.status(f"error {self.error} (재시작 필요)")
        elif self.busy or self.pending is not None:
            self.status(f"busy: '{cmd}' 무시됨")
        elif cmd.lower() == "reset":
            self.next_player = "A"
            self.report()
        elif cmd.upper() in PLAYERS or cmd.lower() in ("", "next"):
            self.pending = cmd.upper() or "NEXT"
        else:
            self.status(f"unknown command '{cmd}'")

    def report(self):
        if self.error:
            self.status(f"error {self.error}")
        else:
            self.status(f"{'busy' if self.busy else 'ready'} next={self.next_player}")

    def plan_deal(self, command):
        if self.judge_status is None:
            return (self.next_player if command == "NEXT" else command), None
        with urlopen(self.judge_status, timeout=2.0) as response:
            state = json.load(response)
        cycle = state["dealer"]
        if cycle is None or cycle["status"] != "ready" or state["gate"] or state["review"]:
            raise ValueError("4090 Judge의 배분 준비를 기다립니다.")
        if cycle["deal_seq"] <= self.last_release_seq:
            raise ValueError("이미 배분한 카드의 Open 수신을 기다립니다.")
        if self.open_pub.get_subscription_count() == 0:
            raise ValueError("딜러 Open 이벤트를 받을 ROS 브리지를 기다립니다.")
        player = cycle["slot"]
        if command not in ("NEXT", player):
            raise ValueError(f"4090 Judge가 기다리는 슬롯은 {player}입니다.")
        return player, cycle

    def publish_open(self, cycle):
        self.open_pub.publish(String(data=json.dumps({"event": "Open", "game_id": self.game_id,
                                                      "deal_seq": cycle["deal_seq"], "slot": cycle["slot"]})))
        self.last_release_seq = cycle["deal_seq"]

    def spin(self):
        self.report()
        while rclpy.ok():
            rclpy.spin_once(self.d, timeout_sec=0.1)
            if self.pending is None:
                continue
            command, self.pending = self.pending, None
            try:
                player, cycle = self.plan_deal(command)
            except (OSError, ValueError, KeyError) as e:
                self.status(f"waiting: {e}")
                continue
            self.busy = True
            self.status(f"dealing {player}")
            on_open = None if cycle is None else lambda: self.publish_open(cycle)
            try:
                ok = self.d.deal(player, on_open=on_open)
            except Exception as e:
                # no automatic retry: the operator checks the robot and restarts
                self.error = str(e)
                self.status(f"error {e}")
                continue
            finally:
                self.busy = False
            if ok:
                self.next_player = "B" if player == "A" else "A"
                self.status(f"done {player} next={self.next_player}")
            else:
                self.status(f"failed {player}: no card, next={self.next_player}")


# ==========================================
# main
# ==========================================

ABOVES = ["HOME", "PRESS_ABOVE", "PRESS_AWAY", "PICK_ABOVE", "A_ABOVE", "B_ABOVE"]
# poses each command needs (everything else may still be untaught)
NEEDS = {
    "press":   ["HOME", "PRESS_ABOVE", "PRESS_DOWN", "PRESS_AWAY"],
    "pick":    ["HOME", "PICK_ABOVE", "PICK_DOWN"],
    "place_A": ["HOME", "A_ABOVE", "A_DOWN"],
    "place_B": ["HOME", "B_ABOVE", "B_DOWN"],
    "home":    ["HOME"],
}


def needed(mode, arg, full):
    if mode == "action":
        return NEEDS.get(arg, dc.NAMES)
    if mode == "goto":
        return [arg] if arg in dc.NAMES else dc.NAMES
    if mode == "smoke" and not full:
        return ABOVES
    return dc.NAMES                     # check, smoke --full, run


def cmd_check(positions, names=None):
    names = dc.NAMES if names is None else names
    errors, warnings = dc.validate(positions, names)
    for name in names:
        if dc.has(positions, name):
            print(f"  {name:<12} {dc.fmt(positions[name]['joint'])}")
    for w in warnings:
        print("WARN ", w)
    for e in errors:
        print("ERROR", e)
    print("OK" if not errors else f"{len(errors)} error(s): teach_dealer.py로 위치를 저장하세요")
    return not errors


def main():
    ap = argparse.ArgumentParser(description="Halli Galli dealer",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("mode", choices=["check", "smoke", "action", "goto", "run"])
    ap.add_argument("arg", nargs="?", help="action name or pose name")
    ap.add_argument("--full", action="store_true", help="smoke: 실제 누르기/집기/놓기 포함")
    ap.add_argument("--no-gripper", action="store_true", help="그리퍼 명령을 출력만 함")
    ap.add_argument("--no-go", action="store_true",
                    help="동작마다 GO를 묻지 않고 이어서 실행 (카드 확인 질문은 그대로)")
    ap.add_argument("--judge-game-id", help="run: Mac과 브리지에서 지정한 게임 ID")
    ap.add_argument("--judge-url", default="http://127.0.0.1:18011", help="run: 4090 Judge SSH 터널 URL")
    args = ap.parse_args()

    if args.mode == "action" and args.arg not in NEEDS:
        ap.error(f"action: {' | '.join(NEEDS)}")
    if args.mode == "goto" and args.arg not in dc.NAMES:
        ap.error(f"goto: {' | '.join(dc.NAMES)}")
    if args.judge_game_id and args.mode != "run":
        ap.error("--judge-game-id는 run에서 사용합니다.")

    positions = apply_place_rotation(dc.load())
    if PLACE_J6_OFFSET:
        print(f"A/B 위치: joint 6에 {PLACE_J6_OFFSET:+.0f} deg 적용 (그리퍼 회전)")
    if not cmd_check(positions, needed(args.mode, args.arg, args.full)):
        sys.exit(1)
    if args.mode == "check":
        return

    # keep the context alive on Ctrl+C so stop() can still send move_stop
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    confirm = args.mode != "run" and not args.no_go
    if args.no_go and args.mode != "run":
        print("\n*** --no-go: GO 확인 없이 이어서 움직입니다. 비상정지 버튼을 손에 두세요. ***")
    d = Dealer(positions, confirm=confirm, gripper_dry=args.no_gripper)
    try:
        set_autonomous(d)
        at, q = d.locate()
        print(f"\n현재 관절 {dc.fmt(q)}  ->  {at or '저장된 위치 아님'}")

        if args.mode == "goto":
            d.movej(args.arg, check_start=False)
            return

        if args.mode in ("smoke", "run"):
            if at != "HOME":
                raise RuntimeError("HOME에서 시작하세요 (python3 dealer.py goto HOME)")
            # activation moves the fingers: only here, never while holding a card
            if not args.no_gripper:
                d.gripper.init()

        if args.mode == "smoke":
            if args.full:
                for p in PLAYERS:
                    d.deal(p)
            else:
                d.approach_tour()
            print("\nSmoke test 완료")

        elif args.mode == "action":
            if args.arg == "press":
                d.press_until_card()
            elif args.arg == "pick":
                d.pick()
            elif args.arg.startswith("place_"):
                d.place(args.arg[-1])
            else:
                d.home()
            print(f"\n완료: 현재 {d.at}")

        elif args.mode == "run":
            print("\n배분 신호 대기 중: /dealer/deal  (Ctrl+C 종료)")
            Server(d, args.judge_url, args.judge_game_id).spin()

    except KeyboardInterrupt:
        print("\nCtrl+C")
        d.stop()
    except Exception as e:
        print("\n중단:", e)
        print("로봇 컨트롤러 상태를 확인하세요. 자동 재시도는 하지 않습니다.")
    finally:
        d.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
