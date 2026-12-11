"""Run inside the Doosan Lima guest with the team's dealer environment sourced."""
import sys
from math import atan2, cos, degrees, dist, hypot, isfinite, radians, sin, tan
from pathlib import Path
from statistics import median
from time import monotonic, sleep


MAX_FEED_ATTEMPTS = 8
MAX_CORRECTION_ATTEMPTS = 5
TRAVEL_VEL = 80.0
CONTINUOUS_TRAVEL = (110.0, 220.0)
CONTINUOUS_PRESS = (24.0, 48.0)
CARRY_VELOCITIES = (150.0, 150.0, 180.0, 220.0, 220.0, 220.0)
CARRY_ACCELERATION = 300.0
SLOT_APPROACH_START = (-15.88, 423.02, 176.81)
SLOT_ABOVE = (-13.50, 522.80, 132.0, 20.5841, 177.6226, 113.3511)
SLOT_DOWN = (*SLOT_ABOVE[:2], 78.0, *SLOT_ABOVE[3:])
SLOT_BLEND_RADIUS = 8.0
SLOT_APPROACH_SPEED = 32.0
OUTLET_END_SIGN = {"angled_upper": -1, "angled_lower": 1,
                   "angled_ready_upper": -1, "angled_ready_lower": 1}
ANGLED_READY = ("angled_ready_upper", "angled_ready_lower")
ADJUSTABLE_OUTLET = ("short", "very_short", "angled", *OUTLET_END_SIGN)
DIRECT_PICK_OUTLET = ("grippable", "short", *ANGLED_READY)
SHALLOW_GRASP_Z = {"short": 74.0, "very_short": 66.4}
SHALLOW_PICK_COLUMN = (-21.83, 543.85)
ANGLED_PICK_DEGREES = 7.0
ANGLED_RELEASE_RISE = 20.0
PICK_LIFT = (*SLOT_DOWN[:2], SLOT_DOWN[2] + 100.0, *SLOT_DOWN[3:])


def rotate_about_base_y(orientation, angle):
    """Compose a base Y rotation with a Doosan ZYZ orientation."""
    a, b, c = map(radians, orientation)
    t = radians(angle)
    zx, zy, zz = cos(a) * sin(b), sin(a) * sin(b), cos(b)
    xx, xz = cos(a) * cos(b) * cos(c) - sin(a) * sin(c), -sin(b) * cos(c)
    yx, yz = -cos(a) * cos(b) * sin(c) - sin(a) * cos(c), sin(b) * sin(c)
    new_zx, new_zz = cos(t) * zx + sin(t) * zz, -sin(t) * zx + cos(t) * zz
    new_xz = cos(t) * xz - sin(t) * xx
    new_yz = cos(t) * yz - sin(t) * yx
    return tuple(map(degrees, (atan2(zy, new_zx), atan2(hypot(new_zx, zy), new_zz),
                               atan2(new_yz, -new_xz))))


def short_pick_targets(state):
    # The dispenser slit runs along base X. Keep base Y on the measured line
    # from the successful shallow pickup, and finish the lateral move at hover.
    x, y = SHALLOW_PICK_COLUMN
    end = OUTLET_END_SIGN.get(state)
    offsets = (end * 12.0, end * 6.0, 0.0) if end is not None else (0.0, 6.0, -6.0)
    depth_state = "short" if state in ANGLED_READY else state
    depth = SHALLOW_GRASP_Z.get(depth_state, SHALLOW_GRASP_Z["very_short"])
    tilt = (end or 0) * ANGLED_PICK_DEGREES
    orientation = rotate_about_base_y(SLOT_DOWN[3:], tilt) if tilt else SLOT_DOWN[3:]
    return [(x + offset, y, depth, *orientation) for offset in offsets]


def short_pick_lift(grasp, state, height):
    x, y, z, *orientation = grasp
    end = OUTLET_END_SIGN.get(state, 0)
    release = max(0.0, min(height - z, ANGLED_RELEASE_RISE))
    return x + end * release * tan(radians(ANGLED_PICK_DEGREES)), y, height, *orientation


class ShortPickMissed(RuntimeError):
    def __init__(self, outlet):
        super().__init__("짧게 나온 카드 집기 시도 후 공급기 출구가 비었는지 확인하지 못했어요.")
        self.outlet = outlet


def dispense_verified(self, *, retry_staged=False):
    self.movej("PRESS_ABOVE")

    def approach_pick(state):
        self.pickup_state = state
        if state in ADJUSTABLE_OUTLET:
            print(f"[FEED] 남아 있는 돌출부 집기 · {state}", flush=True)
        self.movej("PRESS_AWAY")
        return True

    if retry_staged:
        state = self.inspect("staged", 1)
        if state == "grippable" or state in ADJUSTABLE_OUTLET:
            return approach_pick(state)
        self.feed_failure = "보정이 끝난 카드의 돌출부를 확인하지 못했어요."
        self.feed_wait_state = state
        self.movej("PRESS_AWAY")
        return False

    def correct_card(attempt, state):
        if state == "angled":
            # The older silhouette classifier can see a transient tilt.
            state = self.inspect("recheck", attempt)
        for correction in range(1, MAX_CORRECTION_ATTEMPTS + 1):
            if state in DIRECT_PICK_OUTLET or state not in ADJUSTABLE_OUTLET:
                break
            print(f"[FEED] 카드 위치 보정 · 레버 {correction}/{MAX_CORRECTION_ATTEMPTS}", flush=True)
            self.movej("PRESS_DOWN", slow=True)
            sleep(.4)
            self.movej("PRESS_ABOVE", slow=True)
            state = self.inspect(f"corrected-{correction}", attempt)
        if state == "grippable" or state in ADJUSTABLE_OUTLET:
            return approach_pick(state)
        self.movej("PRESS_AWAY")
        self.feed_failure = "레버 보정 후 카드 돌출부 미확인"
        self.feed_wait_state = state
        return False

    for attempt in range(1, MAX_FEED_ATTEMPTS + 1):
        before = self.inspect("before", attempt)
        if before in DIRECT_PICK_OUTLET:
            print("[FEED] 집기 위치의 카드 확인 · 바로 집기", flush=True)
            return approach_pick(before)
        if before in ADJUSTABLE_OUTLET:
            return correct_card(attempt, before)
        if before != "clear":
            self.feed_failure = "누르기 전 출구 상태 불확실"
            self.feed_wait_state = before
            break
        print(f"[FEED] 한 장 공급 {attempt}/{MAX_FEED_ATTEMPTS}", flush=True)
        self.movej("PRESS_DOWN", slow=True)
        if attempt > 1:
            # Allow the mechanical dispenser to settle at its taught endpoint.
            sleep(min(.2 * (attempt - 1), .6))
        self.movej("PRESS_ABOVE", slow=True)
        verdict = self.inspect("after", attempt)
        if verdict in DIRECT_PICK_OUTLET:
            return approach_pick(verdict)
        if verdict in ADJUSTABLE_OUTLET:
            return correct_card(attempt, verdict)
        if verdict != "clear":
            self.feed_failure = f"{attempt}회째 카드 끝 위치 불확실"
            self.feed_wait_state = verdict
            break
        self.feed_failure = f"{attempt}회 눌렀지만 출구에 카드 없음"
        self.feed_wait_state = "clear"
    self.movej("PRESS_AWAY")
    return False


def run_continuous(arm, commands):
    """Deal from a single ROS session and wait at the lever between cards."""
    print("HALLI_READY", flush=True)
    for command in commands:
        side = command.strip()
        retry_staged = side.startswith("PICK ")
        if retry_staged:
            side = side.removeprefix("PICK ")
        if side not in ("A", "B"):
            raise ValueError(f"Invalid dealer request: {side!r}")
        arm.deal_side = side
        started = monotonic()
        print(f"########## 플레이어 {side}에게 배분 ##########", flush=True)
        has_card = arm.press_until_card(retry_staged=True) if retry_staged else arm.press_until_card()
        if not has_card:
            arm.home()
            return False
        arm.pick()
        started_delivery = monotonic()
        arm.place(side)
        print(f"[DELIVERY] 운반·놓기 {monotonic() - started_delivery:.2f}초", flush=True)
        arm.return_to_lever()
        print(f"[CYCLE] {side} 배분·레버 복귀 {monotonic() - started:.2f}초", flush=True)
        print("HALLI_PLACED", side, flush=True)
    arm.home()
    if arm.locate()[0] != "HOME":
        raise RuntimeError("연속 배분 종료 후 HOME 미복귀")
    print("HALLI_PARKED", flush=True)
    return True


def main(side):
    continuous = side == "--continuous"
    if not continuous and side not in ("A", "B"):
        raise ValueError("Expected A or B")
    sys.path.insert(0, str(Path.cwd()))
    import dealer
    from dsr_msgs2.srv import (
        CheckMotion, DrlStart, GetDrlState, GetRobotMode, GetRobotState, GetToolForce,
        MoveBlending, MoveLine, ReadDataRt,
    )
    from gripper import DRL_STOP, ROBOT_SYSTEM
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray

    class CameraDealer(dealer.Dealer):
        press_until_card = dispense_verified

        def movej(self, name, slow=False, check_start=True):
            if check_start and not self.confirm and self.at is not None:
                target = self.pos[name]["joint"]
                # Treat sub-resolution differences between taught waypoints as
                # the same destination only after checking encoder feedback.
                if dealer.dc.max_diff(self.pos[self.at]["joint"], target) <= .01:
                    joints = self._check_start()
                    if dealer.dc.max_diff(joints, target) <= dealer.TARGET_TOL:
                        print(f"[MOVE] {self.at} -> {name} · 도착 위치 동일", flush=True)
                        self.at = name
                        return
            if continuous and self.at == "PICK_LIFT" and name in ("A_ABOVE", "B_ABOVE"):
                return self.move_card_to_tray(name)
            if continuous and self.at in ("A_ABOVE", "B_ABOVE") and name == "PRESS_AWAY":
                previous = dealer.TRAVEL_VEL, dealer.TRAVEL_ACC
                dealer.TRAVEL_VEL, dealer.TRAVEL_ACC = CONTINUOUS_TRAVEL
                try:
                    return super().movej(name, slow=slow, check_start=check_start)
                finally:
                    dealer.TRAVEL_VEL, dealer.TRAVEL_ACC = previous
            return super().movej(name, slow=slow, check_start=check_start)

        def move_card_to_tray(self, name):
            self._check_start()
            target = dealer.check_joint(self.pos[name]["joint"])
            script = (f"movej({target!r}, vel={list(CARRY_VELOCITIES)!r}, "
                      f"acc={CARRY_ACCELERATION!r})\n")
            peak = [0.0] * 6
            started = monotonic()
            print(f"[MOVE] PICK_LIFT -> {name} · 축별 속도 {list(CARRY_VELOCITIES)} °/s", flush=True)
            self.at = None
            try:
                result = self.srv(DrlStart, "/drl/drl_start",
                                  DrlStart.Request(robot_system=ROBOT_SYSTEM, code=script), timeout=4.0)
                if not result.success:
                    raise RuntimeError("두산이 카드 운반 명령을 거부했어요.")
                while monotonic() - started < 18.0:
                    data = self.srv(ReadDataRt, "/realtime/read_data_rt", ReadDataRt.Request(), timeout=.6).data
                    actual = data.actual_joint_velocity
                    if len(actual) == 6 and all(map(isfinite, actual)):
                        peak = [max(old, abs(now)) for old, now in zip(peak, actual)]
                    if dealer.dc.max_diff(self.get_joints(), target) <= dealer.TARGET_TOL:
                        motion = self.srv(CheckMotion, "/motion/check_motion", CheckMotion.Request(), timeout=.6)
                        drl = self.srv(GetDrlState, "/drl/get_drl_state", GetDrlState.Request(), timeout=.6)
                        if motion.success and motion.status == 0 and drl.drl_state == DRL_STOP:
                            self.at = name
                            print(f"[DELIVERY] {monotonic() - started:.2f}초 · 축별 실측 최고 "
                                  f"{[round(value, 1) for value in peak]} °/s", flush=True)
                            return
                    sleep(.025)
                raise RuntimeError(f"{name} 운반 완료를 관절 피드백으로 확인하지 못했어요.")
            except (RuntimeError, TimeoutError):
                self.stop()
                raise

        def pick(self):
            started = monotonic()
            if self.pickup_state in ADJUSTABLE_OUTLET:
                self.pick_short_card()
            else:
                self.gripper.half_open()
                self.approach_slot()
                self.gripper.close()
                self.pick_rise(15.0, 15.0, "SLOT_CLEAR", guarded=True)
                self.pick_rise(85.0, 95.0 if continuous else 50.0, "PICK_LIFT")
            print(f"[PICK] 집기 시작부터 추출까지 {monotonic() - started:.2f}초", flush=True)

        def pick_short_card(self):
            state = self.pickup_state
            for attempt, grasp in enumerate(short_pick_targets(state), 1):
                x, y, z, *orientation = grasp
                print(f"[PICK] 수직 집기 {attempt} · X={x:.1f}, Y={y:.1f}, Z={z:.1f} mm", flush=True)
                if state in OUTLET_END_SIGN:
                    self.gripper.half_open()
                else:
                    self.gripper.open()
                hover = (x, y, SLOT_ABOVE[2], *orientation)
                self.pick_line(hover, 30.0, "SLOT_HOVER")
                descent_end = (x, y, SLOT_DOWN[2], *orientation)
                self.pick_line(descent_end, 15.0, "SLOT_DOWN", guarded=True)
                if z < SLOT_DOWN[2]:
                    self.pick_line(grasp, 6.0, "SLOT_SHALLOW", guarded=True)
                self.gripper.close()
                self.pick_line(short_pick_lift(grasp, state, z + 5.0), 3.5, "SLOT_PROBE", guarded=True)
                first_lift = z + ANGLED_RELEASE_RISE if state in OUTLET_END_SIGN else 92.0
                for index, height in enumerate((first_lift, 124.0, 156.0, PICK_LIFT[2]), 1):
                    self.pick_line(short_pick_lift(grasp, state, height), 14.0,
                                   f"SLOT_LIFT_{index}", guarded=True)
                self.pick_line(PICK_LIFT, 30.0, "PICK_LIFT")
                outlet = self.inspect("extracted", attempt)
                if outlet == "clear":
                    return
                new_direction = OUTLET_END_SIGN.get(outlet)
                if outlet not in ADJUSTABLE_OUTLET or (new_direction is not None
                                                       and new_direction != OUTLET_END_SIGN.get(state)):
                    break
            self.home()
            if self.locate()[0] != "HOME":
                raise RuntimeError("집기 시험 뒤 HOME 미복귀")
            raise ShortPickMissed(outlet)

        def return_to_lever(self):
            # The joint path straight to PRESS_ABOVE dips near the dispenser.
            # PRESS_AWAY clears it before following the taught lever approach.
            self.movej("PRESS_AWAY")
            self.movej("PRESS_ABOVE")

        def approach_slot(self):
            self._check_start()
            tcp = self.get_tcp()
            if self.at != "PRESS_AWAY" or tcp is None or dist(tcp[:3], SLOT_APPROACH_START) > 2.5:
                raise RuntimeError("슬롯 연속 접근의 시작 자세를 확인하지 못했어요.")
            speed = 48.0 if continuous else SLOT_APPROACH_SPEED
            dealer.check_speed(speed, 2.0 * speed, linear=True)
            # LINE to the hover, then LINE along the slot axis. The controller
            # rounds the corner at hover height and ends at the exact grip pose.
            segments = [Float64MultiArray(data=[*pose, *([0.0] * 6), 0.0, SLOT_BLEND_RADIUS])
                        for pose in (SLOT_ABOVE, SLOT_DOWN)]
            request = MoveBlending.Request(segment=segments, pos_cnt=len(segments), vel=[speed, 40.0],
                                           acc=[2.0 * speed, 80.0], time=0.0, ref=0, mode=0, sync_type=1)
            started = monotonic()
            self.at = None
            before_bend = None
            bend_speeds = []
            reference = []
            baseline = None
            force_samples = 0
            try:
                result = self.srv(MoveBlending, "/motion/move_blending", request, timeout=3.0)
                if not result.success:
                    raise RuntimeError("두산이 연속 집기 경로를 거부했어요.")
                while monotonic() - started < 13.0:
                    tcp = self.get_tcp()
                    now = monotonic()
                    if tcp is None or tcp[2] < SLOT_DOWN[2] - .8:
                        raise RuntimeError("슬롯 접근 중 위치 피드백이 범위를 벗어났어요.")
                    if 120.0 <= tcp[2] <= 140.0:
                        if before_bend is not None:
                            earlier, xyz = before_bend
                            bend_speeds.append(dist(tcp[:3], xyz) / (now - earlier))
                        before_bend = (now, tcp[:3])
                    if tcp[2] <= 120.0:
                        if dist(tcp[:2], SLOT_DOWN[:2]) > .8:
                            raise RuntimeError("슬롯 하강 중 수평 위치가 벗어났어요.")
                        force = self.read_pick_force()
                        if tcp[2] >= 108.0:
                            reference.append(force)
                        else:
                            if baseline is None:
                                if len(reference) < 3:
                                    raise RuntimeError("슬롯 하강의 힘 기준값이 부족해요.")
                                baseline = tuple(median(axis) for axis in zip(*reference))
                            change = dist(force, baseline)
                            force_samples = force_samples + 1 if change > 7.0 else 0
                            if change > 14.0 or force_samples >= 2:
                                raise RuntimeError("슬롯 하강 중 힘 변화가 감지됐어요.")
                    if self.pick_arrived(tcp, SLOT_DOWN, "SLOT_DOWN"):
                        elapsed = monotonic() - started
                        print(f"[PICK] 공급기 옆에서 슬롯까지 연속 접근 {elapsed:.2f}초", flush=True)
                        if bend_speeds:
                            print(f"[PICK] 슬롯 위 방향 전환 중 샘플 최저 TCP 속도 "
                                  f"{min(bend_speeds):.1f}mm/s ({len(bend_speeds)}회)", flush=True)
                        return
                    sleep(.025)
                raise RuntimeError("연속 집기의 도착을 확인하지 못했어요.")
            except (RuntimeError, TimeoutError):
                self.stop()
                raise

        def pick_rise(self, rise, speed, name, guarded=False):
            tcp = self.get_tcp()
            if tcp is None:
                raise RuntimeError("집기 TCP 위치를 읽지 못했어요.")
            target = [*tcp[:2], tcp[2] + rise, *tcp[3:]]
            self.pick_line(target, speed, name, guarded=guarded)

        def read_pick_force(self):
            reply = self.srv(GetToolForce, "/aux_control/get_tool_force",
                             GetToolForce.Request(ref=0), timeout=.45)
            value = reply.tool_force[:3]
            if not reply.success or len(value) != 3 or not all(map(isfinite, value)):
                raise RuntimeError("집기 중 힘 센서를 읽지 못했어요.")
            return value

        def pick_arrived(self, tcp, target, name):
            if tcp is None or max(abs(a - b) for a, b in zip(tcp[:3], target[:3])) > .6:
                return False
            motion = self.srv(CheckMotion, "/motion/check_motion",
                              CheckMotion.Request(), timeout=.45)
            if not motion.success or motion.status != 0:
                return False
            self.pos[name] = {"joint": self.get_joints()}
            self.at = name
            return True

        def pick_line(self, target, speed, name, guarded=False):
            self._check_start()
            dealer.check_speed(speed, 2.0 * speed, linear=True)
            if guarded:
                origin = self.get_tcp()
                if origin is None or abs(target[2] - origin[2]) < 1.0:
                    raise RuntimeError("힘을 감시할 집기 구간의 시작 자세를 확인하지 못했어요.")
                sleep(.4)
                readings = [self.read_pick_force() for _ in range(5)]
                baseline = tuple(median(axis) for axis in zip(*readings))
            request = MoveLine.Request(pos=list(target), vel=[speed] * 2, acc=[2.0 * speed] * 2,
                                       time=0.0, radius=0.0, ref=0, mode=0, blend_type=0,
                                       sync_type=int(guarded))
            self.at = None
            try:
                response = self.srv(MoveLine, "/motion/move_line", request, timeout=12.0)
                if not response.success:
                    raise RuntimeError(f"{name} 직선 이동에 실패했어요.")
                deadline = monotonic() + (8.0 if guarded else 2.0)
                force_samples = 0
                while monotonic() < deadline:
                    if guarded:
                        change = dist(self.read_pick_force(), baseline)
                        force_samples = force_samples + 1 if change > 7.0 else 0
                        if change > 14.0 or force_samples >= 2:
                            raise RuntimeError("슬롯 수직 이동 중 힘 변화가 감지됐어요.")
                    tcp = self.get_tcp()
                    if guarded:
                        if tcp is None:
                            raise RuntimeError("힘을 감시하는 중 집게 위치를 읽지 못했어요.")
                        ratio = (tcp[2] - origin[2]) / (target[2] - origin[2])
                        expected = tuple(a + max(0.0, min(1.0, ratio)) * (b - a)
                                         for a, b in zip(origin[:2], target[:2]))
                        if dist(tcp[:2], expected) > .8 or min(origin[2], target[2]) - .8 > tcp[2]:
                            raise RuntimeError("집게가 지정한 추출 경로를 벗어났어요.")
                    if self.pick_arrived(tcp, target, name):
                        return
                    sleep(.025)
                raise RuntimeError(f"{name} 도착을 확인하지 못했어요.")
            except (RuntimeError, TimeoutError):
                self.stop()
                raise

        def inspect(self, stage, attempt):
            # Match fresh camera evidence with encoder feedback at the inspection pose.
            self._check_start()
            nonce = f"{self.deal_side}-{stage}-{attempt}"
            print(f"HALLI_INSPECT {nonce}", flush=True)
            reply = sys.stdin.readline().strip().split()
            if (len(reply) != 2 or reply[0] != nonce
                    or reply[1] not in ("clear", "grippable", "unknown", *ADJUSTABLE_OUTLET)):
                return "unknown"
            self._check_start()
            return reply[1]

    positions = dealer.apply_place_rotation(dealer.dc.load())
    if not dealer.cmd_check(positions, dealer.dc.NAMES):
        raise RuntimeError("Invalid dealer positions")
    dealer.check_speed(TRAVEL_VEL, dealer.TRAVEL_ACC)
    dealer.TRAVEL_VEL = TRAVEL_VEL
    if continuous:
        dealer.check_speed(*CONTINUOUS_TRAVEL)
        dealer.check_speed(*CONTINUOUS_PRESS)
        dealer.SLOW_VEL, dealer.SLOW_ACC = CONTINUOUS_PRESS
    dealer.MAX_PRESS = 1
    dealer.rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    arm_type = CameraDealer if continuous or "--verified-feed" in sys.argv[2:] else dealer.Dealer
    arm = arm_type(positions, confirm=False, gripper_dry=False)
    if not continuous and arm_type is CameraDealer:
        arm.deal_side = side
    try:
        if arm.locate()[0] != "HOME":
            raise RuntimeError("Dealer must start at HOME")
        mode = arm.srv(GetRobotMode, "/system/get_robot_mode", GetRobotMode.Request())
        if not mode.success or (mode.robot_mode != 1 and not dealer.set_autonomous(arm)):
            raise RuntimeError("두산 자동 운전 모드 전환 실패")
        state = arm.srv(GetRobotState, "/system/get_robot_state", GetRobotState.Request())
        if not state.success or state.robot_state != 1:
            raise RuntimeError(f"집게 초기화 전 두산 대기 상태 미확인 (상태 {state.robot_state})")
        arm.gripper.init()
        if continuous and run_continuous(arm, sys.stdin):
            return
        placed = False if continuous else arm.deal(side)
        if arm.locate()[0] != "HOME":
            raise RuntimeError("배분 후 HOME 미복귀")
        if not placed:
            # deal() returns False only before pick(), after retreating to HOME.
            if arm_type is CameraDealer:
                print("HALLI_NO_PLACEMENT", getattr(arm, "feed_wait_state", "unknown"), flush=True)
            raise RuntimeError(getattr(arm, "feed_failure", "카드 미배출") + " · HOME 복귀")
    except ShortPickMissed as exc:
        print("HALLI_NO_PLACEMENT", exc.outlet, flush=True)
        raise
    except (KeyboardInterrupt, TimeoutError):
        arm.stop()
        raise
    finally:
        arm.destroy_node()
        dealer.rclpy.try_shutdown()


if __name__ == "__main__":
    main(sys.argv[1])
