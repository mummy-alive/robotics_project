"""Run inside the Doosan Lima guest with the team's dealer environment sourced."""
import json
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
# Joint speed ratings at rated load, in J1..J6 order (Doosan M0609).
M0609_DEG_S = (150.0, 150.0, 180.0, 225.0, 225.0, 225.0)
FAST_ROTATION_DEG_S = 220.0
FAST_JOINT_SPEEDS = tuple(min(FAST_ROTATION_DEG_S, limit) for limit in M0609_DEG_S)
SLOT_APPROACH_START = (-15.88, 423.02, 176.81)
SLOT_ABOVE = (-13.50, 522.80, 132.0, 20.5841, 177.6226, 113.3511)
SLOT_DOWN = (*SLOT_ABOVE[:2], 78.0, *SLOT_ABOVE[3:])
SLOT_BLEND_RADIUS = 8.0
SLOT_APPROACH_SPEED = 32.0
OUTLET_END_SIGN = {"angled_upper": -1, "angled_lower": 1,
                   "angled_ready_upper": -1, "angled_ready_lower": 1}
ANGLED_READY = ("angled_ready_upper", "angled_ready_lower")
ADJUSTABLE_OUTLET = ("short", "very_short", "needs_correction", "angled", *OUTLET_END_SIGN)
DIRECT_PICK_OUTLET = ("grippable", *ANGLED_READY)
CORRECTED_PICK_OUTLET = (*DIRECT_PICK_OUTLET, "short")
STAGED_PICK_OUTLET = (*CORRECTED_PICK_OUTLET, "very_short")
OUTLET_STATES = ("clear", "grippable", "unknown", *ADJUSTABLE_OUTLET)
LEVEL_UPPER = "level_upper"


def validate_poses(poses):
    """Only opt-in taught poses for this feeder. Receive indices, never TCPs, per frame."""
    if not isinstance(poses, list) or not poses:
        raise ValueError("집기 자세 목록이 비어 있어요.")
    for pose in poses:
        if (not isinstance(pose, dict) or pose.get("verified") is not True
                or pose.get("state") not in tuple(OUTLET_END_SIGN)):
            raise ValueError("검증된 기울임 집기 자세가 필요해요.")
        for key in ("slope","peak_row","width_px"):
            pair = pose.get(key)
            if (not isinstance(pair,list) or len(pair)!=2 or
                    not all(type(n) in (int,float) and isfinite(n) for n in pair) or pair[0]>pair[1]):
                raise ValueError(f"잘못된 상단 영상 범위 · {key}")
        for key in ("base_y_deg","dx_mm","z_mm","lift_dx_mm"):
            n = pose.get(key)
            if type(n) not in (int,float) or not isfinite(n):
                raise ValueError(f"집기 자세 값 오류 · {key}")
        if (not 0 < abs(pose["base_y_deg"]) < 90 or
                not 0 <= pose["dx_mm"] * OUTLET_END_SIGN[pose["state"]] <= 12 or
                not FAST_GRASP_Z["very_short"] <= pose["z_mm"] <= FAST_SLOT_DOWN[2]-1 or
                abs(pose["dx_mm"] + pose["lift_dx_mm"]) >
                12 + ANGLED_RELEASE_RISE*tan(radians(ANGLED_PICK_DEGREES))):
            raise ValueError("기존 공급기 집기 영역 밖의 자세예요.")
    return poses


def pose_index(state):
    if isinstance(state,str) and state.startswith("tilt_"):
        number = state[5:]
        if number.isascii() and number.isdecimal() and len(number)<=6:
            return int(number)
    return None


def inspection_reply(nonce, state):
    """Shared by the camera bridge and the standalone Lima script."""
    if nonce.startswith("A-corner-adaptive-turn-") and state==LEVEL_UPPER:
        return state
    if "-corner-" in nonce:
        return "stable" if state == "stable" else "unknown"
    if "-probe-" in nonce:
        return "stable" if state == "stable" else "unknown"
    if "-picked-clear-" in nonce:
        return "clear" if state == "clear" else "unknown"
    if state == LEVEL_UPPER and any(f"-{s}-" in nonce for s in
                                    ("before", "after", "corrected", "staged", "recheck")):
        return state
    if pose_index(state) is not None and "-extracted-" not in nonce:
        return state
    return state if state in OUTLET_STATES else "unknown"


# Keep the measured fast-batch geometry separate from the game's taught profile.
FAST_SLOT_ABOVE = (-7.50, 522.50, *SLOT_ABOVE[2:])
FAST_SLOT_DOWN = (*FAST_SLOT_ABOVE[:2], 79.0, *FAST_SLOT_ABOVE[3:])
FAST_GRASP_Z = {"grippable": 73.0, "short": 73.0, "very_short": 71.0}
FAST_PICK_LIFT = (*FAST_SLOT_DOWN[:2], FAST_SLOT_DOWN[2] + 100.0, *FAST_SLOT_DOWN[3:])
FAST_PICK_SCALE = 2.0  # Keep extraction rates independent of descent.
FAST_APPROACH_MM_S = 125.0
RESUME_DESCENT_MM_S = 20.0
FAST_DESCENT_SCALE = 2.2
FAST_CLEAR_MM_S = 18.0 * FAST_PICK_SCALE
FAST_LIFT_MM_S = 114.0 * FAST_PICK_SCALE
# Upper physical B is controller A. Absolute base TCP at the verified drop
# on 2026-12-17 (mm, ZYZ degrees), including the entire height adjustment.
FAST_UPPER_B_TCP = (-92.862045, 723.571045, 132.623550, 80.481529, 176.953186, -8.368428)
# Lower physical A is controller B. Keep its taught pose and original offsets.
FAST_LOWER_A_DX = 3.0
FAST_LOWER_A_DZ = 20.0
# Controller A is physical B. Verified joint solutions at the two carry endpoints.
RELEASE_JOINTS = {
    "A": (97.24877, 61.03673, 14.24176, -.75396, 101.80193, 8.13647),
    "B": (88.00087, 60.49942, 14.67431, -.68606, 101.82143, -1.15473),
}


DIRECT_JOINTS = {
    "A": (97.38545, 60.98826, 14.45679, -1.34167, 99.72078, 8.16564),
    "B": (88.24472, 60.45440, 14.88405, -1.22802, 99.72906, -1.01052),
}

# Physical B (controller A), base X +3 degrees at unchanged +10 mm TCP.
TRIAL_B_ORIENTATION = (84.015700,171.979172,-4.812364)
TRIAL_B_JOINTS = (97.565048,54.930653,26.635227,-1.732607,90.630936,8.499041)


def direct_release(side, taught):
    # Base Y from the original successful poses. Doosan ZYZ middle
    # angle decreases 2 degrees so the wrist can reach at unchanged Z.
    target = release_target(side, taught)
    target[1] += 10.
    target[4] -= 2.
    return target


def direct_release_plan(side, taught, pitch_b=False):
    target = direct_release(side, taught)
    if pitch_b and side == "A":
        target[3:] = TRIAL_B_ORIENTATION
        return target, TRIAL_B_JOINTS
    return target, DIRECT_JOINTS[side]


RELEASE_TOL_MM = 0.5
RELEASE_TOL_DEG = 0.5
# Keep the previous acceleration for each segment, especially lever contact.
FAST_RETURN_ACC = 240.0
FAST_TRAVEL_ACC = CONTINUOUS_TRAVEL[1]
FAST_PRESS_ACC = CONTINUOUS_PRESS[1]
SHALLOW_GRASP_Z = {"short": 74.0, "very_short": 66.4}
SHALLOW_PICK_COLUMN = (-21.83, 543.85)
ANGLED_PICK_DEGREES = 7.0
ANGLED_RELEASE_RISE = 20.0
PICK_LIFT = (*SLOT_DOWN[:2], SLOT_DOWN[2] + 100.0, *SLOT_DOWN[3:])


def check_joint_rates(speeds, accel):
    if (len(speeds) != 6 or any(not 0 < v <= limit for v, limit in zip(speeds, M0609_DEG_S))
            or not 0 < accel <= CARRY_ACCELERATION):
        raise ValueError("M0609 축별 속도 또는 가속도 설정 오류")


def dealer_joint_rates(speeds, accel, limits):
    """Apply the installed dealer limits to every DRL joint move, including amovej."""
    check_joint_rates(speeds, accel)
    vmax, amax = limits.MAX_VEL_J, limits.MAX_ACC_J
    if not all(isfinite(x) and x > 0 for x in (vmax, amax)):
        raise ValueError("두산 딜러의 관절 속도 또는 가속도 한도를 읽을 수 없어요.")
    effective = tuple(min(v, vmax) for v in speeds)
    accel = min(accel, amax)
    for v in effective:
        limits.check_speed(v, accel)
    return effective, accel


def joint_program(target, speeds, accel, *, jaw_command=None, release_first=False):
    """Build the same per-joint DRL motion for travel with and without jaw I/O."""
    check_joint_rates(speeds, accel)
    args = f"{target!r}, vel={list(speeds)!r}, acc={accel!r}"
    if jaw_command is None:
        return f"movej({args})\n"
    serial, end_wait = jaw_command.rsplit("\nwait(", 1)
    if not end_wait.endswith(")\n"):
        raise RuntimeError("그리퍼 명령의 대기 형식이 바뀌었어요.")
    motion = f"amovej({args})\n"
    jaw = serial + ("\nwait(0.25)\n" if release_first else "\nwait(0.35)\n")
    return (jaw + motion if release_first else motion + jaw) + "mwait(0)\n"


def line_rates(name, speed, *, fast, nojudge):
    """MoveLine takes [mm/s, deg/s]. Only pre-grasp rotation changes."""
    angular = speed / FAST_PICK_SCALE if fast else speed
    angular_acc = 2.0 * angular
    if fast and name == "SLOT_HOVER":
        angular_acc = min(angular_acc, 96.0)
    if fast and name in ("SLOT_HOVER", "SLOT_DOWN", "SLOT_SHALLOW"):
        angular = FAST_ROTATION_DEG_S
    accel = 2.0 * speed
    if name == "SLOT_DOWN" and nojudge:
        accel = min(accel, 110.0)
    return [speed, angular], [accel, angular_acc]


def release_target(side, taught):
    if len(taught) != 6 or not all(map(isfinite, taught)):
        raise ValueError("릴리즈 기준 좌표 오류")
    if side == "A":
        return list(FAST_UPPER_B_TCP)
    if side != "B":
        raise ValueError(f"알 수 없는 트레이 코드 {side}")
    target = list(taught)
    target[0] += FAST_LOWER_A_DX
    target[2] += FAST_LOWER_A_DZ
    return target


def release_matches(actual, target):
    if any(p is None or len(p) != 6 or not all(map(isfinite, p)) for p in (actual, target)):
        return False
    return (dist(actual[:3], target[:3]) <= RELEASE_TOL_MM
            and all(abs((a - b + 180) % 360 - 180) <= RELEASE_TOL_DEG
                    for a, b in zip(actual[3:], target[3:])))


def slot_descent_pose_matches(tcp):
    if tcp is None or len(tcp) != 6 or not all(map(isfinite, tcp)):
        return False
    if (not FAST_GRASP_Z["grippable"] + 1 < tcp[2] <= FAST_SLOT_ABOVE[2]
            or dist(tcp[:2], FAST_SLOT_ABOVE[:2]) > RELEASE_TOL_MM):
        return False

    return rotation_matches(tcp, FAST_SLOT_ABOVE)


def rotation_matches(tcp, target, tolerance=RELEASE_TOL_DEG):
    def quaternion(orientation):
        a, b, c = map(radians, orientation)
        half_sum, half_difference = (a + c) / 2, (a - c) / 2
        return (cos(b/2) * cos(half_sum), -sin(b/2) * sin(half_difference),
                sin(b/2) * cos(half_difference), cos(b/2) * sin(half_sum))

    # Near the downward pose, two ZYZ angles can drift together while the
    # gripper barely rotates. Bound the physical rotation including jaw roll.
    actual = quaternion(tcp[3:])
    expected = quaternion(target[3:])
    chord = min(dist(actual, expected), dist(actual, tuple(-x for x in expected)))
    return chord <= 2 * sin(radians(tolerance) / 4)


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


def tilt_matches(tcp, target):
    """Compare the tool axis, independent of ZYZ wrap near the downward pose."""
    def axis(pose):
        a, b = map(radians, pose[3:5])
        return cos(a) * sin(b), sin(a) * sin(b), cos(b)

    return (tcp is not None and len(tcp) == 6 and all(map(isfinite, tcp))
            and dist(axis(tcp), axis(target)) <= 2 * sin(radians(.5)))


def short_pick_targets(state, *, fast=False):
    # The dispenser slit runs along base X. Keep base Y on the measured line
    # from the successful shallow pickup, and finish the lateral move at hover.
    x, y = FAST_SLOT_ABOVE[:2] if fast else SHALLOW_PICK_COLUMN
    end = OUTLET_END_SIGN.get(state)
    offsets = (end * 12.0, end * 6.0, 0.0) if end is not None else (0.0, 6.0, -6.0)
    depth_state = "short" if state in ANGLED_READY else state
    depths = FAST_GRASP_Z if fast else SHALLOW_GRASP_Z
    depth = depths.get(depth_state, depths["very_short"])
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
        super().__init__("카드 추출을 확인하지 못해 운반을 보류했어요.")
        self.outlet = outlet


def dispense_verified(self, *, retry_staged=False, fast=False):
    """Use the same feed decisions at the lever and from the fast camera pose."""
    self.pickup_state = None
    self.taught_pick = None
    self.movej("PRESS_AWAY" if fast else "PRESS_ABOVE")

    def press(correction=False, attempt=1):
        if fast:
            self.approach_lever()
        self.movej("PRESS_DOWN", slow=True)
        if correction and not fast:
            sleep(.4)
        elif attempt > 1 and not fast:
            sleep(min(.2 * (attempt - 1), .6))
        self.movej("PRESS_ABOVE", slow=True)
        if fast:
            self.prepare_outlet_approach()

    def finish(state, allowed):
        if state == LEVEL_UPPER and fast and getattr(self, "level_upper", False) is True:
            self.pickup_state = state
            print("[FEED] 상단 모서리 정렬 후 중앙 집기", flush=True)
            return True
        index = pose_index(state)
        if index is not None:
            poses = getattr(self, "tilt_poses", ())
            if fast and index < len(poses):
                self.taught_pick = poses[index]
                state = "angled_ready_" + self.taught_pick["state"].split("_")[-1]
            else:
                state = "unknown"
        if not fast:
            self.movej("PRESS_AWAY")
        if state not in allowed:
            self.feed_failure = f"공급기 출구 판정으로 집기 보류 · {state}"
            self.feed_wait_state = state
            return False
        self.pickup_state = state
        print(f"[FEED] 집기 선택 · {state}", flush=True)
        return True

    def no_repress(state):
        # A submerged tip must never result in a second lever stroke in nojudge.
        return (fast and getattr(self,"level_upper",False) is True
                and state in ("angled","angled_upper","angled_lower"))

    if retry_staged:
        return finish(self.inspect("staged", 1), STAGED_PICK_OUTLET)

    for attempt in range(1, MAX_FEED_ATTEMPTS + 1):
        state = self.inspect("before", attempt)
        if state == "clear":
            print(f"[FEED] 한 장 공급 {attempt}/{MAX_FEED_ATTEMPTS}", flush=True)
            press(attempt=attempt)
            state = self.inspect("after", attempt)
            if state == "clear":
                continue
        if state == "angled":
            state = self.inspect("recheck", attempt)
        if no_repress(state) or state in DIRECT_PICK_OUTLET or state not in ADJUSTABLE_OUTLET:
            return finish(state, DIRECT_PICK_OUTLET)
        # A short card gets one correction before its first direct pick.
        # Re-evaluate BOTH the state and direction after every lever stroke.
        for correction in range(1, MAX_CORRECTION_ATTEMPTS + 1):
            print(f"[FEED] 카드 위치 보정 · 레버 {correction}/{MAX_CORRECTION_ATTEMPTS}", flush=True)
            press(correction=True)
            state = self.inspect(f"corrected-{correction}", attempt)
            if no_repress(state) or state in CORRECTED_PICK_OUTLET or state not in ADJUSTABLE_OUTLET:
                return finish(state, CORRECTED_PICK_OUTLET)
        return finish(state, STAGED_PICK_OUTLET)
    return finish("clear", ())


def fast_slot_approach(arm):
    # At 2x speed the blended turn still had lateral motion below Z=120.
    # Stop on the slot axis before beginning the force-monitored descent.
    start = monotonic()
    arm.pick_line(FAST_SLOT_ABOVE, FAST_APPROACH_MM_S, "SLOT_HOVER")
    target = (*FAST_SLOT_ABOVE[:2], FAST_GRASP_Z["grippable"], *FAST_SLOT_ABOVE[3:])
    arm.pick_line(target, FAST_APPROACH_MM_S, "SLOT_DOWN", guarded=True)
    print(f"[PICK] 슬롯 정렬 및 하강 {monotonic() - start:.2f}초", flush=True)


# Base X, Z, rotation around base Y. Y stays on the feeder line.
# Recorded 2026-12-18, corner-3b_fzcqb and corner-wtyq9rn_. Preserve the
# constant-height slide that unloaded the right edge of the blue cover.
CORNER_DIP = ((-39.75,80.4,-4), (-40.4,78.8,-8), (-40.4,76.8,-8))
CORNER_SLIDE = ((-42.4,76.8,-10), (-44.4,76.8,-10), (-46.4,76.8,-12))
CORNER_RISE = ((-47.5,77.8,-17), (-48.,80.,-20), (-48.,84.,-23), (-48.,88.,-24))
CORNER_RETURN = ((-42.,132.,-19), (-36.,132.,-14), (-30.,132.,-9),
                 (-24.,132.,-4), (-17.,132.,0))
CENTER_LIFT = (-17.,522.5,179.,*SLOT_ABOVE[3:])
CENTER_JOINTS = (92.643,22.029,74.473,-2.224,82.764,-174.493)


def corner_pose(x, z, angle):
    return (x, FAST_SLOT_ABOVE[1], z, *rotate_about_base_y(SLOT_ABOVE[3:],angle))


def corner_trace_line(stage, samples, arrived):
    """Serialize only after the guarded move finishes or a stop is requested."""
    return "HALLI_CORNER_TRACE "+json.dumps(
        dict(stage=stage,arrived=arrived,samples=samples),
        separators=(",",":"),allow_nan=False)


def corner_path_matches(origin, target, tcp):
    """Projection works on the level slide as well as the dip and ascent."""
    if any(p is None or len(p)!=6 or not all(map(isfinite,p)) for p in (origin,target,tcp)):
        return False
    step = [b-a for a,b in zip(origin[:3],target[:3])]
    length2 = sum(x*x for x in step)
    if length2 < .01:
        return False
    fraction = sum((tcp[i]-origin[i])*step[i] for i in range(3))/length2
    expected = [origin[i]+max(0., min(1.,fraction))*step[i] for i in range(3)]
    return (dist(tcp[:3],expected) <= .8 and rotation_matches(tcp,origin,6.)
            and rotation_matches(tcp,target,6.))


def fixed_wrist_matches(origin, target, tcp):
    if any(p is None or len(p)!=6 or not all(map(isfinite,p)) for p in (origin,target,tcp)):
        return False
    return (dist(origin[:3],target[:3])<.001 and dist(origin[:3],tcp[:3])<=.30
            and rotation_matches(origin,target,1.01)
            and rotation_matches(origin,tcp,1.2) and rotation_matches(target,tcp,1.2))


def downward_bounds(samples):
    """Return a range on the signed vertical load, including sample variation."""
    vertical = [float(s[2]) for s in samples]
    if not vertical or not all(map(isfinite,vertical)):
        raise RuntimeError("수직 힘 표본 부족")
    return min(vertical),max(vertical)


def hold_z_trial(arm, *, resume_approach=False, resume_grasp=False):
    """One card at PRESS_AWAY. Only the explicit trial command enables this path."""
    def inspect(stage, step):
        if arm.inspect("corner-holdz-"+stage,step) != "stable":
            raise ShortPickMissed("unknown")

    def step(pose, speed, angle, name, step_number):
        arm.corner_line(corner_pose(*pose),speed,angle,"CORNER_HOLDZ_"+name)
        inspect(name,step_number)

    arm.deal_side = "A"
    if resume_grasp:
        if arm.at!="HOLDZ_GRASP":
            raise RuntimeError("파지 후 회전 재개 위치 불일치")
        inspect("held",1)
        hold_z_rotate(arm,inspect,(2.1404,2.2046))
        return
    if resume_approach:
        if arm.at!="HOLDZ_PAUSE":
            raise RuntimeError("하강 재개 위치 불일치")
        inspect("resume",1)
    else:
        if arm.at!="PRESS_AWAY":
            raise RuntimeError("시험 시작 위치 불일치")
        inspect("start",1)
        arm.gripper.half_open()
        arm.pick_line(FAST_SLOT_ABOVE,38.,"HOLDZ_HOVER")
        step((-39.,132.,0.),6.,2.,"ABOVE",1)
    step((-39.,108.,0.),4.,2.,"APPROACH",1)
    step((-39.,94.,0.),4.,2.,"APPROACH",2)
    step((-39.,86.,0.),3.,2.,"APPROACH",3)
    step((-39.,82.,0.),2.,2.,"GRASP",1)
    unloaded = downward_bounds(arm.quiet_corner_wrench())
    arm.gripper.close()
    inspect("closed",1)
    for i,pose in enumerate((*CORNER_DIP,*CORNER_SLIDE[:2]),1):
        step(pose,2.,2.,"DIP_SLIDE",i)
    hold_z_rotate(arm,inspect,unloaded)


def hold_z_rotate(arm, inspect, unloaded):
    # Keep XYZ fixed at the measured start position for every rotation.
    # Stop if the force becomes more downward or the field of view is lost.
    before = downward_bounds(arm.quiet_corner_wrench())
    print(f"HALLI_HOLDZ_BASELINE {unloaded} {before}",flush=True)
    for attempt in (1,2):
        current = arm.get_tcp()
        if current is None or dist(current[:3],(-44.4,522.5,76.8))>.3:
            raise RuntimeError("높이 고정 시험 위치 불일치")
        target = (*current[:3],*rotate_about_base_y(current[3:],-1.))
        arm.corner_line(target,1.,1.,"CORNER_HOLDZ_ROTATE",fixed_tcp=True)
        inspect("turn",attempt)
        after = downward_bounds(arm.quiet_corner_wrench())
        print(f"HALLI_HOLDZ_FORCE {before} {after}",flush=True)
        if after[1]<before[0]:
            break
        if after[0]>before[1] and after[0]>=0 and unloaded[0]<=after[0]<=unloaded[1]:
            # A resolved downward load permits only the first vertical probe.
            tcp = arm.get_tcp()
            target = (*tcp[:2],tcp[2]+.75,*tcp[3:])
            arm.corner_line(target,.75,1.,"CORNER_HOLDZ_LIFT")
            inspect("probe",1)
            print("HALLI_HOLDZ_PROBE_OK",flush=True)
            return
        before = after
    print("HALLI_HOLDZ_PAUSED",flush=True)


# One supervised test of the upper tip. Only the shape and order of the
# movements come from hand10-ei0oj1im. Coordinates are in the robot base.
# The approach joint poses are from corner-3b_fzcqb stills 002 and 003.
ADAPTIVE_HOVER = (
    (92.3171,10.0570,80.0021,-1.0270,89.6370,-79.0705),
    (95.0615,21.9291,68.2121,-2.2381,89.2058,-172.3286),
)
TIP_PRESS_MM = .5
TIP_MIN_Z = CORNER_DIP[-1][1]
ADAPTIVE_INITIAL_PRESSES = 4   # Z 82 to nominal Z 80 before any rotation.
ADAPTIVE_TURN_STEPS = 8        # One degree per step, within the taught initial tilt.
ADAPTIVE_APPROACH = ((180.,12.),(155.,10.),(132.,8.),(108.,4.),
                     (94.,4.),(86.,3.),(82.,2.))
LOAD_BAND_N = .8  # Same directional change as the previous vertical probe.


def settled_load(samples):
    """Require fresh stationary samples from quiet_corner_wrench, never a moving trough."""
    if len(samples)!=7 or any(len(w)!=6 or not all(map(isfinite,w)) for w in samples):
        raise RuntimeError("정지 외력 표본 누락")
    center = tuple(median(axis) for axis in zip(*samples))
    if any(hypot(*w[:3])>7 or dist(w[:3],center[:3])>1 for w in samples):
        raise RuntimeError("정지 외력이 크거나 불안정함")
    lo,hi = downward_bounds(samples)
    if hi-lo>=LOAD_BAND_N:
        raise RuntimeError("정지 중 수직 외력 불안정")
    return lo,hi,center


def measured_corner_pose(origin, expected):
    if (origin is None or len(origin)!=6 or not all(map(isfinite,origin))
            or dist(origin[:3],expected[:3])>.3 or not rotation_matches(origin,expected,.38)):
        raise RuntimeError("모서리 집게 위치 불일치")
    return tuple(origin)


def press_target(origin, expected):
    """Keep the measured XY and wrist pose. Refuse a partial stroke at the floor."""
    origin = measured_corner_pose(origin,expected)
    if origin[2]-TIP_PRESS_MM<TIP_MIN_Z:
        raise RuntimeError("모서리를 더 누를 위치 여유 미확인")
    return (*origin[:2],origin[2]-TIP_PRESS_MM,*origin[3:])


def load_increased(before, after, axis):
    """Require separated stationary intervals beyond the noise in both."""
    a = [w[axis] for w in before]
    b = [w[axis] for w in after]
    return min(b)>max(a) and median(b)-median(a)>max(max(a)-min(a),max(b)-min(b))


def lower_then_turn(arm, measure, expected, now):
    """Alternate vertical presses and rotations about base −Y at fixed TCP."""
    column = expected[:2]

    def current(pose):
        tcp = measured_corner_pose(arm.get_tcp(),pose)
        if dist(tcp[:2],column)>.3:
            raise RuntimeError("모서리 누름 축에서 벗어남")
        return tcp

    def lower(pose, step):
        target = press_target(current(pose),pose)
        arm.corner_line(target,.25,1.,f"CORNER_ADAPTIVE_PRESS_{step}")
        samples,_ = measure("press",step)
        return target,samples

    compressing = False
    for n in range(1,ADAPTIVE_INITIAL_PRESSES+1):
        expected,after = lower(expected,n)
        growing = load_increased(now,after,2)
        if compressing and growing:
            raise RuntimeError("수직 누름 중 위쪽 반력이 연속 증가")
        compressing,now = growing,after

    turn_origin = current(expected)
    for n in range(1,ADAPTIVE_TURN_STEPS+1):
        before = now
        tcp = current(expected)
        expected = (*tcp[:3],*rotate_about_base_y(tcp[3:],-1.))
        if not rotation_matches(turn_origin,expected,ADAPTIVE_TURN_STEPS+.01):
            return False
        arm.corner_line(expected,1.,1.,f"CORNER_ADAPTIVE_TURN_{n}",fixed_tcp=True)
        now,view = measure("turn",n)
        # Positive base-Y moment opposes this rotation. Confirm at rest
        # before trying relief at the same angle. A lid/motion fault raises.
        if min(w[4] for w in now)>0 and load_increased(before,now,4):
            confirmation,_ = measure("confirm",n)
            if min(w[4] for w in confirmation)>0 and load_increased(before,confirmation,4):
                relief,now = lower(expected,ADAPTIVE_INITIAL_PRESSES+n)
                if (not load_increased(now,confirmation,4) or load_increased(before,now,4)
                        or load_increased(confirmation,now,2)):
                    raise RuntimeError("추가 하강 후 회전 저항 해소 미확인")
                expected = relief
                continue
            now = confirmation
        if view==LEVEL_UPPER:
            return True
    return False


def adaptive_trial(arm):
    """One staged card. No feed, new reference while loaded, or transport."""
    if arm.at!="HOME":
        raise RuntimeError("한 장 시험은 딜링 HOME에서 시작")
    arm.deal_side = "A"

    def check(phase, number=1):
        view = arm.inspect("corner-adaptive-"+phase,number)
        if view!="stable" and not (phase=="turn" and view==LEVEL_UPPER):
            raise RuntimeError(f"상단 영상 미확인 · {phase} {number}")
        return view

    def measure(phase, number=1):
        samples = arm.quiet_corner_wrench()
        window = settled_load(samples)
        print("HALLI_ADAPTIVE_LOAD",json.dumps(dict(phase=phase,step=number,
              fz=window[:2],wrench=window[2],samples=samples),allow_nan=False),flush=True)
        return samples,check(phase,number)

    check("start")
    arm.gripper.half_open()
    for n,joints in enumerate(ADAPTIVE_HOVER,1):
        check("entry",n)
        arm.slow_waypoint(f"ADAPTIVE_HOVER_{n}",joints)
    hover = arm.get_tcp()
    if (hover is None or dist(hover[:3],(-39.,522.5,220.))>.5
            or not rotation_matches(hover,corner_pose(-39.,220.,0.),.38)):
        raise RuntimeError("모서리 상공 위치 불일치")
    check("above")
    for n,(z,speed) in enumerate(ADAPTIVE_APPROACH,1):
        arm.corner_line(corner_pose(-39.,z,0.),speed,2.,"CORNER_ADAPTIVE_APPROACH")
        check("approach",n)
    measure("open")
    arm.gripper.close()
    now,_ = measure("closed")
    level = lower_then_turn(arm,measure,corner_pose(-39.,82.,0.),now)
    print("HALLI_ADAPTIVE_LEVEL" if level else "HALLI_ADAPTIVE_UNCONFIRMED",flush=True)


def join_carry_path(arm):
    # Rejoin the existing tray route only after the card has cleared the slot.
    if arm.inspect("center-picked-clear",1) != "clear":
        raise ShortPickMissed("unknown")
    arm.corner_line(FAST_PICK_LIFT, 15., 3., "PICK_LIFT")


CORNER_STOPS = {
    "CORNER_DESCENT": (corner_pose(-39.,122.22,0.),
                       (95.064,23.761,80.976,-2.312,74.632,-171.736)),
    "CORNER_RECENTER": ((-43.682,522.504,131.998,2.1713,157.3593,94.7873),
                        (106.386,27.088,78.079,-22.127,81.299,-156.525)),
}


def corner_stop(tcp, joints):
    if (tcp is None or joints is None or len(tcp)!=6 or len(joints)!=6
            or not all(map(isfinite,(*tcp,*joints)))):
        return None
    for name,(pose,expected) in CORNER_STOPS.items():
        if (dist(expected,joints)<.25 and dist(pose[:3],tcp[:3])<.5
                and rotation_matches(tcp,pose,.38)):
            return name
    return None


def level_then_pick(arm, *, from_corner=False):
    """Replay the one observed upper corner. Never lever or regrasp on a miss."""
    def check(stage):
        if arm.inspect("corner-"+stage,1) != "stable":
            raise ShortPickMissed("unknown")

    def follow(poses, linear, angular, name):
        for i, pose in enumerate(poses,1):
            arm.corner_line(corner_pose(*pose),linear,angular,f"CORNER_{name}_{i}")

    if from_corner:
        if arm.at not in CORNER_STOPS or arm.at != corner_stop(arm.get_tcp(),arm.get_joints()):
            raise RuntimeError("모서리 정렬 재개 자세 불일치")
        if arm.at == "CORNER_DESCENT":
            check("approach")
    else:
        if not arm.narrow_at_lever:
            arm.gripper.half_open()
        arm.pick_line(FAST_SLOT_ABOVE, FAST_APPROACH_MM_S, "SLOT_HOVER")
        follow([(-39.,132.,0)],12.,3.,"OVER")
    if not from_corner or arm.at != "CORNER_RECENTER":
        follow([(-39.,94.,0)],8.,3.,"DOWN")
        follow([(-39.,86.,0),(-39.,82.,0)],4.,3.,"GRASP")
        arm.gripper.close()
        follow(CORNER_DIP,2.4,4.,"DIP")
        follow(CORNER_SLIDE,2.,3.,"SLIDE")
        check("turn")
        follow(CORNER_RISE,3.,4.,"RISE")
        follow([(-48.,98.,-24)],6.,3.,"LEVEL")
        check("level")
        arm.gripper.half_open()
        follow([(-48.,132.,-24)],14.,3.,"CLEAR")
    check("free")
    follow(CORNER_RETURN,6.,4.,"RETURN")
    follow([(-17.,109.,0)],9.,3.,"CENTER")
    follow([(-17.,90.,0),(-17.,79.,0)],5.,3.,"REGRASP")
    arm.gripper.close()
    follow([(-17.,90.,0)],3.,3.,"PROBE")
    check("raised")
    follow([(-17.,132.,0)],8.,3.,"LIFT")
    # The free lower edge was observed at Z132. Use the normal guarded
    # extraction rate for the remaining vertical travel only after clearance.
    check("out")
    arm.pick_line(CENTER_LIFT,FAST_CLEAR_MM_S,"CENTER_LIFT",guarded=True)
    join_carry_path(arm)


def pick_verified(arm, *, fast=False, continuous=False, resume_descent=False):
    """A pick is complete only after fresh evidence at PICK_LIFT."""
    state = arm.pickup_state
    if state == LEVEL_UPPER and fast and not resume_descent and getattr(arm,"level_upper",False) is True:
        started = monotonic()
        level_then_pick(arm)
        print(f"[PICK] 모서리 정렬·중앙 인출 {monotonic()-started:.2f}초", flush=True)
        return
    if state not in STAGED_PICK_OUTLET:
        raise RuntimeError(f"집기 자세를 확정하지 못했어요 · {state}")
    started = monotonic()
    if state == "grippable":
        if resume_descent:
            target = (*FAST_SLOT_ABOVE[:2], FAST_GRASP_Z["grippable"], *FAST_SLOT_ABOVE[3:])
            arm.pick_line(target, RESUME_DESCENT_MM_S, "SLOT_DOWN", guarded=True)
        else:
            if not fast or not arm.narrow_at_lever:
                arm.gripper.half_open()
            arm.approach_slot()
        arm.gripper.close()
        arm.pick_rise(15.0, FAST_CLEAR_MM_S if fast else 15.0, "SLOT_CLEAR", guarded=True)
        arm.pick_rise(85.0, FAST_LIFT_MM_S if fast else (95.0 if continuous else 50.0), "PICK_LIFT")
        evidence = arm.inspect("picked-clear", 1)
        if evidence != "clear":
            raise ShortPickMissed(evidence)
    else:
        pick_exposed_end(arm, state, fast=fast)
    print(f"[PICK] 집기부터 추출 확인까지 {monotonic() - started:.2f}초", flush=True)


def pick_exposed_end(arm, state, *, fast):
    if state not in (*ANGLED_READY, "short", "very_short"):
        raise RuntimeError(f"집을 끝을 확인하지 못했어요 · {state}")
    angle = OUTLET_END_SIGN.get(state, 0) * ANGLED_PICK_DEGREES
    down = FAST_SLOT_DOWN if fast else SLOT_DOWN
    scale = FAST_PICK_SCALE if fast else 1.0
    descent = FAST_DESCENT_SCALE if fast else 1.0
    pose = getattr(arm, "taught_pick", None)
    if isinstance(pose,dict):
        angle = pose["base_y_deg"]
        x,y = FAST_SLOT_ABOVE[:2]
        targets = [(x+pose["dx_mm"],y,pose["z_mm"],*rotate_about_base_y(SLOT_DOWN[3:],angle))]
    else:
        pose = None
        targets = short_pick_targets(state, fast=fast)
    for attempt, grasp in enumerate(targets, 1):
        x, y, z, *orientation = grasp
        def lift_at(height):
            if pose is None:
                return short_pick_lift(grasp, state, height)
            progress = min(1., (height-z)/ANGLED_RELEASE_RISE)
            return (x+pose["lift_dx_mm"]*progress, y, height, *orientation)
        print(f"[PICK] {state} · {angle:+.1f}° · 시도 {attempt} · X={x:.1f}, Y={y:.1f}, Z={z:.1f} mm", flush=True)
        if fast:
            if attempt > 1 or not arm.narrow_at_lever:
                arm.gripper.half_open()
        elif angle:
            arm.gripper.half_open()
        else:
            arm.gripper.open()
        hover = (x, y, SLOT_ABOVE[2], *orientation)
        arm.pick_line(hover, 36.0 * descent if fast else 30.0, "SLOT_HOVER")
        if angle and not tilt_matches(arm.get_tcp(), hover):
            raise RuntimeError("슬롯 위에서 집게의 기울기가 목표와 일치하지 않아요.")
        arm.pick_line((x, y, down[2], *orientation), 15.0 * descent, "SLOT_DOWN", guarded=True)
        if z < down[2]:
            arm.pick_line(grasp, 6.0 * descent, "SLOT_SHALLOW", guarded=True)
        if angle and not tilt_matches(arm.get_tcp(), grasp):
            raise RuntimeError("카드를 닫아 잡기 전 집게의 기울기를 확인하지 못했어요.")
        arm.gripper.close()
        arm.pick_line(lift_at(z + 5.0), 3.5 * scale, "SLOT_PROBE", guarded=True)
        if fast and arm.inspect("probe", attempt) != "stable":
            raise ShortPickMissed("unknown")
        first_lift = z + ANGLED_RELEASE_RISE if angle else 92.0
        lift = FAST_PICK_LIFT if fast else PICK_LIFT
        for index, height in enumerate((first_lift, 124.0, 156.0, lift[2]), 1):
            arm.pick_line(lift_at(height), 14.0 * scale, f"SLOT_LIFT_{index}", guarded=True)
        arm.pick_line(lift, 30.0 * scale, "PICK_LIFT")
        outlet = arm.inspect("extracted", attempt)
        if outlet == "clear":
            return
        # Never descend again on a changed end or a different depth class.
        # The two-camera batch runner additionally verifies empty jaws.
        if outlet != state:
            break
    raise ShortPickMissed(outlet)



def run_continuous(arm, commands, *, fast=False, held_b=False, held_side=None, resume_descent=False,
                   resume_corner=False):
    """Deal from a single ROS session and wait at the lever between cards."""
    pending_held = "A" if held_b else held_side
    print("HALLI_READY", flush=True)
    for command in commands:
        side = command.strip()
        corner = resume_corner
        if corner:
            if (not fast or not arm.level_upper or side not in ("CORNER A","CORNER B")
                    or resume_descent or pending_held or arm.at not in CORNER_STOPS):
                raise RuntimeError("모서리 하강 재개 요청 불일치")
            side = side.removeprefix("CORNER ")
            resume_corner = False
        held = pending_held is not None
        if held:
            if not fast or arm.at not in ("PICK_LIFT","CENTER_LIFT") or side != "HELD "+pending_held:
                raise RuntimeError("인출 대기점과 기존 카드 운반 요청이 일치하지 않아요.")
            side = pending_held
            pending_held = None
        descending = resume_descent
        if descending:
            if not fast or arm.at != "SLOT_DESCENT" or side not in ("DESCEND A", "DESCEND B"):
                raise RuntimeError("공급기 하강 시작점과 재개 명령이 일치하지 않아요.")
            side = side.removeprefix("DESCEND ")
            resume_descent = False
        if fast and side == "FINISH":
            break
        if fast and side == "PAUSE":
            print("HALLI_PAUSED", arm.at, flush=True)
            return None
        retry_staged = side.startswith("PICK ")
        if retry_staged:
            side = side.removeprefix("PICK ")
        if side not in ("A", "B"):
            raise ValueError(f"Invalid dealer request: {side!r}")
        arm.deal_side = side
        started = monotonic()
        print(f"########## 플레이어 {side}에게 배분 ##########", flush=True)
        if held:
            arm.pickup_state = "grippable"
            if arm.at == "CENTER_LIFT":
                join_carry_path(arm)
            elif arm.inspect("picked-clear",1) != "clear":
                raise RuntimeError("기존 카드가 집게에 있는지 확인하지 못했어요.")
        elif corner:
            arm.pickup_state = LEVEL_UPPER
            level_then_pick(arm,from_corner=True)
        elif descending:
            arm.pickup_state = arm.inspect("resume-descent", 1)
            if arm.pickup_state != "grippable":
                raise RuntimeError("하강 경로 아래에서 잡을 카드를 확인하지 못했어요.")
            pick_verified(arm, fast=True, continuous=True, resume_descent=True)
        elif arm.press_until_card(retry_staged=True) if retry_staged else arm.press_until_card():
            arm.pick()
        else:
            if fast:
                print("HALLI_PAUSED", arm.feed_wait_state, arm.at, flush=True)
            else:
                arm.home()
            return False
        started_delivery = monotonic()
        if fast:
            arm.place_and_return(side)
        else:
            arm.place(side)
            arm.return_to_lever()
        print(f"[DELIVERY] 운반·놓기·복귀 {monotonic() - started_delivery:.2f}초", flush=True)
        print(f"[CYCLE] {side} 배분·레버 복귀 {monotonic() - started:.2f}초", flush=True)
        print("HALLI_PLACED", side, flush=True)
    else:
        if fast:
            print("HALLI_PAUSED", arm.at, flush=True)
            return None
    arm.home()
    if arm.locate()[0] != "HOME":
        raise RuntimeError("연속 배분 종료 후 HOME 미복귀")
    print("HALLI_PARKED", flush=True)
    return True


def main(side):
    fast = side == "--fast-batch"
    adaptive = "--adaptive-card" in sys.argv[2:]
    if adaptive and sys.argv[1:]!=["--fast-batch","--nojudge","--adaptive-card"]:
        raise ValueError("한 장 모서리 시험은 단독 실행만 가능")
    pitch_b = any(flag in sys.argv[2:] for flag in ("--b-pitch-trial", "--b-pitch-3deg"))
    continuous = fast or side == "--continuous"
    # B pitch changes the release pose only. Keep the fast batch rates.
    if pitch_b and (not fast or "--reach-10mm" not in sys.argv or "--nojudge" not in sys.argv
                    or "--finish-held-b" in sys.argv or "--from-open-a" in sys.argv):
        raise ValueError("B칸 +3° 배분 설정 오류")
    if not continuous and side not in ("A", "B"):
        raise ValueError("Expected A or B")
    sys.path.insert(0, str(Path.cwd()))
    import dealer
    import dsr_lab
    from dsr_msgs2.srv import (
        CheckMotion, DrlStart, GetDrlState, GetRobotMode, GetRobotState, GetToolForce,
        Fkin, GetSolutionSpace, Ikin, MoveBlending, MoveLine, ReadDataRt,
    )
    from gripper import DRL_STOP, ROBOT_SYSTEM
    if fast:
        from gripper import HALF_POS, OPEN_POS, _goto
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64MultiArray

    class CameraDealer(dealer.Dealer):
        def slow_waypoint(self, name, joints):
            if not adaptive or joints not in ADAPTIVE_HOVER or dealer.SLOW_VEL>20 or dealer.SLOW_ACC>40:
                raise RuntimeError("모서리 상공 경로 설정 오류")
            self.pos[name] = {"joint":dealer.check_joint(joints)}
            try:
                super().movej(name,slow=True)
            except BaseException:
                self.stop()
                raise
            sleep(1.2)
            self._check_start()
            require_idle(self)

        def press_until_card(self, *, retry_staged=False):
            return dispense_verified(self, retry_staged=retry_staged, fast=fast)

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
            carry = self.at == "PICK_LIFT" and name in ("A_ABOVE", "B_ABOVE")
            if fast and check_start and not self.confirm:
                # The separate --from-open-a recovery is still a slow scalar move.
                if slow and self.at == "B_ABOVE" and name == "PRESS_AWAY":
                    return super().movej(name, slow=True)
                accel = CARRY_ACCELERATION if carry else FAST_PRESS_ACC if slow else FAST_TRAVEL_ACC
                return self.run_joint(name, FAST_JOINT_SPEEDS, accel)
            if continuous and carry:
                return self.run_joint(name, CARRY_VELOCITIES, CARRY_ACCELERATION)
            if continuous and self.at in ("A_ABOVE", "B_ABOVE") and name == "PRESS_AWAY":
                previous = dealer.TRAVEL_VEL, dealer.TRAVEL_ACC
                dealer.TRAVEL_VEL, dealer.TRAVEL_ACC = CONTINUOUS_TRAVEL
                try:
                    return super().movej(name, slow=slow, check_start=check_start)
                finally:
                    dealer.TRAVEL_VEL, dealer.TRAVEL_ACC = previous
            return super().movej(name, slow=slow, check_start=check_start)

        def run_joint(self, name, speeds, accel, *, jaw_command=None, release_first=False):
            self._check_start()
            target = dealer.check_joint(self.pos[name]["joint"])
            speeds, accel = dealer_joint_rates(speeds, accel, dsr_lab)
            script = joint_program(target, speeds, accel, jaw_command=jaw_command,
                                   release_first=release_first)
            origin = self.at
            peak = None
            timeout = 8.0 if jaw_command is not None else 18.0
            started = monotonic()
            print(f"[MOVE] {origin} -> {name} · 축별 속도 {list(speeds)} °/s · 가속도 {accel} °/s²", flush=True)
            self.at = None
            try:
                result = self.srv(DrlStart, "/drl/drl_start",
                                  DrlStart.Request(robot_system=ROBOT_SYSTEM, code=script), timeout=4.0)
                if not result.success:
                    raise RuntimeError(f"두산이 {name} 이동 명령을 거부했어요.")
                while monotonic() - started < timeout:
                    data = self.srv(ReadDataRt, "/realtime/read_data_rt", ReadDataRt.Request(), timeout=.6).data
                    actual = data.actual_joint_velocity
                    if len(actual) == 6 and all(map(isfinite, actual)):
                        peak = [max(old, abs(now)) for old, now in zip(peak or [0.] * 6, actual)]
                    if dealer.dc.max_diff(self.get_joints(), target) <= dealer.TARGET_TOL:
                        drl = self.srv(GetDrlState, "/drl/get_drl_state", GetDrlState.Request(), timeout=.6)
                        if not drl.success:
                            raise RuntimeError("DRL 상태를 확인하지 못했어요")
                        if drl.drl_state != DRL_STOP:
                            sleep(.04)
                            continue
                        sleep(.07)
                        motion = self.srv(CheckMotion, "/motion/check_motion", CheckMotion.Request(), timeout=.6)
                        if motion.success and motion.status == 0 and drl.drl_state == DRL_STOP:
                            self.at = name
                            elapsed = monotonic() - started
                            measured = [round(v, 1) for v in peak] if peak else "측정 불가"
                            print(f"[MOVE] {origin} -> {name} {elapsed:.2f}초 · 축별 실측 최고 "
                                  f"{measured} °/s", flush=True)
                            return elapsed
                    sleep(.025)
                raise RuntimeError(f"{name} 이동 완료를 관절 피드백으로 확인하지 못했어요.")
            except (RuntimeError, TimeoutError):
                self.stop()
                raise

        narrow_at_lever = False

        def prepare_raised_trays(self):
            for side in ("A", "B"):
                name = f"{side}_ABOVE"
                low = self.pos[name]["joint"]
                actual = self.srv(Fkin, "/motion/fkin", Fkin.Request(pos=low, ref=0))
                space = self.srv(GetSolutionSpace, "/aux_control/get_solution_space",
                                 GetSolutionSpace.Request(pos=low))
                if not actual.success or not space.success:
                    raise RuntimeError(f"{name}의 저장 자세를 계산하지 못했어요.")
                direct = "--reach-10mm" in sys.argv[2:]
                if direct:
                    target, expected = direct_release_plan(side, actual.conv_posx, pitch_b)
                else:
                    target, expected = release_target(side, actual.conv_posx), RELEASE_JOINTS[side]
                raised = self.srv(Ikin, "/motion/ikin", Ikin.Request(
                    pos=target, sol_space=space.sol_space, ref=0))
                if not raised.success:
                    raise RuntimeError(f"{name}의 높은 릴리즈 자세에 해가 없어요.")
                joints = dealer.check_joint([
                    old + (new - old + 180) % 360 - 180
                    for old, new in zip(low, raised.conv_posj)
                ])
                check = self.srv(Fkin, "/motion/fkin", Fkin.Request(pos=joints, ref=0))
                angles = [(a - b + 180) % 360 - 180 for a, b in zip(check.conv_posx[3:], target[3:])]
                if (not check.success or dealer.dc.max_diff(expected, joints) > dealer.TARGET_TOL
                        or dist(check.conv_posx[:3], target[:3]) > .2
                        or max(map(abs, angles)) > .5):
                    raise RuntimeError(f"{name}의 높은 릴리즈 자세를 교차 확인하지 못했어요.")
                self.pos[name] = {"joint": joints, "tcp": target}
                self.pos[f"{side}_DOWN"] = self.pos[name]
                print(f"TRAY_RELEASE_Z {side} {actual.conv_posx[2]:.2f} -> {target[2]:.2f} mm "
                      f"XY=({target[0]:.2f}, {target[1]:.2f})", flush=True)

        def move_with_jaws(self, name, jaw_position, *, release_first=False):
            accel = FAST_RETURN_ACC if release_first else FAST_TRAVEL_ACC
            return self.run_joint(name, FAST_JOINT_SPEEDS, accel,
                                  jaw_command=_goto(jaw_position), release_first=release_first)

        def approach_lever(self):
            if self.narrow_at_lever:
                self.move_with_jaws("PRESS_ABOVE", OPEN_POS)
                self.narrow_at_lever = False
            else:
                self.movej("PRESS_ABOVE")

        def prepare_outlet_approach(self):
            elapsed = self.move_with_jaws("PRESS_AWAY", HALF_POS)
            self.narrow_at_lever = True
            print(f"[FEED] 레버 이탈·그리퍼 좁히기 동시 실행 {elapsed:.2f}초", flush=True)

        def place_and_return(self, side):
            name = f"{side}_ABOVE"
            self.movej(name)
            target = self.pos[name]["tcp"]
            for sample in range(2):
                if sample:
                    sleep(.08)
                motion = self.srv(CheckMotion, "/motion/check_motion", CheckMotion.Request(), timeout=.6)
                reached = self.get_tcp()
                if not motion.success or motion.status != 0 or not release_matches(reached, target):
                    raise RuntimeError(f"{side} 릴리즈 보류 · 정지 또는 자세 미확인 {reached} / {target}")
            print(f"RELEASE_ERROR_MM {side} {dist(reached[:3], target[:3]):.3f}", flush=True)
            print('RELEASE_TCP',side, [round(i,3) for i in reached],flush=True)
            elapsed = self.move_with_jaws("PRESS_AWAY", OPEN_POS, release_first=True)
            self.narrow_at_lever = False
            print("HALLI_RELEASE", side, flush=True)
            print(f"[DELIVERY] Z={reached[2]:.2f} mm 릴리즈·레버 복귀 {elapsed:.2f}초", flush=True)

        def pick(self):
            pick_verified(self, fast=fast, continuous=continuous)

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
            if fast:
                return fast_slot_approach(self)
            hover, goal = SLOT_ABOVE, SLOT_DOWN
            speed = 48.0 if continuous else SLOT_APPROACH_SPEED
            angular = 40.0
            dealer.check_speed(speed, 2.0 * speed, linear=True)
            # LINE to the hover, then LINE along the slot axis. The controller
            # rounds the corner at hover height and ends at the exact grip pose.
            segments = [Float64MultiArray(data=[*pose, *([0.0] * 6), 0.0, SLOT_BLEND_RADIUS])
                        for pose in (hover, goal)]
            request = MoveBlending.Request(segment=segments, pos_cnt=len(segments), vel=[speed, angular],
                                           acc=[2.0 * speed, 2.0 * angular], time=0.0, ref=0, mode=0, sync_type=1)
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
                    if tcp is None or tcp[2] < goal[2] - .8:
                        raise RuntimeError("슬롯 접근 중 위치 피드백이 범위를 벗어났어요.")
                    if 120.0 <= tcp[2] <= 140.0:
                        if before_bend is not None:
                            earlier, xyz = before_bend
                            bend_speeds.append(dist(tcp[:3], xyz) / (now - earlier))
                        before_bend = (now, tcp[:3])
                    if tcp[2] <= 120.0:
                        if dist(tcp[:2], goal[:2]) > .8:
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
                    if self.pick_arrived(tcp, goal, "SLOT_DOWN"):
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

        def quiet_corner_wrench(self):
            self._check_start()
            sleep(.5)
            samples,stamp = [],-1.
            for _ in range(7):
                sleep(.045)
                res = self.srv(ReadDataRt,"/realtime/read_data_rt",ReadDataRt.Request(),timeout=.6)
                d = res.data
                w = tuple(d.external_tcp_force)
                if (not getattr(res,"success",True) or d.robot_mode!=1 or d.robot_state!=1
                        or not isfinite(d.time_stamp) or d.time_stamp<=stamp
                        or hypot(*d.actual_tcp_velocity)>=.1 or hypot(*d.actual_joint_velocity)>=.1
                        or len(w)!=6 or not all(map(isfinite,w))):
                    raise RuntimeError("힘을 읽는 중 정지 상태 미확인")
                stamp = d.time_stamp
                samples.append(w)
            return samples

        def corner_line(self, target, speed, angular, name, *, fixed_tcp=False):
            """Guard each short move with the same RT data as the recorded trial."""
            q0 = self._check_start()
            acc = min(2.*speed, 8. if name.startswith("CORNER_RETURN") else 12.)
            dealer.check_speed(speed,acc,linear=True)
            if not self.level_upper or not 0 < angular <= 8 or not 0 < speed <= 18:
                raise RuntimeError("모서리 정렬 설정 오류")

            trace = []

            def feedback():
                res = self.srv(ReadDataRt,"/realtime/read_data_rt",ReadDataRt.Request(),timeout=.6)
                d = res.data
                if (not getattr(res,"success",True) or d.robot_mode != 1 or d.solution_space != 2
                        or d.robot_state not in (1,2) or not isfinite(d.time_stamp)
                        or any(len(vec)!=6 or not all(map(isfinite,vec)) for vec in (
                            d.actual_tcp_position,d.actual_joint_position,d.external_tcp_force,
                            d.actual_joint_velocity,d.actual_tcp_velocity))):
                    raise RuntimeError("모서리 정렬 중 로봇 상태 확인 실패")
                # Copy the *existing* feedback only. No extra ROS call or disk
                # write while moving. Preserve the controller's own time base.
                trace.append((d.time_stamp,tuple(d.actual_tcp_position),tuple(d.external_tcp_force)))
                return d

            def stopped(d):
                return (d.robot_state == 1 and hypot(*d.actual_joint_velocity)<.1
                        and hypot(*d.actual_tcp_velocity)<.1)

            samples = []
            stamp = -1.
            # The force estimate lags the end of a translation. Let the
            # unloaded wrist settle before sampling the next axis baseline.
            if name in ("CORNER_DOWN_1","CORNER_RETURN_1","CORNER_HOLDZ_APPROACH",
                        "CORNER_ADAPTIVE_APPROACH"):
                sleep(1.2)
            for _ in range(7):
                sleep(.03)
                d = feedback()
                if not stopped(d) or d.time_stamp <= stamp or dist(q0,d.actual_joint_position)>.5:
                    raise RuntimeError("모서리 정렬 시작 자세 불일치")
                stamp = d.time_stamp
                samples.append(tuple(d.external_tcp_force[:3]))
            baseline = tuple(median(axis) for axis in zip(*samples))
            origin = tuple(d.actual_tcp_position)
            pressing = name.startswith("CORNER_ADAPTIVE_PRESS_")
            turning = name.startswith("CORNER_ADAPTIVE_TURN_")
            if pressing:
                if (not adaptive or fixed_tcp or speed!=.25 or angular!=1.
                        or dist(origin[:3],(*target[:2],target[2]+TIP_PRESS_MM))>.04
                        or not rotation_matches(origin,target,.1)):
                    raise RuntimeError("모서리 누름 직전 위치 또는 반력 변화")
                target = press_target(origin,(*target[:2],target[2]+TIP_PRESS_MM,*target[3:]))
            if turning and (not adaptive or not fixed_tcp or origin[2]<TIP_MIN_Z
                             or not rotation_matches(target,
                                 (*origin[:3],*rotate_about_base_y(origin[3:],-1.)),.08)):
                raise RuntimeError("모서리 회전 위치 또는 방향 불일치")
            if fixed_tcp:
                if (name!="CORNER_HOLDZ_ROTATE" and not turning) or speed!=1. or angular!=1.:
                    raise RuntimeError("높이 고정 회전 설정 오류")
                # Start from the latest TCP sample to keep the actual XYZ fixed.
                if dist(origin[:3],target[:3])>.04:
                    raise RuntimeError("회전 시작 위치 변화")
                target = (*origin[:3],*target[3:])
            path_matches = fixed_wrist_matches if fixed_tcp else corner_path_matches
            if (not path_matches(origin,target,origin) or hypot(*baseline)>7
                    or max(dist(v,baseline) for v in samples)>1):
                raise RuntimeError("정렬 시작 위치 또는 힘 확인 실패")
            req = MoveLine.Request(pos=list(map(float,target)),vel=[speed,angular],
                                   acc=[acc,min(2.*angular,4.)],time=0.,radius=0.,ref=0,
                                   mode=0,blend_type=0,sync_type=1)
            print(f"[CORNER] {name} {target} {speed} mm/s {angular} deg/s",flush=True)
            self.at = None
            try:
                if not self.srv(MoveLine,"/motion/move_line",req,timeout=1.).success:
                    raise RuntimeError("모서리 정렬 명령 거부")
                fresh = monotonic()
                deadline = fresh + 8.
                over = done = down = 0
                while monotonic() < deadline:
                    sleep(.02)
                    d = feedback()
                    if d.time_stamp == stamp and monotonic()-fresh<.15:
                        continue
                    change = dist(d.external_tcp_force[:3],baseline)
                    over = over+1 if change>7 else 0
                    if name in ("CORNER_HOLDZ_ROTATE","CORNER_HOLDZ_LIFT"):
                        fz = d.external_tcp_force[2]
                        down = down+1 if baseline[2]-fz>LOAD_BAND_N else 0
                    tcp = d.actual_tcp_position
                    interval = d.time_stamp-stamp
                    if not 0<interval<=.5:
                        reason = "피드백 시간 불일치"
                    elif not path_matches(origin,target,tcp):
                        reason = "집게 위치 또는 회전 범위 이탈"
                    elif (pressing or turning) and tcp[2]<TIP_MIN_Z:
                        reason = "모서리 시험의 최저 높이 도달"
                    elif (pressing or turning) and hypot(*d.external_tcp_force[:3])>7:
                        reason = "모서리 시험 외력 상한 도달"
                    elif change>14 or over>=2 or down>=2:
                        reason = "외력 변화"
                    else:
                        reason = None
                    if reason is not None:
                        raise RuntimeError(f"{name} 정지 · {reason} · 힘 변화 {change:.2f} N "
                                           f"over={over} dt={interval:.3f} "
                                           f"tcp={list(tcp)} base={baseline} force={list(d.external_tcp_force)}")
                    stamp, fresh = d.time_stamp, monotonic()
                    reached = (stopped(d) and dist(tcp[:3],target[:3])<.22
                               and rotation_matches(tcp,target,.1 if turning else .38))
                    done = done+1 if reached else 0
                    if done>=5 and self.pick_arrived(tcp,target,name):
                        return
                raise RuntimeError(f"{name} 도착 미확인")
            except BaseException:
                self.stop()
                raise
            finally:
                try:
                    print(corner_trace_line(name,trace,self.at==name),flush=True)
                except (OSError,ValueError,TypeError):
                    # Logging must never mask a motion fault.
                    pass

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
            velocity, acceleration = line_rates(name, speed, fast=fast, nojudge="--nojudge" in sys.argv[2:])
            print(f"[LINE] {name} · {velocity[0]} mm/s · 회전 {velocity[1]} °/s", flush=True)
            request = MoveLine.Request(pos=list(target), vel=velocity, acc=acceleration,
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
                        if self.pickup_state in ANGLED_READY and not tilt_matches(tcp, target):
                            raise RuntimeError("카드 추출 중 집게의 기울기가 목표에서 벗어났어요.")
                        if name == "SLOT_DOWN" and dist(tcp[:2], target[:2]) > .8:
                            raise RuntimeError(f"하강 중 슬롯 중심 이탈 · {tcp}")
                        if dist(tcp[:2], expected) > .8 or min(origin[2], target[2]) - .8 > tcp[2]:
                            raise RuntimeError("집게가 지정한 추출 경로를 벗어났어요.")
                    if self.pick_arrived(tcp, target, name):
                        return
                    sleep(.005 if fast and guarded else .025)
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
            if len(reply) != 2 or reply[0] != nonce:
                return "unknown"
            self._check_start()
            return inspection_reply(nonce, reply[1])

    def require_idle(arm):
        drl = arm.srv(GetDrlState,"/drl/get_drl_state",GetDrlState.Request(),timeout=.6)
        motion = arm.srv(CheckMotion,"/motion/check_motion",CheckMotion.Request(),timeout=.6)
        if not drl.success or drl.drl_state!=DRL_STOP or not motion.success or motion.status!=0:
            raise RuntimeError("두산이 정지한 상태가 아니에요.")

    positions = dealer.apply_place_rotation(dealer.dc.load())
    if not dealer.cmd_check(positions, dealer.dc.NAMES):
        raise RuntimeError("Invalid dealer positions")
    if adaptive:
        print(f"[PROFILE] 한 장 모서리 시험 · 접근 관절 {dealer.SLOW_VEL} °/s · "
              "누름 0.25 mm/s · 회전 1 °/s",flush=True)
    elif fast:
        # The scalar ROS MoveJoint API cannot express six different speed limits.
        # Fast travel uses the same checked DRL vector path as the tray carry.
        for velocity in (FAST_APPROACH_MM_S, FAST_CLEAR_MM_S, FAST_LIFT_MM_S):
            dealer.check_speed(velocity, 2.0 * velocity, linear=True)
    else:
        dealer.check_speed(TRAVEL_VEL, dealer.TRAVEL_ACC)
        dealer.TRAVEL_VEL = TRAVEL_VEL
    if continuous and not adaptive:
        requested = FAST_JOINT_SPEEDS if fast else CARRY_VELOCITIES
        effective, accel = dealer_joint_rates(requested, CARRY_ACCELERATION, dsr_lab)
        print(f"[PROFILE] 관절 요청 {list(requested)} °/s · 적용 상한 {list(effective)} °/s "
              f"· 운반 가속도 {accel} °/s²", flush=True)
        dealer.check_speed(*CONTINUOUS_TRAVEL)
        dealer.check_speed(*CONTINUOUS_PRESS)
        dealer.SLOW_VEL, dealer.SLOW_ACC = CONTINUOUS_PRESS
    dealer.MAX_PRESS = 1
    dealer.rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    arm_type = CameraDealer if continuous or "--verified-feed" in sys.argv[2:] else dealer.Dealer
    arm = arm_type(positions, confirm=False, gripper_dry=False)
    arm.level_upper = fast and "--nojudge" in sys.argv[2:]
    arm.tilt_poses = ()
    if fast and "--nojudge" in sys.argv and "--tilt-poses" in sys.argv:
        arm.tilt_poses = validate_poses(json.loads(sys.argv[sys.argv.index("--tilt-poses")+1]))
    if not continuous and arm_type is CameraDealer:
        arm.deal_side = side
    try:
        resume_lower = fast and "--from-open-a" in sys.argv[2:]
        resume_descent = "--resume-descent" in sys.argv[2:]
        resume_corner = "--resume-corner" in sys.argv[2:]
        held_b = fast and "--finish-held-b" in sys.argv[2:]
        held_side = "A" if held_b else None
        if "--resume-held" in sys.argv[2:]:
            values = sys.argv[sys.argv.index("--resume-held")+1:]
            if not fast or held_b or "--staged" in sys.argv[2:] or not values or values[0] not in ("A", "B"):
                raise ValueError("기존 카드 운반 칸 설정 오류")
            held_side = values[0]
        if resume_lower:
            # Physical A is controller B. Resolve the raised pose before locate().
            arm.prepare_raised_trays()
        located = arm.locate()[0]
        if resume_corner and (not arm.level_upper or "--reach-10mm" not in sys.argv or
                              resume_descent or held_side or resume_lower or arm.tilt_poses
                              or "--staged" in sys.argv):
            raise ValueError("모서리 하강 재개 설정 불일치")
        if fast and "--staged" in sys.argv[2:] and located != "PRESS_AWAY":
            raise RuntimeError("공급된 카드 재개 위치 불일치")
        if held_side:
            # Measured at the straight fast pickup after the 15 + 85 mm lift.
            q0 = [91.59365,22.07425,75.33889,-2.21503,81.80476,-175.51471]
            tcp0 = [-7.49,522.56,173.07,20.77,177.62,113.53]
            if resume_lower or "--nojudge" not in sys.argv or "--reach-10mm" not in sys.argv:
                raise RuntimeError("기존 카드 인출 대기 좌표 불일치")
            tcp, joints = arm.get_tcp(), arm.get_joints()
            if release_matches(tcp,tcp0) and dist(joints,q0) <= .25:
                arm.at = "PICK_LIFT"
            elif (not held_b and tcp is not None and dist(tcp[:3],CENTER_LIFT[:3])<=.5
                  and rotation_matches(tcp,CENTER_LIFT) and dist(joints,CENTER_JOINTS)<=.25):
                arm.at = "CENTER_LIFT"
                q0 = list(CENTER_JOINTS)
            else:
                raise RuntimeError("기존 카드 인출 대기 좌표 불일치")
            arm.pos[arm.at] = {"joint":q0}
        elif resume_corner:
            joints = arm.get_joints()
            matched = corner_stop(arm.get_tcp(),joints)
            if matched is None:
                raise RuntimeError("모서리 정렬 재개 자세 불일치")
            arm.pos[matched] = {"joint": dealer.check_joint(joints)}
            arm.at = matched
        elif resume_lower:
            if located not in ("B_ABOVE", "B_DOWN") or not release_matches(
                    arm.get_tcp(), arm.pos["B_ABOVE"]["tcp"]):
                raise RuntimeError("A칸 릴리즈 위치 불일치")
        elif resume_descent:
            tcp = arm.get_tcp()
            if (not fast or "--nojudge" not in sys.argv[2:] or "--reach-10mm" not in sys.argv[2:]
                    or "--staged" in sys.argv[2:] or not slot_descent_pose_matches(tcp)):
                raise RuntimeError(f"기존 카드의 수직 하강 재개 자세를 확인하지 못했어요 · TCP {tcp}")
            arm.pos["SLOT_DESCENT"] = {"joint": dealer.check_joint(arm.get_joints())}
            arm.at = "SLOT_DESCENT"
        elif "--hold-z-resume" in sys.argv[2:] and "--hold-z-trial" in sys.argv[2:]:
            position = corner_pose(-39.,119.802,0.)
            actual = arm.get_tcp()
            joints = arm.get_joints()
            if (actual is None or dist(actual[:3],position[:3])>.15
                    or not rotation_matches(actual,position,.3)
                    or dist(joints,[95.06348,23.84993,81.23611,-2.31603,74.28106,-171.72124])>.2):
                raise RuntimeError("한 장 시험의 하강 정지 위치 불일치")
            arm.at = "HOLDZ_PAUSE"
            arm.pos[arm.at] = {"joint":dealer.check_joint(joints)}
        elif "--hold-z-held" in sys.argv[2:] and "--hold-z-trial" in sys.argv[2:]:
            pose = (-44.405,522.502,76.796,3.8814,167.5646,96.5750)
            actual = arm.get_tcp()
            joints = arm.get_joints()
            expected = (101.2571,27.2018,84.3531,-13.0244,70.5089,-161.6282)
            if (actual is None or dist(actual[:3],pose[:3])>.15
                    or not rotation_matches(actual,pose,.15) or dist(joints,expected)>.2):
                raise RuntimeError("한 장 시험의 회전 정지 위치 불일치")
            arm.at = "HOLDZ_GRASP"
            arm.pos[arm.at] = {"joint":dealer.check_joint(joints)}
        elif located not in (("HOME", "PRESS_AWAY") if fast else ("HOME",)):
            raise RuntimeError(f"시작 자세를 확인하지 못했어요 · {located}")
        mode = arm.srv(GetRobotMode, "/system/get_robot_mode", GetRobotMode.Request())
        if not mode.success or (mode.robot_mode != 1 and
                                (adaptive or held_side or resume_descent or resume_corner
                                 or "--hold-z-trial" in sys.argv or not dealer.set_autonomous(arm))):
            raise RuntimeError("두산 자동 운전 모드 전환 실패")
        state = arm.srv(GetRobotState, "/system/get_robot_state", GetRobotState.Request())
        if not state.success or state.robot_state != 1:
            raise RuntimeError(f"집게 초기화 전 두산 대기 상태 미확인 (상태 {state.robot_state})")
        if adaptive:
            from dsr_msgs2.srv import GetCurrentTcp, GetCurrentTool
            require_idle(arm)
            tcp = arm.srv(GetCurrentTcp,"/tcp/get_current_tcp",GetCurrentTcp.Request(),timeout=2.)
            tool = arm.srv(GetCurrentTool,"/tool/get_current_tool",GetCurrentTool.Request(),timeout=2.)
            home = arm.get_tcp()
            if (not tcp.success or not tool.success or tcp.info!="Robotiq_2F_85"
                    or tool.info!="Tool Weight" or home is None
                    or dist(home[:3],(-4.45,367.23,250.48))>.5
                    or dist(arm.get_joints(),positions["HOME"]["joint"])>.2):
                raise RuntimeError("공구 또는 HOME 불일치")
            adaptive_trial(arm)
            return
        if "--hold-z-trial" in sys.argv[2:]:
            resume_approach = "--hold-z-resume" in sys.argv[2:]
            resume_grasp = "--hold-z-held" in sys.argv[2:]
            expected = "HOLDZ_GRASP" if resume_grasp else "HOLDZ_PAUSE" if resume_approach else "PRESS_AWAY"
            if (not arm.level_upper or len(sys.argv)!=(5 if resume_approach or resume_grasp else 4)
                    or arm.at!=expected or (resume_approach and resume_grasp)):
                raise RuntimeError("한 장 회전 시험은 레버 대기점에서만 시작")
            require_idle(arm)
            hold_z_trial(arm,resume_approach=resume_approach,resume_grasp=resume_grasp)
            return
        if fast:
            if not resume_lower:
                arm.prepare_raised_trays()
            stationary = arm.srv(CheckMotion, "/motion/check_motion", CheckMotion.Request())
            if not stationary.success or stationary.status != 0:
                raise RuntimeError("대기 중인 로봇이 아닙니다")
            print("START_CHECK", arm.at, arm.get_tcp(), flush=True)
            if resume_lower:
                print("AT_LOWER", flush=True)
                if sys.stdin.readline().strip() != "RETURN":
                    return
                arm.at = "B_ABOVE"
                arm.movej("PRESS_AWAY", slow=True)
                if dist(arm.get_tcp()[:3], SLOT_APPROACH_START) > 2.5:
                    raise RuntimeError("레버 대기 위치 불일치")
            if run_continuous(arm, sys.stdin, fast=True, held_side=held_side,
                              resume_descent=resume_descent,resume_corner=resume_corner) is False:
                raise RuntimeError(arm.feed_failure)
            return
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
        print("HALLI_PAUSED", arm.at, flush=True)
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
