"""Hand-teach and replay measured SO-101 joint trajectories for the gray button."""

from datetime import datetime
import json
import select
import signal
import sys
from threading import Event
from time import monotonic, sleep


from button_motion import ARMS, PERIOD, RECORDINGS, enabled_joints, full_replay, motion, read_limits, replay_plan


STATION = RECORDINGS / "gray"
BODY = ARMS["green"].actuators
PRESS_AXES = ("shoulder_lift", "elbow_flex")


def difference(a, b):
    return max(abs(motion.position_delta(a[j], b[j])) for j in BODY)


def timed_path(frames, limits, speed=40):
    poses = [f["raw"] for f in frames]
    times = [0.]
    for a, b in zip(frames, frames[1:]):
        seconds = max(abs(full_replay.units(b["raw"][j], j, limits) -
                          full_replay.units(a["raw"][j], j, limits)) / speed for j in BODY)
        times.append(times[-1] + max(seconds, b["t"]-a["t"], .001))
    return {"targets": poses, "times": times}


def plan(clip, device, limits, current):
    if (clip.get("format") != "so101-hand-guided-v1" or clip.get("button") != "gray"
            or clip["events"]["completion"] != "operator_confirmed_press_and_lift"
            or clip["sourceDevice"]["homing"] != device["homing"] or limits != clip["limits"]
            or tuple(clip["actuators"]) != BODY):
        raise ValueError("회색 버튼 시연의 팔·관절 보정 또는 눌림 확인 기록이 달라요.")
    frames = clip["frames"]
    ref = frames[0]["raw"]
    replay_plan({**clip, "sourceDevice": device}, limits, ref, device)
    lift = clip["events"]["liftFrame"]
    if not 1 <= clip["events"]["peakJointFrame"] < lift < len(frames):
        raise ValueError("시연의 누름과 올림 구간을 확인할 수 없어요.")
    if any(not limits[j][0] <= current[j] <= limits[j][1] for j in motion.NAMES):
        raise ValueError("현재 자세가 관절 보정 범위를 벗어났어요.")
    if max(abs(f["raw"]["gripper"]-current["gripper"]) for f in frames) > 38:
        raise ValueError("손 시연에서 사용한 그리퍼 벌림 상태와 달라요.")
    entry = [current]
    if difference(current, ref) > 45:
        # A take can end nearer the button while the operator lets go. Start by
        # following only the observed lift, from the closest matching posture.
        i = min(range(lift, len(frames)), key=lambda k: difference(current, frames[k]["raw"]))
        if difference(current, frames[i]["raw"]) > 27 or difference(frames[-1]["raw"], ref) > 58:
            raise ValueError("현재 팔이 시연에서 기록한 시작 또는 복귀 경로 밖에 있어요.")
        entry.extend(f["raw"] for f in frames[i:])
    entry.append(ref)
    pre = [{"t": i*.02, "raw": q} for i, q in enumerate(entry)]
    return timed_path(pre, limits, 13), {"times": [f["t"] for f in frames], "targets": [f["raw"] for f in frames]}


def hold_here(bus, joints):
    pose = full_replay.read_pose(bus)
    if joints:
        bus.sync_write("Goal_Position", {j: pose[j] for j in joints}, normalize=False)
        if any(motion.read(bus, "Goal_Position", j) != pose[j] for j in joints):
            raise RuntimeError("현재 자세의 유지 목표를 확인할 수 없어요.")
    return pose


def drive(bus, path, stopped):
    started = monotonic()
    duration = path["times"][-1]
    lag = 0
    while True:
        tick = monotonic()
        if stopped.is_set():
            raise RuntimeError("회색 버튼 동작을 중단했어요.")
        elapsed = min(tick-started, duration)
        q = full_replay.goal_at(path, elapsed)
        bus.sync_write("Goal_Position", {j: q[j] for j in BODY}, normalize=False)
        actual = full_replay.read_pose(bus)
        error = difference(actual, q)
        lag = lag+1 if error > 42 else 0
        axes = ("shoulder_lift", "elbow_flex", "wrist_flex")
        if (lag >= 3 or error > 65 or any(abs(motion.read(bus, "Present_Load", j)) > 485
                                        or motion.read(bus, "Status", j) for j in axes)):
            raise RuntimeError("팔이 녹화 궤적을 따라오지 못해 현재 자세에서 멈췄어요.")
        if elapsed >= duration:
            return actual
        stopped.wait(max(0, min(PERIOD, duration-elapsed) - (monotonic()-tick)))


def load_action():
    path = max(STATION.glob("*/motion.json"), key=lambda f: f.stat().st_mtime_ns, default=None)
    if path is None:
        raise ValueError("회색 버튼의 손 시연 액션이 아직 없어요.")
    clip = json.loads(path.read_text())
    saved = path.with_name("powered_return.json")
    profile = json.loads(saved.read_text()) if saved.is_file() else None
    return clip, profile if profile and "replay" in profile else None


def check_device(bus, device, clip, profile):
    if ([motion.read(bus, "Homing_Offset", j) for j in motion.NAMES] != device["homing"]
            or any(motion.read(bus, "Operating_Mode", j) for j in BODY)
            or set(enabled_joints(bus)) != set(BODY)):
        raise ValueError("초록 팔의 보정, 제어 모드 또는 유지 상태가 달라요.")
    limits = read_limits(bus)
    plan(clip, device, limits, clip["frames"][0]["raw"])
    if profile is not None:
        if profile["homing"] != device["homing"]:
            raise ValueError("회색 버튼 동작의 모터 보정값이 달라요.")
        replay = profile["replay"]
        steps = replay["press"]
        times = [step["t"] for step in steps]
        if (not times or times[0] != 0 or not times[-1] < replay["release_at"] <= 3
                or any(not a < b for a, b in zip(times, times[1:]))):
            raise ValueError("회색 버튼의 관절 재생 시각을 확인할 수 없어요.")
        actions = [step["goals"] for step in steps]
        if any(set(goals) != set(PRESS_AXES) for goals in actions):
            raise ValueError("회색 버튼의 재생 관절이 저장한 동작과 달라요.")
        actions.append(profile["standby"]["goals"])
        if any(not isinstance(value, int) or not limits[j][0] <= value <= limits[j][1]
               for goals in actions for j, value in goals.items()):
            raise ValueError("회색 버튼의 재생 목표가 보정 범위를 벗어났어요.")
    return limits


def check_standby(bus, profile):
    pose = full_replay.read_pose(bus)
    ready = profile["standby"]["raw"]
    if difference(pose, ready) > 26 or abs(pose["gripper"]-ready["gripper"]) > 38:
        raise RuntimeError("초록 팔이 회색 버튼 위의 저장된 대기 자세에서 벗어났어요.")
    return pose


def check_press_motors(bus):
    for joint, load_limit in zip(PRESS_AXES, (475, 505)):
        if (motion.read(bus, "Status", joint) or motion.read(bus, "Present_Voltage", joint) < 49
                or abs(motion.read(bus, "Present_Load", joint)) > load_limit):
            raise RuntimeError(f"회색 버튼 동작 중 {joint} 모터의 상태가 범위를 벗어났어요.")


def lift_to_standby(bus, standby):
    shoulder, elbow = PRESS_AXES
    hold, ready = standby["goals"], standby["raw"]
    actual = full_replay.read_pose(bus)
    goal = max(hold[elbow], actual[elbow]-83)
    for _ in range(28):
        goal = max(hold[elbow], actual[elbow]-117, goal-8)
        bus.sync_write("Goal_Position", {shoulder: hold[shoulder], elbow: goal}, normalize=False)
        sleep(.055)
        actual = full_replay.read_pose(bus)
        check_press_motors(bus)
        if goal == hold[elbow] and actual[elbow] <= ready[elbow]+12 and difference(actual, ready) <= 26:
            return
    raise RuntimeError("팔의 관절이 저장된 올림 위치에 도달하지 못했어요.")


def park_saved(bus, profile):
    standby = profile["standby"]
    ready = standby["raw"]
    pose = full_replay.read_pose(bus)
    if difference(pose, ready) <= 26:
        return check_standby(bus, profile)
    if (any(abs(pose[j]-ready[j]) > 26 for j in BODY if j not in PRESS_AXES)
            or abs(pose["gripper"]-ready["gripper"]) > 38):
        raise RuntimeError("초록 팔의 손목 또는 팔 방향이 녹화된 대기 경로에서 벗어났어요.")
    if any(not min(ready[j], profile["replay"]["press_pose"][j])-30 <= pose[j]
           <= max(ready[j], profile["replay"]["press_pose"][j])+30 for j in PRESS_AXES):
        raise RuntimeError("초록 팔의 현재 높이가 녹화된 복귀 범위를 벗어났어요.")
    lift_to_standby(bus, standby)
    return check_standby(bus, profile)


def play_saved(bus, profile, stopped, *, received_at=None):
    """Replay the measured press targets and lift right after the last target."""
    received = monotonic() if received_at is None else received_at
    check_standby(bus, profile)
    check_press_motors(bus)
    replay = profile["replay"]
    start = monotonic()
    first_goal = None
    in_position = False
    try:
        for step in replay["press"]:
            if stopped.wait(max(0, start+step["t"]-monotonic())):
                raise RuntimeError("회색 버튼 동작을 중단했어요.")
            goals = step["goals"]
            bus.sync_write("Goal_Position", goals, normalize=False)
            if first_goal is None:
                first_goal = monotonic()-received
            actual = full_replay.read_pose(bus)
            if any(abs(actual[j]-goals[j]) > 85 for j in PRESS_AXES):
                raise RuntimeError("팔이 저장된 누름 관절 명령을 따라오지 못했어요.")
            check_press_motors(bus)
        if stopped.wait(max(0, start+replay["release_at"]-monotonic())):
            raise RuntimeError("회색 버튼 동작을 중단했어요.")
        contact = full_replay.read_pose(bus)
        in_position = all(abs(contact[j]-replay["press_pose"][j]) <= 18 for j in PRESS_AXES)
    finally:
        if first_goal is not None:
            lift_started = monotonic()-received
            lift_to_standby(bus, profile["standby"])
    if not in_position:
        raise RuntimeError("팔이 저장된 누름 위치까지 내려가지 못해 대기 자세로 복귀했어요.")
    return (f"회색 버튼 동작 완료 · 첫 모터 명령 {first_goal*1000:.0f}ms"
            f" · 팔 올림 시작 {lift_started:.2f}초 · 대기 자세 복귀 확인")


def last_action(device, action):
    clip, profile = load_action()
    stopped = Event()
    handlers = {s: signal.signal(s, lambda *_: stopped.set()) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        with motion.open_bus(device["port"]) as bus:
            limits = check_device(bus, device, clip, profile)
            if profile is not None:
                if action == "check":
                    check_standby(bus, profile)
                    print("회색 버튼 위 대기 자세를 확인했어요.")
                elif action == "park":
                    park_saved(bus, profile)
                    print("회색 버튼 위 대기 자세를 유지 중이에요.")
                else:
                    print(play_saved(bus, profile, stopped))
                return
            current = full_replay.read_pose(bus)
            entry, tap = plan(clip, device, limits, current)
            if action == "check":
                print(f"회색 버튼 동작 {len(tap['targets'])}개 관절 샘플 준비됨")
                return
            try:
                if action == "park" or difference(current, tap["targets"][0]) > 45:
                    actual = drive(bus, entry, stopped)
                    if difference(actual, tap["targets"][0]) > 34:
                        raise RuntimeError("팔이 시연의 시작 자세에 도달하지 못했어요.")
                if action == "press":
                    actual = drive(bus, tap, stopped)
                    if difference(actual, tap["targets"][-1]) > 32:
                        raise RuntimeError("팔이 시연의 올라온 자세에 도달하지 못했어요.")
                print("회색 버튼 관절 동작을 재생했어요.")
            except BaseException:
                hold_here(bus, BODY)
                raise
    finally:
        for sig, old in handlers.items():
            signal.signal(sig, old)


def record_by_hand(device):
    with motion.open_bus(device["port"]) as bus:
        if [motion.read(bus, "Homing_Offset", j) for j in motion.NAMES] != device["homing"]:
            raise ValueError("초록 팔의 보정값이 달라요.")
        limits = read_limits(bus)
        enabled = enabled_joints(bus)
        if set(enabled) != set(BODY):
            raise ValueError("초록 팔의 다섯 관절이 자세를 유지하는지 확인해 주세요.")
        input("팔을 손으로 받친 뒤 Enter를 눌러 주세요. ")
        try:
            bus.disable_torque(enabled, num_retry=2)
            if enabled_joints(bus):
                raise RuntimeError("초록 팔 토크 해제를 확인하지 못했어요.")
            input("팔을 시작 위치에 들고 Enter를 누른 뒤 버튼을 한 번 누르고 바로 올려 주세요. ")
            frames = []
            start = monotonic()
            print("관절 녹화 중 · 누르고 올린 뒤 팔을 받친 채 Enter", flush=True)
            while True:
                tick = monotonic()
                frames.append({"t": round(tick-start, 5), "raw": full_replay.read_pose(bus)})
                if select.select([sys.stdin], [], [], 0)[0]:
                    input()
                    break
                sleep(max(0, PERIOD-(monotonic()-tick)))
        finally:
            pose = hold_here(bus, enabled)
            bus.enable_torque(enabled, num_retry=2)
            if set(enabled_joints(bus)) != set(enabled) or difference(full_replay.read_pose(bus), pose) > 26:
                raise RuntimeError("자세 유지를 확인할 수 없어요. 팔을 계속 받쳐 주세요.")
            print("유지 토크가 켜졌어요. 손을 천천히 떼도 돼요.", flush=True)
    stamp = datetime.now().astimezone()
    out = STATION / ("teaching-"+stamp.strftime("%Y%m%d-%H%M%S-%f"))
    out.mkdir(mode=0o700, parents=True)
    (out/"encoders.jsonl").write_text("".join(json.dumps(f)+"\n" for f in frames))
    initial, final = frames[0]["raw"], frames[-1]["raw"]
    moved = [i for i,f in enumerate(frames) if difference(f["raw"],initial) >= 10]
    returning = [i for i,f in enumerate(frames) if difference(f["raw"],final) >= 10]
    if not moved or not returning:
        raise ValueError("관절 움직임이 충분하지 않아요. 원본 관절값은 저장했어요.")
    frames = frames[max(0,moved[0]-3):min(len(frames),returning[-1]+4)]
    if len(frames) < 10:
        raise ValueError("관절 시연이 너무 짧아요. 원본 관절값은 저장했어요.")
    t0 = frames[0]["t"]
    frames = [{"t": round(f["t"]-t0,5), "raw":f["raw"]} for f in frames]
    joint = max(("shoulder_lift", "elbow_flex", "wrist_flex"),
                key=lambda j: max(abs(f["raw"][j]-frames[0]["raw"][j]) for f in frames))
    peak = max(range(len(frames)), key=lambda i: abs(frames[i]["raw"][joint]-frames[0]["raw"][joint]))
    lift = next((i for i in range(peak+1,len(frames)) if abs(frames[i]["raw"][joint]-frames[peak]["raw"][joint])>=8), None)
    if lift is None:
        raise ValueError("관절의 되돌림을 확인하지 못했어요. 원본 관절값은 저장했어요.")
    clip = dict(name="회색 버튼 눌러", button="gray", format="so101-hand-guided-v1", date=stamp.isoformat(),
                source="팔로워 녹화", sourceDevice=device, limits=limits, actuators=list(BODY), frames=frames,
                duration=frames[-1]["t"], samples=len(frames), pressJoint=joint,
                events=dict(completion="operator_confirmed_press_and_lift", peakJointFrame=peak, liftFrame=lift))
    plan(clip,device,limits,frames[0]["raw"])
    motion.write_json(out/"motion.json", clip)
    print(f"회색 버튼 액션 저장 · {out/'motion.json'}")


def run(action, device):
    if action == "record":
        record_by_hand(device)
    else:
        last_action(device, action)
