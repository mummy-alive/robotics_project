"""Run either button from the standby positions captured on the station."""

import json
from time import monotonic, sleep

import button_motion as robot


STANDBY_FILE = robot.RECORDINGS / "button-standby.json"
READY_TOLERANCE = 27
PRESS_INTERVAL = .043
PRESS_STEPS = 16
PRESS_DEADLINE = .72
LIFT_LEAD = 101
LIFT_TOLERANCE = 7
MOTOR_LIMITS = {
    "red": (70, {"shoulder_lift": 510}),
    "gray": (49, {"shoulder_lift": 475, "elbow_flex": 505}),
}


def load():
    try:
        return json.loads(STANDBY_FILE.read_text())
    except FileNotFoundError:
        return {}


def check_device(bus, device, arm, profile):
    robot.check_position_mode(bus, device, arm)
    if device["homing"] != profile["homing"] or set(profile["goals"]) != set(arm.actuators):
        raise ValueError("저장된 대기 자세의 팔 또는 관절 보정이 달라요.")
    if not set(arm.actuators).issubset(robot.enabled_joints(bus)):
        raise RuntimeError("팔의 대기 자세를 유지하는 토크가 꺼져 있어요.")
    limits = robot.read_limits(bus)
    if set(profile["raw"]) != set(robot.motion.NAMES):
        raise ValueError("대기 자세의 관절 위치가 빠져 있어요.")
    if "guided" in profile:
        from red_action import check_guided

        check_guided(profile["guided"], profile["raw"], limits)
    stroke = profile.get("stroke")
    if stroke:
        axes = set(stroke["bottom"])
        if (not axes or not axes.issubset(arm.actuators)
                or axes != set(stroke["contact"]) or axes != set(stroke["lift_floor"])):
            raise ValueError("버튼 누름과 올림에 사용할 관절이 맞지 않아요.")
        if any(not (stroke["lift_floor"][j] <= profile["goals"][j]
                    <= profile["raw"][j] < stroke["contact"][j] <= stroke["bottom"][j]) for j in axes):
            raise ValueError("저장된 버튼 동작의 이동 방향을 확인할 수 없어요.")
    targets = (profile["raw"], profile["goals"], *(stroke.values() if stroke else ()))
    if any(type(value) is not int or not limits[j][0] <= value <= limits[j][1]
           for positions in targets for j, value in positions.items()):
        raise ValueError("저장된 관절 위치가 팔의 보정 범위를 벗어났어요.")


def at_standby(pose, profile):
    moving = profile.get("stroke", {}).get("bottom", {})
    return all(abs(robot.motion.position_delta(pose[j], value)) <= (14 if j in moving else READY_TOLERANCE)
               for j, value in profile["raw"].items())


def check_standby(bus, profile):
    pose = robot.full_replay.read_pose(bus)
    if not at_standby(pose, profile):
        raise RuntimeError("팔이 지금 저장한 버튼 위 대기 자세에서 벗어났어요.")
    return pose


def check_motors(bus, color):
    voltage, loads = MOTOR_LIMITS[color]
    read = robot.motion.read
    for joint, limit in loads.items():
        if (read(bus, "Status", joint) or read(bus, "Present_Voltage", joint) < voltage
                or abs(read(bus, "Present_Load", joint)) > limit):
            raise RuntimeError(f"{joint} 모터가 버튼 동작 중 허용 범위를 벗어났어요.")


def lift(bus, color, profile):
    ready = profile["raw"]
    hold = profile["goals"]
    floor = profile["stroke"]["lift_floor"]
    deadline = monotonic() + 1.5
    while monotonic() < deadline:
        actual = robot.full_replay.read_pose(bus)
        still_down = [joint for joint in floor if actual[joint] > ready[joint] + LIFT_TOLERANCE]
        if not still_down:
            bus.sync_write("Goal_Position", {joint: hold[joint] for joint in floor}, normalize=False)
            sleep(.13)
            check_motors(bus, color)
            return check_standby(bus, profile)
        goals = {joint: max(floor[joint], actual[joint]-LIFT_LEAD) if joint in still_down else hold[joint]
                 for joint in floor}
        bus.sync_write("Goal_Position", goals, normalize=False)
        sleep(.044)
        check_motors(bus, color)
    raise RuntimeError("저장한 대기 높이까지 올라오지 못했어요. 올림 목표를 유지 중이에요.")


def park(bus, color, profile):
    pose = robot.full_replay.read_pose(bus)
    if at_standby(pose, profile):
        return pose
    if color == "red" and "guided" in profile:
        from red_action import guided_press

        return guided_press(bus, profile, monotonic(), park_only=True)
    stroke = profile.get("stroke")
    if not stroke:
        return check_standby(bus, profile)
    moving = stroke["bottom"]
    if (any(abs(robot.motion.position_delta(pose[j], value)) > READY_TOLERANCE
            for j, value in profile["raw"].items() if j not in moving)
            or any(not profile["raw"][j]-14 <= pose[j] <= goal+14 for j, goal in moving.items())):
        raise RuntimeError("팔의 현재 자세가 저장한 올림 경로에서 벗어났어요.")
    return lift(bus, color, profile)


def press(bus, color, profile, received):
    if color == "red" and "guided" in profile:
        from red_action import guided_press

        check_standby(bus, profile)
        return guided_press(bus, profile, received)
    stroke = profile.get("stroke")
    if not stroke:
        raise RuntimeError("이 대기 자세에서 버튼 누름 경로가 아직 설정되지 않았어요.")
    actual = check_standby(bus, profile)
    check_motors(bus, color)
    bottom, contact = stroke["bottom"], stroke["contact"]
    initial = {joint: min(goal, actual[joint]-10) for joint, goal in bottom.items()}
    started = monotonic()
    sent = None
    reached = False
    try:
        for step in range(PRESS_STEPS):
            sleep(max(0, started + PRESS_INTERVAL * step - monotonic()))
            phase = step / (PRESS_STEPS - 1)
            goals = {joint: round(initial[joint] + (goal-initial[joint]) * phase) for joint, goal in bottom.items()}
            bus.sync_write("Goal_Position", goals, normalize=False)
            if sent is None:
                sent = monotonic()
            actual = robot.full_replay.read_pose(bus)
            check_motors(bus, color)
            if all(actual[j] >= goal for j, goal in contact.items()):
                reached = True
                break
        while not reached and monotonic() < started + PRESS_DEADLINE:
            actual = robot.full_replay.read_pose(bus)
            reached = all(actual[j] >= goal for j, goal in contact.items())
            if not reached:
                sleep(.012)
    finally:
        if sent is not None:
            raised = monotonic()
            lift(bus, color, profile)
    if not reached:
        raise RuntimeError("저장한 누름 깊이까지 도달하지 못해 대기 자세로 돌아왔어요.")
    label = "회색" if color == "gray" else "빨간"
    return (f"{label} 버튼 동작 완료 · 첫 모터 명령 {(sent-received)*1000:.0f}ms"
            f" · 올림 시작 {raised-sent:.2f}초 · 대기 자세 복귀 확인")
