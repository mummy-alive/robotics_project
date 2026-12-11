"""Replay all six calibrated SO-101 joint channels from a Studio recording."""

from bisect import bisect_right
import math
from time import monotonic

import halli_motion as motion

DEG_PER_TICK = 360 / 4096
GRIPPER = "gripper"
GRIPPER_MODEL_TRAVEL = .78
START_LIMIT_DEG = 15
START_LIMIT_PERCENT = 20
CONTROL_INTERVAL = .04
LABELS = dict(zip(motion.NAMES, ("베이스", "어깨", "팔꿈치", "손목 굽힘", "손목 회전", "그리퍼")))


def units(value, joint, limits):
    low, high = limits[joint]
    if joint == GRIPPER:
        return (value - low) * 100 / (high - low)
    return (value - (low + high) / 2) * DEG_PER_TICK


def ticks(value, joint, limits):
    low, high = limits[joint]
    if joint == GRIPPER:
        return round(low + value * (high - low) / 100)
    return round((low + high) / 2 + value / DEG_PER_TICK)


def frame_actions(frame):
    stored = frame.get("actions")
    if stored is not None:
        return {joint: float(stored[joint]) for joint in motion.NAMES}
    pose = frame["radians"]
    return {
        joint: (float(pose[joint]) * 100 / GRIPPER_MODEL_TRAVEL if joint == GRIPPER
                else math.degrees(pose[joint])) for joint in motion.NAMES
    }


def adapt_targets(recorded, limits, current):
    offsets = {joint: [value[joint] - recorded[0][joint] for value in recorded] for joint in motion.NAMES}
    # The roll encoder wraps at the end of a turn.
    for index in range(1, len(recorded)):
        delta = motion.position_delta(recorded[index]["wrist_roll"], recorded[index - 1]["wrist_roll"])
        offsets["wrist_roll"][index] = offsets["wrist_roll"][index - 1] + delta
    joints = [joint for joint in motion.NAMES if joint != GRIPPER or
              max(offsets[joint]) - min(offsets[joint]) > 4]
    if max(abs(x) for joint in joints for x in offsets[joint]) <= 4:
        raise ValueError("이 녹화에는 재생할 관절 움직임이 없어요.")
    if any(not limits[joint][0] <= current[joint] <= limits[joint][1] for joint in joints):
        raise ValueError("움직일 관절의 현재 자세가 보정 범위를 벗어나 있어요.")
    factor = 1.
    for joint in joints:
        low, high = limits[joint]
        increase = max(offsets[joint])
        decrease = -min(offsets[joint])
        if increase > 0:
            factor = min(factor, (high - current[joint]) / increase)
        if decrease > 0:
            factor = min(factor, (current[joint] - low) / decrease)
    if max(abs(x) for joint in joints for x in offsets[joint]) * factor <= 4:
        raise ValueError("현재 자세에서는 이 방향으로 움직일 여유가 없어요.")
    poses = [
        {joint: current[joint] + round(factor * offsets[joint][index]) for joint in joints}
        for index in range(len(recorded))
    ]
    return poses, joints, factor


def plan(clip, limits, current, device=None, mode="full"):
    """Keep recorded absolute positions, or fit all measured deltas by one scale."""
    same_arm = clip["source"] == "팔로워 녹화"
    if not same_arm and clip["source"] != "리더 녹화":
        raise ValueError("이전 손목 시험 파일은 8° 손목 테스트로 재생할 수 있어요.")
    if not limits or not current:
        raise ValueError("팔로워 연결이 필요해요.")
    if same_arm and (not device or clip.get("sourceDevice") != device):
        raise ValueError("녹화한 팔로워와 현재 팔로워의 보정 정보가 달라요.")
    for joint in motion.NAMES:
        low, high = limits[joint]
        if not 0 <= low < high <= 4095:
            raise ValueError(f"{LABELS[joint]} 보정 범위를 확인해 주세요.")

    frames = clip["frames"]
    try:
        times = [float(frame["t"]) for frame in frames]
        if same_arm:
            targets = [{joint: int(frame["raw"][joint]) for joint in motion.NAMES} for frame in frames]
            actions = [{joint: units(raw, joint, limits) for joint, raw in frame.items()} for frame in targets]
        else:
            actions = [frame_actions(frame) for frame in frames]
    except (KeyError, ValueError, TypeError, OverflowError) as exc:
        raise ValueError("녹화에 관절 6개가 모두 들어 있어야 해요.") from exc
    if (
        len(times) < 10 or not 0 <= times[0] < times[-1] <= 7
        or any(not 0 < b - a <= .25 for a, b in zip(times, times[1:]))
        or any(not math.isfinite(value) for frame in actions for value in frame.values())
    ):
        raise ValueError("녹화의 관절값이나 시간 간격이 올바르지 않아요.")

    if not same_arm:
        targets = [{joint: ticks(value, joint, limits) for joint, value in frame.items()} for frame in actions]
    joints = list(motion.NAMES)
    factor = 1.
    if mode == "adapted":
        targets, joints, factor = adapt_targets(targets, limits, current)
        actions = [{joint: units(raw, joint, limits) for joint, raw in frame.items()} for frame in targets]
    ranges = []
    start = []
    for joint in joints:
        low, high = limits[joint]
        furthest = max((frame[joint] for frame in targets), key=lambda v: max(low - v, v - high))
        if not low <= furthest <= high:
            ranges.append({
                "joint": joint,
                "actual": round(units(furthest, joint, limits), 1),
                "min": round(units(low, joint, limits), 1),
                "max": round(units(high, joint, limits), 1),
            })
        initial = actions[0][joint]
        here = units(current[joint], joint, limits)
        tolerance = START_LIMIT_PERCENT if joint == GRIPPER else START_LIMIT_DEG
        start.append({"joint": joint, "target": round(initial, 1), "current": round(here, 1),
                      "aligned": abs(initial - here) <= tolerance})

    rates = {joint: 65 if joint == GRIPPER else 40 for joint in joints}
    time_scale = 1.0
    for i, (before, after) in enumerate(zip(actions, actions[1:])):
        delta = times[i + 1] - times[i]
        ratio = max(abs(after[joint] - before[joint]) / delta / rates[joint] for joint in joints)
        time_scale = max(time_scale, ratio)
    issues = []
    if ranges:
        issues.append("팔로워 관절 범위를 벗어난 구간이 있어요.")
    if any(not limits[joint][0] <= current[joint] <= limits[joint][1] for joint in joints):
        issues.append("팔로워의 현재 자세가 보정 범위를 벗어나 있어요.")
    if not all(joint["aligned"] for joint in start):
        issues.append("팔로워를 녹화 첫 자세에 가깝게 맞춰 주세요.")
    duration = (times[-1] - times[0]) * time_scale
    if duration > 60:
        issues.append("동작 변화가 너무 빠른 구간이 있어요. 천천히 다시 녹화해 주세요.")
    report = {
        "ready": not issues,
        "issues": issues,
        "ranges": ranges,
        "start": start,
        "duration": round(duration, 1),
        "speed": round(1 / time_scale, 2),
        "same_arm": same_arm,
        "mode": mode,
        "scale_percent": round(factor * 100),
        "joint_count": len(joints),
    }
    return report, {"times": [(t - times[0]) * time_scale for t in times], "targets": targets, "joints": joints}


def interpolate(start, end, portion):
    return {joint: round(start[joint] + portion * (end[joint] - start[joint]))
            for joint in end}


def goal_at(track, elapsed):
    times = track["times"]
    targets = track["targets"]
    if elapsed >= times[-1]:
        return targets[-1]
    index = max(0, bisect_right(times, elapsed) - 1)
    phase = (elapsed - times[index]) / (times[index + 1] - times[index])
    return interpolate(targets[index], targets[index + 1], max(0, phase))


def read_pose(bus):
    try:
        return bus.sync_read("Present_Position", normalize=False, num_retry=1)
    except (OSError, RuntimeError):
        return {joint: motion.read(bus, "Present_Position", joint) for joint in motion.NAMES}


def execute(clip, cancelled, on_position, mode="full", trace=None):
    """Replay once with feedback, position checks and cleanup on error or cancel."""
    port = motion.find_port("follower")
    if trace is None:
        trace = {}
    observations = []
    trace.update(mode=mode, port=port, frames=observations, stage="검사")
    with motion.open_bus(port) as bus:
        limits = {
            joint: tuple(motion.read(bus, register, joint)
                         for register in ("Min_Position_Limit", "Max_Position_Limit"))
            for joint in motion.NAMES
        }
        start = read_pose(bus)
        device = {"port": port, "homing": [motion.read(bus, "Homing_Offset", joint) for joint in motion.NAMES]}
        report, track = plan(clip, limits, start, device, mode)
        if not report["ready"]:
            raise ValueError(" ".join(report["issues"]))
        joints = track["joints"]
        trace.update(joints=joints, start=start, scale_percent=report["scale_percent"])
        if any(motion.read(bus, "Torque_Enable", joint) or motion.read(bus, "Operating_Mode", joint)
               for joint in joints):
            raise RuntimeError("재생할 관절의 토크가 꺼져 있고 위치 제어 모드여야 해요.")
        if cancelled.is_set():
            raise RuntimeError("시작 전에 재생을 중지했어요.")

        body_max = gripper_max = 0.0
        strikes = 0

        def phase(duration, target_at, name):
            nonlocal body_max, gripper_max, strikes
            # Keep the order and rate of targets if a serial read overruns a cycle.
            elapsed = 0
            while True:
                began = monotonic()
                if cancelled.is_set():
                    raise RuntimeError("팔로워 재생을 중지했어요.")
                target = target_at(elapsed)
                trace["stage"] = name
                bus.sync_write("Goal_Position", target, normalize=False)
                actual = read_pose(bus)
                errors = {joint: abs(units(target[joint], joint, limits) - units(actual[joint], joint, limits))
                          for joint in joints}
                body_error = max((errors[joint] for joint in joints if joint != GRIPPER), default=0)
                gripper_error = errors.get(GRIPPER, 0)
                strikes = strikes + 1 if body_error > 9 or gripper_error > 18 else 0
                body_max, gripper_max = max(body_max, body_error), max(gripper_max, gripper_error)
                observations.append({"phase": name, "t": round(elapsed, 3), "target": target, "actual": actual})
                on_position(actual, limits)
                if strikes >= 5:
                    joint = max(errors, key=lambda name: errors[name] / (18 if name == GRIPPER else 9))
                    unit = "%p" if joint == GRIPPER else "°"
                    trace["failing_joint"] = joint
                    try:
                        trace["reported_goal"] = motion.read(bus, "Goal_Position", joint)
                    except (OSError, RuntimeError):
                        trace["reported_goal"] = None
                    raise RuntimeError(f"{LABELS[joint]} 실측이 목표에서 {errors[joint]:.1f}{unit} 벗어나 재생을 멈췄어요.")
                if elapsed >= duration:
                    break
                if cancelled.wait(max(0, CONTROL_INTERVAL - (monotonic() - began))):
                    raise RuntimeError("팔로워 재생을 중지했어요.")
                elapsed = min(duration, round(elapsed + CONTROL_INTERVAL, 8))

        trace["stage"] = "시작 위치 확인"
        for joint in joints:
            bus.write("Goal_Position", joint, start[joint], normalize=False, num_retry=1)
            last_goal = motion.read(bus, "Goal_Position", joint)
            if last_goal != start[joint]:
                trace.update(failing_joint=joint, reported_goal=last_goal)
                raise RuntimeError(f"{LABELS[joint]}이 현재 위치를 시작 목표로 저장하지 못했어요.")
        try:
            trace["stage"] = "토크 켜기"
            bus.enable_torque(joints, num_retry=2)
            actual = read_pose(bus)
            observations.append({"phase": "torque", "t": 0, "target": {j: start[j] for j in joints}, "actual": actual})
            on_position(actual, limits)
            for joint in joints:
                if abs(units(actual[joint], joint, limits) - units(start[joint], joint, limits)) > (
                    8 if joint == GRIPPER else 4
                ):
                    trace["failing_joint"] = joint
                    raise RuntimeError(f"토크를 켜자 {LABELS[joint]}이 시작 위치에서 벗어나 재생을 멈췄어요.")
            if mode == "full":
                phase(1.0, lambda t: interpolate(start, track["targets"][0], t), "approach")
            phase(track["times"][-1], lambda t: goal_at(track, t), "recording")
            phase(.32, lambda t: track["targets"][-1], "settle")
        finally:
            bus.disable_torque(joints, num_retry=2)

    trace.update(status="completed", motion_seconds=report["duration"],
                 max_body_error_deg=round(body_max, 2), max_gripper_error_percent=round(gripper_max, 2))
    return trace
