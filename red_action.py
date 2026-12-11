"""Replay the red button's approach once and keep the arm raised afterward."""

from math import ceil
from time import monotonic, sleep

import button_motion as robot


GUIDED_AXES = ("shoulder_lift", "elbow_flex", "wrist_flex")
GUIDED_POLL = .014
GUIDED_LEAD = 400
GUIDED_CONTACT_LEAD = 158
EXTENDED_ELBOW_TOLERANCE = 46
FREE_APPROACH_RATE = 1.15


def check_guided(track, ready, limits):
    times, targets = track["times"], track["targets"]
    if (len(times) != len(targets) or len(times) < 2 or times[0] != 0
            or not all(0 <= a < b <= 5 for a, b in zip(times, times[1:]))
            or targets[0] != ready
            or any(set(target) != set(ready) for target in targets)
            or any(type(value) is not int or not limits[joint][0] <= value <= limits[joint][1]
                   for target in targets for joint, value in target.items())):
        raise ValueError("빨간 팔의 저장 경로가 대기 자세 또는 모터 범위와 맞지 않아요.")
    if (not 0 < track["close_at"] < times[-1]
            or not 0 <= track.get("lead_in", 0.) <= .1
            or not ready["shoulder_lift"] < track["contact_depth"] <= targets[-1]["shoulder_lift"]
            or ("reach_at" in track and (track["reach_at"] != times[-2]
                or not targets[-2]["shoulder_lift"] <= track["release_depth"] < track["contact_depth"]))
            or any(not limits[j][0] <= lo <= min(t[j] for t in targets)
                       <= max(t[j] for t in targets) <= hi <= limits[j][1]
                   for j, (lo, hi) in track["bounds"].items())
            or set(track["bounds"]) != set(ready)):
        raise ValueError("빨간 버튼의 누름 위치 또는 추종 범위가 맞지 않아요.")


def guided_press(bus, profile, received, *, park_only=False, trace=None):
    """Follow the measured approach and reverse it as soon as the press pose is reached."""
    track = profile["guided"]
    duration = track["times"][-1]
    initial = robot.full_replay.read_pose(bus)
    actual = initial
    cursor = 0.
    fixed = {joint for joint, value in track["targets"][0].items()
             if all(pose[joint] == value for pose in track["targets"])}
    if park_only:
        candidates = (duration * n / 150 for n in range(151))
        cursor = min(candidates, key=lambda t: robot.joint_distance(
            actual, robot.full_replay.goal_at(track, t)))
        if robot.joint_distance(actual, robot.full_replay.goal_at(track, cursor)) > 140:
            raise RuntimeError("빨간 팔의 현재 위치가 녹화된 복귀 경로를 벗어났어요.")
    started = monotonic()
    sent = None
    health_at = started
    result = trace if trace is not None else {}
    result.update(approach=[], lift=[])

    def check_health(now):
        nonlocal health_at
        if now < health_at:
            return
        for register, valid in (
            ("Present_Voltage", lambda value: value >= 70),
            ("Status", lambda value: value == 0),
        ):
            values = bus.sync_read(register, GUIDED_AXES, normalize=False)
            if not all(map(valid, values.values())):
                raise RuntimeError(f"빨간 팔 {register} 상태를 확인했어요. {values}")
        health_at = now + .07

    def move(destination, phase, tolerance, contact_depth=None, *, extending=False):
        nonlocal cursor, actual, health_at, sent
        direction = 1 if destination > cursor else -1
        deadline = monotonic() + abs(destination - cursor) * 4 + (.36 if contact_depth else .70)
        if phase == "lift":
            deadline = max(deadline, monotonic() + 1.4)
        lead_in = 0. if park_only else track.get("lead_in", 0.)
        last = monotonic() - GUIDED_POLL - lead_in
        final = robot.full_replay.goal_at(track, destination)
        endpoint_at = None
        while (now := monotonic()) < deadline:
            step = now - last
            if extending and cursor < track["close_at"]:
                # Accelerate only the recorded free-space segment before the cap.
                free_time = (track["close_at"] - cursor) / FREE_APPROACH_RATE
                step += min(step, free_time) * (FREE_APPROACH_RATE - 1.)
            proposed = destination if step >= abs(destination - cursor) else cursor + direction * step
            target = robot.full_replay.goal_at(track, proposed)
            near_button = max(cursor, proposed) >= track["close_at"]
            lead = GUIDED_CONTACT_LEAD if near_button and "reach_at" not in track else GUIDED_LEAD
            if robot.joint_distance(actual, target) <= lead:
                cursor = proposed
            else:
                target = robot.full_replay.goal_at(track, cursor)
            goal = target
            if near_button:
                goal = {}
                for joint, value in target.items():
                    lo, hi = track["bounds"][joint]
                    lag = 0 if joint in fixed else robot.motion.position_delta(value, actual[joint])
                    goal[joint] = max(lo, min(hi, value + round(.9 * lag)))
            bus.sync_write("Goal_Position", goal, normalize=False)
            if sent is None:
                sent = monotonic()
            sleep(max(0, now + GUIDED_POLL - monotonic()))
            actual = robot.full_replay.read_pose(bus)
            result[phase].append((round(monotonic() - started, 4), goal, actual))
            if (extending and cursor >= destination - .045
                    and abs(actual["elbow_flex"] - final["elbow_flex"]) <= EXTENDED_ELBOW_TOLERANCE
                    and abs(actual["shoulder_pan"] - final["shoulder_pan"]) <= 22):
                return
            if (cursor == destination and (contact_depth is None or actual["shoulder_lift"] >= contact_depth)
                    and all(
                    abs(robot.motion.position_delta(actual[j], value)) <= tolerance
                    for j, value in final.items())):
                return
            if phase == "approach" and cursor == destination:
                endpoint_at = now if endpoint_at is None else endpoint_at
                if now - endpoint_at >= .27:
                    break
            check_health(now)
            last = now
        raise RuntimeError(f"빨간 팔 {'누름' if phase == 'approach' else '복귀'} 목표에 도달하지 못했어요. {actual}")

    def tap(pressing):
        nonlocal cursor, actual
        cursor = duration if pressing else track["reach_at"]
        phase = "approach" if pressing else "lift"
        target = robot.full_replay.goal_at(track, cursor)
        bus.sync_write("Goal_Position", target, normalize=False)
        deadline = monotonic() + (.52 if pressing else .68)
        while (now := monotonic()) < deadline:
            actual = robot.full_replay.read_pose(bus)
            result[phase].append((round(monotonic() - started, 4), target, actual))
            shoulder = actual["shoulder_lift"]
            if pressing and shoulder >= track["contact_depth"]:
                return
            if not pressing and shoulder <= track["release_depth"]:
                return
            check_health(now)
            sleep(max(0, now + .012 - monotonic()))
        raise RuntimeError(f"빨간 버튼 {'누름' if pressing else '올림'} 깊이를 확인하지 못했어요. {actual}")

    if park_only:
        move(0., "lift", 18)
        bus.sync_write("Goal_Position", profile["goals"], normalize=False)
        return actual

    try:
        if "reach_at" in track:
            move(track["reach_at"], "approach", 33, extending=True)
            tap(True)
        else:
            move(duration, "approach", track.get("contact_tolerance", 22), track.get("contact_depth"))
    finally:
        raised = monotonic()
        if sent is not None:
            if "reach_at" in track and cursor > track["reach_at"]:
                tap(False)
            move(0., "lift", 18)
            bus.sync_write("Goal_Position", profile["goals"], normalize=False)
    finished = monotonic()
    result.update(press_seconds=raised - sent, total_seconds=finished - sent, final=actual)
    return (f"빨간 버튼 동작 완료 · 첫 모터 명령 {(sent-received)*1000:.0f}ms"
            f" · 누름 {raised-sent:.2f}초 · 대기 자세 복귀 {finished-sent:.2f}초")


def press_plan(track, limits, arm):
    axis = arm.press_joint
    saved = track.get("transferred_action")
    if saved is None:
        path = robot.tap_track(track, limits, arm)
        duration = path["times"][-1]
        count = max(1, ceil(duration / robot.PERIOD))
        times = [duration * i / count for i in range(count + 1)]
        targets = [robot.full_replay.goal_at(path, t) for t in times]
        travel = targets[-1][axis] - targets[0][axis]
        contact = targets[-1][axis] - min(robot.CONTACT_TOLERANCE_TICKS, travel // 4)
        return times, targets, duration + robot.PERIOD, contact
    times = [frame["t"] for frame in saved["press"]]
    targets = [frame["raw"] for frame in saved["press"]]
    release_at = saved["release_at"]
    contact = saved["contact_raw"]
    if (not times or times[0] != 0 or not times[-1] < release_at <= 3
            or any(not a < b for a, b in zip(times, times[1:]))
            or any(set(target) != set(arm.actuators) for target in targets)
            or any(not isinstance(value, int) or not limits[j][0] <= value <= limits[j][1]
                   for target in targets for j, value in target.items())
            or not targets[0][axis] < contact <= targets[-1][axis]
            or any(a[axis] > b[axis] for a, b in zip(targets, targets[1:]))):
        raise ValueError("빨간 버튼에 옮긴 관절 동작이 저장된 범위와 달라요.")
    return times, targets, release_at, contact


def play(bus, limits, current, track, arm, *, press, cancelled):
    axis = arm.press_joint
    ready = track["targets"][0]
    read_pose = robot.full_replay.read_pose
    read = robot.motion.read
    anchored = ready[axis]
    min_hold = max(limits[axis][0], anchored - 26)
    if press:
        times, targets, release_at, contact = press_plan(track, limits, arm)
    started = monotonic()
    samples = []

    def sample(phase, commanded):
        actual = read_pose(bus)
        load = read(bus, "Present_Load", axis)
        samples.append({"t": round(monotonic() - started, 4), "phase": phase,
                        "goal": commanded, "raw": actual[axis], "load": load})
        if read(bus, "Status", axis) or read(bus, "Present_Voltage", axis) < 70 or abs(load) > 510:
            raise RuntimeError("빨간 팔 어깨 모터의 상태가 범위를 벗어났어요.")
        return actual

    def lift():
        actual = read_pose(bus)
        goal = max(anchored, actual[axis] - 83)
        floor = anchored
        stable = 0
        for index in range(30):
            goal = max(floor, actual[axis] - 117, goal - 8)
            bus.sync_write("Goal_Position", {**ready, axis: goal}, normalize=False)
            sleep(.055)
            actual = sample("lift", goal)
            clear = robot.at_ready_pose(actual, track, limits, arm)
            stable = stable + 1 if clear else 0
            if stable >= 4:
                return actual
            if index >= 12 and not clear:
                floor = max(min_hold, floor - 4)
        raise RuntimeError("빨간 팔 올림 위치를 확인하지 못했어요. 올림 목표를 유지 중이에요.")

    if cancelled.is_set():
        raise RuntimeError("빨간 팔 동작을 중지했어요.")
    holding = set(arm.actuators).issubset(robot.enabled_joints(bus))
    if not holding:
        bus.sync_write("Goal_Position", {j: current[j] for j in arm.actuators}, normalize=False)
        bus.enable_torque(arm.actuators, num_retry=2)
        if not set(arm.actuators).issubset(robot.enabled_joints(bus)):
            raise RuntimeError("빨간 팔의 유지 토크를 켤 수 없어요.")
    if not holding or not robot.at_ready_pose(current, track, limits, arm):
        lift()
    if not press:
        return

    moved = False
    touched = False
    released_at = None
    final = None
    try:
        approach = monotonic()
        for t, target in zip(times, targets):
            if cancelled.wait(max(0, approach + t - monotonic())):
                raise RuntimeError("빨간 팔 동작을 중지했어요.")
            bus.sync_write("Goal_Position", target, normalize=False)
            moved = True
            next_sample = min(.035, max(0, approach + release_at - monotonic()))
            if cancelled.wait(next_sample):
                raise RuntimeError("빨간 팔 동작을 중지했어요.")
            pose = sample("press", target[axis])
            if pose[axis] >= contact:
                touched = True
                break
        if not touched:
            # Finish this same downward stroke while the motor catches up.
            until = approach + release_at + .12
            while monotonic() < until and not cancelled.wait(.015):
                if sample("press", targets[-1][axis])[axis] >= contact:
                    touched = True
                    break
    finally:
        if moved:
            released_at = round(monotonic() - started, 4)
            try:
                final = lift()
            finally:
                robot.motion.write_json(robot.RECORDINGS / "red" / "last-replay.json", {
                    "contact_raw": contact, "released_at": released_at, "reached_contact_pose": touched,
                    "returned": final is not None, "frames": samples,
                })
    if not touched:
        raise RuntimeError("빨간 팔이 저장된 누름 위치까지 도달하지 못해 올림 자세로 돌아왔어요.")
