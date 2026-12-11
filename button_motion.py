"""Record, prepare, and replay button presses for the two SO-101 arms."""

import argparse
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from fcntl import LOCK_EX, LOCK_NB, flock
from glob import glob
import json
from math import ceil
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic, sleep


ROOT = Path(__file__).resolve().parent
LOCAL_STUDIO = Path.home() / "lerobot-card-reader"
STUDIO = Path(os.environ.get("HALLI_CARD_READER", LOCAL_STUDIO if LOCAL_STUDIO.is_dir()
                             else ROOT / "lerobot-card-reader"))
RECORDINGS = ROOT / "recordings"
sys.path[:0] = [str(STUDIO / "gui"), str(STUDIO)]
import full_replay
import halli_motion as motion


PERIOD = 1 / 25
START_TICKS = 12
START_TOLERANCE_DEG = 3
GRIPPER_TOLERANCE_PERCENT = 8
LIFT_DEGREES_PER_SECOND = 4
TAP_DEGREES_PER_SECOND = 40
TAP_GRIPPER_PERCENT_PER_SECOND = 65
CONTACT_TOLERANCE_TICKS = 16
CONTACT_TIMEOUT_SECONDS = 0.20
WAIT_SECONDS = 90
TAKE_SECONDS = 5.8


@dataclass(frozen=True)
class Arm:
    label: str
    calibration_file: str
    press_joint: str
    actuators: tuple[str, ...]
    tracking_degrees: int


ARMS = {
    "red": Arm("빨간", "follower_red.json", "shoulder_lift", motion.NAMES, 7),
    "green": Arm("초록", "follower.json", "elbow_flex", motion.NAMES[:-1], 9),
}


def find_arm(arm):
    path = motion.CALIBRATION / "robots" / "so_follower" / arm.calibration_file
    calibration = json.loads(path.read_text())
    expected = [calibration[joint]["homing_offset"] for joint in motion.NAMES]
    matches = []
    problems = []
    for port in sorted(glob("/dev/cu.usbmodem*")):
        occupied = subprocess.run(
            ["/usr/sbin/lsof", "-t", port, port.replace("/cu.", "/tty.")],
            capture_output=True, text=True, timeout=3,
        )
        if occupied.stdout.strip():
            problems.append(f"{port} 사용 중")
            continue
        try:
            with motion.open_bus(port) as bus:
                homing = [motion.read(bus, "Homing_Offset", joint) for joint in motion.NAMES]
        except (OSError, RuntimeError) as exc:
            problems.append(f"{port} {exc.__cause__ or exc}")
            continue
        if homing == expected:
            matches.append({"port": port, "homing": homing})
    if len(matches) != 1:
        detail = " · ".join(problems)
        raise RuntimeError(f"{arm.label} 팔의 보정값과 일치하는 포트가 {len(matches)}개예요. {detail}".strip())
    return matches[0]


def read_limits(bus):
    return {
        joint: [motion.read(bus, register, joint)
                for register in ("Min_Position_Limit", "Max_Position_Limit")]
        for joint in motion.NAMES
    }


def enabled_joints(bus):
    return [joint for joint in motion.NAMES if motion.read(bus, "Torque_Enable", joint)]


def require_torque_off(bus, arm):
    enabled = enabled_joints(bus)
    if enabled:
        raise RuntimeError(f"{arm.label} 팔의 토크가 켜져 있어요. {', '.join(enabled)}. 팔을 받친 상태에서 토크를 해제해 주세요.")


def joint_distance(pose, reference):
    return max(abs(motion.position_delta(pose[joint], reference[joint])) for joint in motion.NAMES)


def capture_motion(bus, arm):
    initial = full_replay.read_pose(bus)
    before = deque(maxlen=10)
    frames = []
    started = None
    deadline = monotonic() + WAIT_SECONDS
    print(f"READY  {arm.label} 팔로 버튼을 한 번 누르고 5초 안에 처음 자세로 돌아와 주세요.", flush=True)
    while monotonic() < deadline:
        tick = monotonic()
        pose = full_replay.read_pose(bus)
        sample = (tick, pose)
        if started is not None:
            frames.append(sample)
        elif joint_distance(pose, initial) >= START_TICKS and before:
            started = tick
            frames = [*before, sample]
            deadline = started + TAKE_SECONDS
            print("REC  관절 동작을 저장 중이에요.", flush=True)
        else:
            before.append(sample)
        sleep(max(0, PERIOD - (monotonic() - tick)))
    if not frames:
        raise RuntimeError(f"{arm.label} 팔의 움직임이 감지되지 않았어요.")
    first = frames[0][0]
    return [{"t": round(ts - first, 4), "raw": pose} for ts, pose in frames]


def start_camera(path):
    from card_reader import CAMERA

    ffmpeg = Path(sys.executable).with_name("ffmpeg")
    if not ffmpeg.is_file():
        print("FFmpeg를 찾지 못했어요. 관절 녹화를 계속해요.", flush=True)
        return None
    command = [
        str(ffmpeg), "-hide_banner", "-loglevel", "error", "-y",
        "-f", "avfoundation", "-pixel_format", "uyvy422", "-framerate", "30", "-video_size", "1280x720",
        "-i", f"{CAMERA}:none", "-an", "-t", str(WAIT_SECONDS + TAKE_SECONDS + 5),
        "-c:v", "libx264", "-preset", "ultrafast", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(path),
    ]
    camera = subprocess.Popen(command, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    print("D455 RGB 영상을 준비 중이에요.", flush=True)
    return camera


def stop_camera(camera, path):
    if camera is None:
        return False
    try:
        _, errors = camera.communicate(input=b"q\n", timeout=6)
    except subprocess.TimeoutExpired:
        camera.kill()
        _, errors = camera.communicate()
    if camera.returncode == 0 and path.is_file() and path.stat().st_size > 1024:
        return True
    path.unlink(missing_ok=True)
    detail = errors.decode(errors="replace").strip()
    print(f"D455 영상 저장 실패. {detail}", flush=True)
    return False


def replay_plan(clip, limits, current, device):
    full_replay.START_LIMIT_DEG = START_TOLERANCE_DEG
    full_replay.START_LIMIT_PERCENT = GRIPPER_TOLERANCE_PERCENT
    report, track = full_replay.plan(clip, limits, current, device)
    if not report["ready"]:
        raise ValueError(" ".join(report["issues"]))
    return report, track


def prepare_replay(clip, limits, current, device, arm):
    if clip["limits"] != limits:
        raise ValueError(f"녹화 이후 {arm.label} 팔의 관절 범위가 바뀌었어요.")
    reference = clip["frames"][0]["raw"]
    report, track = replay_plan(clip, limits, reference, device)
    if "transferred_action" in clip:
        track["transferred_action"] = clip["transferred_action"]
    joint = arm.press_joint
    within_limits = all(limits[joint][0] <= current[joint] <= limits[joint][1] for joint in motion.NAMES)
    aligned = all(joint_aligned(current, reference, j, limits) for j in motion.NAMES if j != joint)
    lift_start = reference[joint]
    lift_here = current[joint]
    lowest_seen = max(pose[joint] for pose in track["targets"])
    lift_aligned = abs(lift_here - lift_start) * full_replay.DEG_PER_TICK <= START_TOLERANCE_DEG
    if not (within_limits and aligned and (lift_aligned or lift_start <= lift_here <= lowest_seen)):
        raise ValueError(f"{arm.label} 팔의 현재 자세가 녹화된 버튼 동작 범위를 벗어났어요.")

    # Lift clear of the button before aligning the other axes.
    cleared = {**current, joint: lift_start}
    return report, track, cleared


def joint_aligned(actual, target, joint, limits, angle_limit=START_TOLERANCE_DEG):
    difference = abs(full_replay.units(target[joint], joint, limits) - full_replay.units(actual[joint], joint, limits))
    tolerance = GRIPPER_TOLERANCE_PERCENT if joint == "gripper" else angle_limit
    return difference <= tolerance


def at_ready_pose(pose, track, limits, arm):
    ready = track["targets"][0]
    axis = arm.press_joint
    bottom = max(sample[axis] for sample in track["targets"])
    # A loaded joint can settle below its command. Keep the measured pose in the raised half.
    clearance_deg = (bottom - ready[axis]) * full_replay.DEG_PER_TICK / 2
    tolerance = min(arm.tracking_degrees, max(START_TOLERANCE_DEG, clearance_deg))
    return all(joint_aligned(pose, ready, joint, limits, tolerance if joint == axis else START_TOLERANCE_DEG)
               for joint in motion.NAMES)


def follow(bus, limits, duration, target_at, cancelled, arm, *, until=None):
    steps = max(1, ceil(duration / PERIOD))
    missed = 0
    for index in range(steps + 1):
        began = monotonic()
        if cancelled.is_set():
            raise RuntimeError(f"{arm.label} 팔 동작을 중지했어요.")
        target = target_at(duration * index / steps)
        bus.sync_write("Goal_Position", {joint: target[joint] for joint in arm.actuators}, normalize=False)
        actual = full_replay.read_pose(bus)
        lagging = [joint for joint in motion.NAMES if not joint_aligned(
            actual, target, joint, limits,
            arm.tracking_degrees if joint == arm.press_joint else START_TOLERANCE_DEG,
        )]
        missed = missed + 1 if lagging else 0
        if missed >= 5:
            detail = ", ".join(f"{joint} 실측 {actual[joint]} / 목표 {target[joint]}" for joint in lagging)
            raise RuntimeError(f"{arm.label} 팔이 목표 자세를 따라오지 못했어요. {detail}")
        if until is not None and until(actual):
            break
        if index < steps:
            cancelled.wait(max(0, PERIOD - (monotonic() - began)))
    return actual


def tap_track(track, limits, arm):
    poses = track["targets"]
    ready = poses[0]
    axis = arm.press_joint
    deepest = max(range(len(poses)), key=lambda index: poses[index][axis])
    if poses[deepest][axis] - ready[axis] < START_TICKS:
        raise ValueError(f"녹화에서 {arm.label} 버튼까지 내려가는 {axis} 동작을 찾을 수 없어요.")
    first_move = next(index for index, pose in enumerate(poses[:deepest + 1])
                      if joint_distance(pose, ready) >= START_TICKS)

    targets = [ready]
    times = [0.0]
    for pose in poses[first_move:deepest + 1]:
        previous = targets[-1]
        seconds = max(
            abs(full_replay.units(pose[joint], joint, limits) - full_replay.units(previous[joint], joint, limits))
            / (TAP_GRIPPER_PERCENT_PER_SECOND if joint == "gripper" else TAP_DEGREES_PER_SECOND)
            for joint in motion.NAMES
        )
        if seconds > 0:
            targets.append(pose)
            times.append(times[-1] + seconds)
    return {"times": times, "targets": targets}


def play_or_park(bus, limits, current, track, cleared, arm, *, press, cancelled):
    if arm == ARMS["red"]:
        import red_action

        return red_action.play(bus, limits, current, track, arm, press=press, cancelled=cancelled)
    ready = track["targets"][0]
    axis = arm.press_joint
    movement = tap_track(track, limits, arm) if press else None
    if movement is not None:
        bottom = movement["targets"][-1]
        travel = bottom[axis] - ready[axis]
        # The powered red arm reaches 2063 ticks at its 2078-tick recorded target.
        contact = bottom[axis] - min(CONTACT_TOLERANCE_TICKS, travel // 4)
    already_raised = (
        at_ready_pose(current, track, limits, arm) and set(arm.actuators).issubset(enabled_joints(bus))
        and all(motion.read(bus, "Goal_Position", joint) == ready[joint] for joint in arm.actuators)
    )
    if cancelled.is_set():
        raise RuntimeError(f"{arm.label} 팔 동작을 중지했어요.")

    def phase(seconds, target_at, *, until=None):
        return follow(bus, limits, seconds, target_at, cancelled, arm, until=until)

    try:
        if not already_raised:
            for joint in arm.actuators:
                bus.write("Goal_Position", joint, current[joint], normalize=False, num_retry=1)
                if motion.read(bus, "Goal_Position", joint) != current[joint]:
                    raise RuntimeError(f"{joint} 관절의 시작 목표를 확인할 수 없어요.")
            if cancelled.is_set():
                raise RuntimeError(f"{arm.label} 팔 동작을 중지했어요.")
            bus.enable_torque(arm.actuators, num_retry=2)
            if not set(arm.actuators).issubset(enabled_joints(bus)):
                raise RuntimeError(f"{arm.label} 팔의 토크 상태를 확인할 수 없어요.")
            actual = full_replay.read_pose(bus)
            if not all(joint_aligned(actual, current, joint, limits) for joint in motion.NAMES):
                raise RuntimeError(f"{arm.label} 팔이 토크를 켠 뒤 시작 자세에서 벗어났어요.")
            delta_deg = abs(cleared[axis] - current[axis]) * full_replay.DEG_PER_TICK
            if delta_deg:
                seconds = max(0.2, delta_deg / LIFT_DEGREES_PER_SECOND)
                phase(seconds, lambda t: full_replay.interpolate(current, cleared, t / seconds))
            phase(0.6, lambda t: full_replay.interpolate(cleared, ready, t / 0.6))
            actual = phase(0.6, lambda _: ready)
            if not at_ready_pose(actual, track, limits, arm):
                raise RuntimeError(f"{arm.label} 팔이 대기 자세에 도달하지 못했어요.")
        if movement is not None:
            seconds = movement["times"][-1]

            def reached_button(pose):
                return pose[axis] >= contact

            actual = phase(seconds, lambda t: full_replay.goal_at(movement, t))
            if not reached_button(actual):
                actual = phase(CONTACT_TIMEOUT_SECONDS, lambda _: bottom, until=reached_button)
            pressed = reached_button(actual)
            phase(seconds, lambda t: full_replay.goal_at(movement, seconds - t))
            actual = phase(0.6, lambda _: ready)
            if not at_ready_pose(actual, track, limits, arm):
                raise RuntimeError("버튼 동작 후 대기 자세를 확인할 수 없어요.")
    except BaseException:
        bus.disable_torque(arm.actuators, num_retry=2)
        raise
    # Keep the verified raised pose after success so gravity does not press the button again.
    if movement is not None and not pressed:
        raise RuntimeError(f"{arm.label} 버튼을 누르는 깊이까지 도달하지 못해 팔을 다시 올렸어요.")


def record(device, color):
    arm = ARMS[color]
    recordings = RECORDINGS / color
    recordings.mkdir(mode=0o700, parents=True, exist_ok=True)
    stamp = datetime.now().astimezone()
    destination = recordings / stamp.strftime("%Y%m%d-%H%M%S-%f")
    with TemporaryDirectory(dir=recordings) as temporary:
        take = Path(temporary) / "take"
        take.mkdir()
        video = take / "d455.mp4"
        with motion.open_bus(device["port"]) as bus:
            print(f"{arm.label} 팔 확인 · {device['port']}", flush=True)
            enabled = enabled_joints(bus)
            if enabled:
                input(f"토크를 풀면 팔이 내려올 수 있어요. {arm.label} 팔을 손으로 받친 채 Enter를 눌러 주세요. ")
                bus.disable_torque(enabled, num_retry=2)
            require_torque_off(bus, arm)
            limits = read_limits(bus)
            input(f"{arm.label} 팔을 버튼 누르기 전 자세에 놓고 Enter를 눌러 주세요. ")
            camera = start_camera(video)
            try:
                sleep(1.2)
                frames = capture_motion(bus, arm)
            finally:
                has_video = stop_camera(camera, video)

        clip = {
            "name": f"{arm.label} 버튼 누르기", "date": stamp.isoformat(timespec="seconds"),
            "source": "팔로워 녹화", "sourceDevice": device, "limits": limits,
            "frames": frames, "samples": len(frames), "duration": frames[-1]["t"],
            "video": video.name if has_video else None,
        }
        _, track = replay_plan(clip, limits, frames[0]["raw"], device)
        tap_track(track, limits, arm)
        motion.write_json(take / "motion.json", clip)
        take.rename(destination)
    print(f"SAVED  {destination} · {len(frames)} 프레임 · {clip['duration']:.2f}초", flush=True)
    print("관절 6개와 D455 RGB 영상 저장" if has_video else "관절 6개 저장", flush=True)


def load_recording(color, device):
    arm = ARMS[color]
    files = sorted((RECORDINGS / color).glob("*/motion.json"))
    if not files:
        raise RuntimeError(f"{arm.label} 버튼 녹화를 먼저 저장해 주세요.")
    clip = json.loads(files[-1].read_text())
    if clip["sourceDevice"]["homing"] != device["homing"]:
        raise ValueError(f"녹화의 보정값이 지금 연결된 {arm.label} 팔과 달라요.")
    clip["sourceDevice"] = device
    transfer = files[-1].with_name("transferred_action.json")
    if color == "red" and transfer.is_file():
        clip["transferred_action"] = json.loads(transfer.read_text())
    return clip, files[-1].parent.name


def check_position_mode(bus, device, arm):
    if [motion.read(bus, "Homing_Offset", joint) for joint in motion.NAMES] != device["homing"]:
        raise ValueError("연결된 팔의 보정값이 바뀌었어요.")
    if any(motion.read(bus, "Operating_Mode", joint) for joint in motion.NAMES):
        raise ValueError(f"{arm.label} 팔의 모터가 위치 제어 모드여야 해요.")


def run_saved(device, action, color):
    arm = ARMS[color]
    clip, take = load_recording(color, device)
    with motion.open_bus(device["port"]) as bus:
        check_position_mode(bus, device, arm)
        limits = read_limits(bus)
        current = full_replay.read_pose(bus)
        _, track, cleared = prepare_replay(clip, limits, current, device, arm)
        print(f"{arm.label} 버튼 동작 확인 · {take}", flush=True)
        if action == "check":
            holding = set(arm.actuators).issubset(enabled_joints(bus))
            print(f"{arm.label} 팔이 대기 자세를 유지 중이에요." if at_ready_pose(current, track, limits, arm) and holding
                  else "버튼 동작 전에 녹화된 대기 자세로 이동할 수 있어요.", flush=True)
            return

        cancelled = Event()
        handlers = {sig: signal.signal(sig, lambda *_: cancelled.set()) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            play_or_park(bus, limits, current, track, cleared, arm, press=action == "press", cancelled=cancelled)
        finally:
            for sig, previous_handler in handlers.items():
                signal.signal(sig, previous_handler)
    if action == "press":
        print(f"{arm.label} 버튼 동작 재생 완료.", flush=True)
    print(f"{arm.label} 팔이 버튼에서 떨어진 대기 자세를 유지 중이에요.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("record", "check", "park", "press"))
    parser.add_argument("color", choices=(*ARMS, "gray"))
    argv = sys.argv[1:]
    request = "".join("".join(argv).split()).rstrip(".!?")
    labels = {"red": ("빨간", "빨간색"), "green": ("초록", "초록색"), "gray": ("회색",)}
    for color, names in labels.items():
        if any(request == f"{name}버튼{particle}{verb}" for name in names
               for particle in ("", "을") for verb in ("눌러", "눌러줘", "눌러봐")):
            argv = ["press", color]
            break
    args = parser.parse_args(argv)
    try:
        lock = os.open(ROOT, os.O_RDONLY)
        try:
            try:
                flock(lock, LOCK_EX | LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("다른 로봇 팔 명령이 실행 중이에요.") from exc
            if args.color == "gray":
                import gray_action

                if args.action != "record" and not any((RECORDINGS / "gray").glob("*/motion.json")):
                    raise ValueError("눌림과 복귀가 확인된 회색 버튼 액션이 아직 없어요.")
                gray_action.run(args.action, find_arm(ARMS["green"]))
            elif args.action == "record":
                device = find_arm(ARMS[args.color])
                record(device, args.color)
            else:
                run_saved(find_arm(ARMS[args.color]), args.action, args.color)
        finally:
            os.close(lock)
    except (KeyError, OSError, RuntimeError, ValueError, EOFError) as exc:
        parser.exit(1, f"오류 · {exc}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\n중지했어요.\n")


if __name__ == "__main__":
    main()
