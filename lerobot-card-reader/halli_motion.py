"""Record a small wrist turn and replay it once for a confirmed Halli Galli decision."""

import argparse
from contextlib import contextmanager
from glob import glob
import json
from pathlib import Path
from time import monotonic, sleep, time

ROOT = Path(__file__).resolve().parent
CALIBRATION = Path.home() / ".cache/huggingface/lerobot/calibration"
ROLE_FILE = ROOT / ".run/studio/arm_roles.json"
NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
JOINT = "wrist_roll"
WRIST_JOINTS = ("wrist_roll", "wrist_flex")
PERIOD = 1 / 25
MIN_CHANGE = 12
MAX_CHANGE = 171


def write_json(path, value):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(path)


def load_calibration(role):
    files = {"leader": "teleoperators/so_leader/leader.json",
             "follower": "robots/so_follower/follower.json"}
    return json.loads((CALIBRATION / files[role]).read_text())


def role_bindings():
    if not ROLE_FILE.is_file():
        return {}
    return json.loads(ROLE_FILE.read_text())["arms"]


@contextmanager
def open_bus(port):
    from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

    bus = SerialMotorsBus(port, {
        name: Motor(i, "sts3215", MotorNormMode.DEGREES) for i, name in enumerate(NAMES, 1)
    })
    bus.connect(handshake=False)
    try:
        yield bus
    finally:
        bus.disconnect(disable_torque=False)


def read(bus, register, joint=JOINT):
    return bus.read(register, joint, normalize=False, num_retry=2)


def position_delta(value, reference):
    return (value - reference + 2048) % 4096 - 2048


def find_port(role):
    binding = role_bindings().get(role)
    if binding:
        ports = [binding["port"]] if Path(binding["port"]).exists() else []
        expected = binding["homing"]
    else:
        ports = sorted(glob("/dev/cu.usbmodem*"))
        calibration = load_calibration(role)
        expected = [calibration[name]["homing_offset"] for name in NAMES]
    matches = []
    for port in ports:
        try:
            with open_bus(port) as bus:
                offsets = [read(bus, "Homing_Offset", name) for name in NAMES]
        except (OSError, RuntimeError):
            continue
        if offsets == expected:
            matches.append(port)
    if len(matches) != 1:
        raise RuntimeError(f"{role} 포트를 유일하게 확인할 수 없어요. 일치한 포트 {matches}")
    return matches[0]


def record(path, port=None):
    from collections import deque

    if port is None:
        port = find_port("leader")
    with open_bus(port) as bus:
        if any(read(bus, "Torque_Enable", joint) for joint in WRIST_JOINTS):
            raise RuntimeError("리더 손목 토크가 켜져 있어 녹화를 시작하지 않았어요.")
        reference = {
            joint: round(sum(read(bus, "Present_Position", joint) for _ in range(8)) / 8)
            for joint in WRIST_JOINTS
        }
        print(f"READY {port} {reference}", flush=True)
        before = deque(maxlen=8)
        deadline = monotonic() + 120
        started = None
        samples = []
        while monotonic() < deadline:
            now = monotonic()
            values = {joint: read(bus, "Present_Position", joint) for joint in WRIST_JOINTS}
            if started is None:
                if max(abs(position_delta(values[joint], reference[joint])) for joint in WRIST_JOINTS) >= MIN_CHANGE:
                    started = now
                    samples.extend(before)
                    print("MOTION_DETECTED", flush=True)
                else:
                    before.append((now, values))
            if started is not None:
                samples.append((now, values))
                if now - started >= 4.5:
                    break
            sleep(max(0, PERIOD - (monotonic() - now)))
    if not samples:
        raise RuntimeError("120초 안에 리더 손목 회전이 감지되지 않았어요.")
    peaks = {
        joint: max(abs(position_delta(values[joint], reference[joint])) for _, values in samples)
        for joint in WRIST_JOINTS
    }
    joint = max(peaks, key=peaks.get)
    t0 = samples[0][0]
    series = [{"t": round(t - t0, 4), "ticks": values[joint]} for t, values in samples]
    span = peaks[joint]
    write_json(path, {"captured_at": time(), "leader_port": port, "joint": joint,
                      "reference_ticks": reference[joint], "peak_offset_deg": round(span * 360 / 4096, 2),
                      "samples": series})
    print(f"SAVED {path} {joint}, {len(series)} samples, peak {span * 360 / 4096:.2f} deg", flush=True)


def decision_for_cards(cards):
    if len(cards) != 2:
        return "hold"
    for card in cards:
        if card.get("shape") not in {"circle", "square", "triangle", "bar"}:
            return "hold"
        if type(card.get("count")) is not int or not 1 <= card["count"] <= 5:
            return "hold"
        if not all(0.60 <= card.get(key, 0) <= 1 for key in ("shape_score", "count_score")):
            return "hold"
    a, b = cards
    return "press" if a["shape"] == b["shape"] and a["count"] + b["count"] == 5 else "hold"


def decide(args):
    from io import BytesIO

    from PIL import Image, ImageOps
    from card_reader import capture, read_card

    if args.camera:
        if not args.crop_a or not args.crop_b:
            raise ValueError("카메라 입력에는 카드 A와 B의 영역을 둘 다 지정하세요.")
        raw = capture()
        with Image.open(BytesIO(raw)) as image:
            frame = image.convert("RGB")
        crops = [args.crop_a, args.crop_b]
        for left, top, right, bottom in crops:
            if not (0 <= left < right <= frame.width and 0 <= top < bottom <= frame.height):
                raise ValueError("카드 영역이 카메라 프레임을 벗어났어요.")
        a, b = crops
        if max(a[0], b[0]) < min(a[2], b[2]) and max(a[1], b[1]) < min(a[3], b[3]):
            raise ValueError("카드 A와 B 영역이 겹쳐요.")
        images = [frame.crop(region) for region in crops]
        args.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        source = args.path.with_suffix(".jpg")
        source.write_bytes(raw)
        source = str(source)
    elif len(args.images) == 2:
        images = []
        for path in args.images:
            with Image.open(path) as image:
                images.append(ImageOps.exif_transpose(image).convert("RGB"))
        source = [str(path) for path in args.images]
    else:
        raise ValueError("카드 사진 두 장 또는 카메라 영역 두 개를 지정하세요.")

    cards = []
    for image in images:
        buffer = BytesIO()
        image.thumbnail((640, 640))
        image.save(buffer, format="JPEG", quality=93)
        response, elapsed = read_card(buffer.getvalue(), endpoint="http://127.0.0.1:8766/v1/systemone")
        shape = response["answers"]["shape"]
        count = response["answers"]["count"]
        cards.append({
            "shape": shape["choice"],
            "count": int(count["choice"]) if count["choice"] in {"1", "2", "3", "4", "5"} else None,
            "shape_score": shape.get("probabilities", {}).get(shape["choice"], 0.0),
            "count_score": count.get("probabilities", {}).get(count["choice"], 0.0),
            "seconds": round(elapsed, 3),
        })
    result = {"source": source, "model": "OneJev", "cards": cards, "decision": decision_for_cards(cards)}
    write_json(args.path, result)
    print(json.dumps(result, ensure_ascii=False), flush=True)


def replay(args, *, cancelled=None, on_position=None, manual=False):
    decision = json.loads(args.decision.read_text())
    if not manual and (decision["decision"] != "press" or decision_for_cards(decision["cards"]) != "press"):
        print("HOLD: 모터 명령 0건", flush=True)
        return

    demo = json.loads(args.path.read_text())
    joint = demo["joint"]
    samples = demo["samples"]
    targets = [(float(s["t"]), position_delta(s["ticks"], demo["reference_ticks"])) for s in samples]
    times = [t for t, _ in targets]
    offsets = [p for _, p in targets]
    if (
        joint not in WRIST_JOINTS
        or not 10 <= len(targets) <= 180
        or not 0 <= times[0] < times[-1] <= 7
        or any(not 0 < b - a <= .25 for a, b in zip(times, times[1:]))
        or not MIN_CHANGE <= max(abs(x) for x in offsets) <= MAX_CHANGE
        or abs(offsets[0]) > 5
    ):
        raise ValueError("녹화가 이번 손목 시험 범위를 벗어났어요. 재생하지 않았어요.")

    if not args.execute:
        print(f"PRESS: {len(targets)}개 손목 위치 재생 준비. 모터 명령 0건", flush=True)
        return
    if cancelled and cancelled.is_set():
        raise RuntimeError("재생을 시작하기 전에 취소했어요.")

    port = find_port("follower")
    with open_bus(port) as bus:
        if read(bus, "Operating_Mode", joint) != 0 or read(bus, "Torque_Enable", joint):
            raise RuntimeError("팔로워 손목이 토크 꺼짐·위치 제어 상태일 때만 이 시험을 실행할 수 있어요.")
        start = read(bus, "Present_Position", joint)
        low, high = (read(bus, key, joint) for key in ("Min_Position_Limit", "Max_Position_Limit"))
        if not low + 12 <= start + min(offsets) <= start + max(offsets) <= high - 12:
            raise ValueError("녹화된 경로가 팔로워의 위치 한계에 가까워요.")
        # Approach from the measured pose without commanding a different stored pose.
        bus.write("Goal_Position", joint, start, normalize=False, num_retry=1)
        observed = [start]
        previous = start
        start_time = monotonic()
        try:
            bus.enable_torque(joint, num_retry=2)
            for t, offset in targets:
                target = start + offset
                delay = max(0, start_time + t - monotonic(), abs(target - previous) / 165)
                if cancelled:
                    if cancelled.wait(delay):
                        raise RuntimeError("팔로워 재생을 중지했어요.")
                else:
                    sleep(delay)
                if abs(previous - read(bus, "Present_Position", joint)) > 60:
                    raise RuntimeError("팔로워가 지시 위치를 따라오지 못해 재생을 중단했어요.")
                bus.write("Goal_Position", joint, target, normalize=False, num_retry=1)
                observed.append(read(bus, "Present_Position", joint))
                if on_position:
                    on_position(joint, observed[-1])
                previous = target
            sleep(.25)
            observed.append(read(bus, "Present_Position", joint))
        finally:
            bus.disable_torque(joint, num_retry=2)
        peak_ticks = max(abs(value - start) for value in observed)
        outcome = {
            "decision": str(args.decision), "recording": str(args.path), "port": port,
            "joint": joint, "commands": len(targets), "start_ticks": start,
            "recorded_peak_deg": round(max(abs(x) for x in offsets) * 360 / 4096, 2),
            "observed_peak_deg": round(peak_ticks * 360 / 4096, 2),
            "end_ticks": observed[-1], "positions": observed,
        }
        write_json(args.path.with_name(args.path.stem + "-replay.json"), outcome)
        print(json.dumps({k: v for k, v in outcome.items() if k != "positions"}, ensure_ascii=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    recording = commands.add_parser("record")
    recording.add_argument("path", type=Path)
    recording.add_argument("--port", help="read a physically identified leader port without requiring saved calibration")
    predictor = commands.add_parser("decide")
    predictor.add_argument("path", type=Path)
    predictor.add_argument("--images", nargs=2, type=Path, default=[])
    predictor.add_argument("--camera", action="store_true")
    predictor.add_argument("--crop-a", nargs=4, type=int)
    predictor.add_argument("--crop-b", nargs=4, type=int)
    player = commands.add_parser("replay")
    player.add_argument("path", type=Path)
    player.add_argument("decision", type=Path)
    player.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if args.action == "record":
        record(args.path, args.port)
    elif args.action == "decide":
        decide(args)
    else:
        replay(args)
