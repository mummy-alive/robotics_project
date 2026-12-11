"""Watch fixed card positions on the connected camera and trigger the red button."""

import argparse
import base64
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from fcntl import LOCK_EX, LOCK_NB, flock
from hashlib import blake2s
import json
import os
from pathlib import Path
import re
import runpy
from select import select
import socket
from socketserver import StreamRequestHandler, UnixStreamServer
import stat
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread
from time import monotonic, sleep
from unicodedata import normalize

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parent
PROJECT_KEY = blake2s(os.fsencode(normalize("NFC", str(PROJECT))), digest_size=5).hexdigest()
RUN = Path("/private/tmp") / f"card-button-{os.getuid()}-{PROJECT_KEY}"
ADDRESS = RUN / "control.sock"
LOG = RUN / "watch.log"
BUNDLED_READER = PROJECT / "lerobot-card-reader"
LOCAL_READER = Path.home() / "lerobot-card-reader"
READER = Path(os.environ.get("HALLI_CARD_READER", LOCAL_READER if LOCAL_READER.is_dir() else BUNDLED_READER))
sys.path.insert(0, str(READER))
LEGACY_CAMERA = "Intel(R) RealSense(TM) Depth Camera 455  RGB"
SHAPE_LABELS = {"circle": "동그라미", "square": "네모", "triangle": "세모",
                "bar": "막대", "unknown": "판독 불가", "empty": "빈 자리"}
CARD_SIZE = (220, 310)
STABLE_SECONDS = 0.15
RULE_STABLE_SECONDS = 0.075
CAMERA_STALL_SECONDS = 3.0
INK_KERNEL = np.ones((53, 53), np.uint8)
RULE_INK_KERNEL = np.ones((101, 101), np.uint8)
QUESTIONS = {
    "shape": {
        "type": "choice",
        "instructions": "Read the common outline shape of the separate dark symbols from their "
                        "photo and geometric measurements. Nearly circular marks have no distinct "
                        "corners, triangles typically have three, squares have four nearly equal "
                        "sides, and bars are much longer than they are tall. A narrow elongated "
                        "oval or dash belongs to the bar category.",
        "criteria": {
            "circle": "round dots",
            "square": "squares with approximately equal sides",
            "triangle": "triangles",
            "bar": "long thin bars, dashes, and elongated ovals whose width far exceeds their height",
            "unknown": "blank white card with no symbol or a cropped card with indeterminate marks",
        },
    },
    "count": {
        "type": "choice",
        "instructions": "Count all of the separate dark filled marks in the entire image. "
                        "Each separate mark counts as one symbol. "
                        "Verify the count using the connected regions from computer vision.",
        "criteria": {
            "1": "exactly 1 separate solid black symbol",
            **{str(n): f"exactly {n} separate solid black symbols" for n in range(2, 6)},
            "unknown": "no visible printed symbol or unclear number",
        },
    },
}


def load_layouts(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    layouts = data.get("cameras")
    if layouts is None:
        layouts = {data.get("camera", LEGACY_CAMERA): data}
    if not isinstance(layouts, dict) or not layouts:
        raise ValueError("카메라별 카드 영역을 하나 이상 지정해 주세요.")
    return layouts


def get_layout(layout):
    size = tuple(layout["size"])
    corners = np.asarray(layout["cards"], dtype=np.float32)
    if corners.shape != (2, 4, 2) or not np.all((corners >= 0) & (corners < size)):
        raise ValueError("카메라 화면 안에 카드 A와 B의 꼭짓점을 네 개씩 지정해 주세요.")
    if any(not cv2.isContourConvex(card) for card in corners):
        raise ValueError("카드 꼭짓점은 왼쪽 위부터 시계 방향으로 지정해 주세요.")
    w, h = CARD_SIZE
    dst = np.float32([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]])
    return size, layout["fps"], [cv2.getPerspectiveTransform(card, dst) for card in corners]


def ffmpeg_path():
    return os.environ.get("FFMPEG", str(Path(sys.executable).with_name("ffmpeg")))


def connected_cameras():
    result = subprocess.run(
        [ffmpeg_path(), "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", ""],
        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, errors="replace", timeout=5,
    )
    video_section = result.stderr.partition("AVFoundation video devices:")[2]
    video_section = video_section.partition("AVFoundation audio devices:")[0]
    return [match.strip() for match in re.findall(r"\[\d+\]\s+([^\r\n]+)", video_section)]


def select_camera(layouts):
    connected = {normalize("NFC", name): name for name in connected_cameras()}
    for name, layout in layouts.items():
        if (device := connected.get(normalize("NFC", name.strip()))) is not None:
            return device, layout
    names = ", ".join(layouts)
    raise RuntimeError(f"카드 영역이 설정된 카메라를 찾지 못했어요. 등록된 카메라 · {names}")


def read_frames(pipe, size, latest, closing):
    w, h = size
    size_bytes = w * h * 3
    data = bytearray()
    deadline = monotonic() + CAMERA_STALL_SECONDS
    while not closing.is_set() and monotonic() < deadline:
        readable, _, _ = select([pipe], [], [], 0.10)
        if not readable:
            continue
        chunk = os.read(pipe.fileno(), size_bytes - len(data))
        if not chunk:
            return
        data.extend(chunk)
        if len(data) == size_bytes:
            stamp = monotonic()
            latest.append((stamp, np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)))
            data = bytearray()
            deadline = stamp + CAMERA_STALL_SECONDS


@contextmanager
def camera_owner():
    with Path(__file__).open("rb") as lock:
        try:
            flock(lock, LOCK_EX | LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("카드 감지기가 이미 다른 터미널에서 실행 중이에요.") from exc
        yield


def runtime_directory():
    RUN.mkdir(mode=0o700, exist_ok=True)
    info = RUN.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError(f"카드 감지 실행 디렉터리의 권한을 확인해 주세요. {RUN}")


@contextmanager
def control_server(dry_run, camera_source, gate_enabled=False):
    ready, stop = Event(), Event()

    class Handler(StreamRequestHandler):
        timeout = 0.5

        def handle(self):
            action = self.rfile.readline(16).strip()
            if action == b"frame":
                latest = camera_source[0]
                if latest:
                    ok, jpeg = cv2.imencode(".jpg", latest[-1][1])
                    if ok:
                        self.wfile.write(jpeg.tobytes())
                return
            if action == b"stop":
                stop.set()
            if stop.is_set():
                state = "stopping"
            elif ready.is_set():
                state = "preview" if dry_run else ("judge" if gate_enabled else "on")
            else:
                state = "starting"
            self.wfile.write(state.encode("ascii") + b"\n")

    runtime_directory()
    ADDRESS.unlink(missing_ok=True)
    try:
        with UnixStreamServer(str(ADDRESS), Handler) as server:
            worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
            worker.start()
            try:
                yield ready, stop
            finally:
                server.shutdown()
                worker.join()
    finally:
        ADDRESS.unlink(missing_ok=True)


def control_request(action):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(1)
        try:
            connection.connect(str(ADDRESS))
        except (FileNotFoundError, ConnectionRefusedError):
            return "off"
        connection.sendall(action.encode("ascii") + b"\n")
        with connection.makefile("rb") as response:
            return response.readline(24).decode("ascii").strip() or "off"


def control_message(state):
    return {
        "off": "카드 감지 꺼짐",
        "starting": "카드 감지 켜는 중",
        "on": "카드 감지 켜짐 · 빨간 버튼 자동 누름",
        "judge": "카드 감지 켜짐 · Judge의 합 5 판정으로 빨간 팔·게이트 동작",
        "preview": "카드 감지 켜짐 · 판독 시험 모드",
        "stopping": "카드 감지 끄는 중",
    }[state]


def start_detector(args):
    if control_request("status") != "off":
        return control_request("status")
    command = [sys.executable, "-B", "-u", str(Path(__file__).resolve()),
               "watch", "--layout", str(args.layout.resolve()), "--reader", args.reader]
    if args.dry_run:
        command.append("--dry-run")
    if args.after_change:
        command.append("--after-change")
    if args.gate_port:
        command.extend(("--gate-port", str(args.gate_port)))
    if args.gate_close_angle is not None:
        command.extend(("--gate-close-angle", str(args.gate_close_angle)))
    with LOG.open("ab") as log:
        offset = log.tell()
        process = subprocess.Popen(command, cwd=PROJECT, stdin=subprocess.DEVNULL,
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    deadline = monotonic() + 12
    while monotonic() < deadline:
        state = control_request("status")
        if state in {"on", "judge", "preview"}:
            return state
        if process.poll() is not None:
            with LOG.open("rb") as log:
                log.seek(offset)
                details = log.read().decode("utf-8", errors="replace").strip()
            raise RuntimeError(details or f"카드 감지기가 종료됐어요. {LOG}")
        sleep(0.08)
    if state == "starting":
        return state
    raise RuntimeError(f"카드 감지기가 준비되지 않았어요. {LOG}")


def manage_detector(args):
    runtime_directory()
    if args.command == "status":
        return control_request("status")
    with (RUN / "command.lock").open("a") as lock:
        flock(lock, LOCK_EX)
        if args.command == "start":
            return start_detector(args)
        state = control_request("stop")
        deadline = monotonic() + 12
        while state != "off" and monotonic() < deadline:
            sleep(0.08)
            state = control_request("status")
        return state


def capture_loop(command, process, size, latest, closing, camera):
    while True:
        try:
            read_frames(process.stdout, size, latest, closing)
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            process.stdout.close()
        if closing.wait(0.30):
            return
        print(f"카메라 입력 재연결 · {camera}")
        process = subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0)


@contextmanager
def camera_frames(camera, size, fps):
    w, h = size
    command = [
        ffmpeg_path(), "-nostdin", "-hide_banner", "-loglevel", "error",
        "-f", "avfoundation", "-pixel_format", "uyvy422",
        "-framerate", str(fps), "-video_size", f"{w}x{h}",
        "-i", f"{camera}:none",
        "-an", "-vf", f"scale={w}:{h}", "-fps_mode", "passthrough",
        "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1",
    ]
    process = subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0)
    latest = deque(maxlen=1)
    closing = Event()
    reader = Thread(target=capture_loop, args=(command, process, size, latest, closing, camera),
                    daemon=True)
    reader.start()
    try:
        yield latest
    finally:
        closing.set()
        reader.join()


def cards_on(frame, transforms, *, reader="onejev"):
    return [prepare_card(card, reader=reader) for card in crop_slots(frame, transforms)]


def crop_slots(frame, transforms):
    return [cv2.warpPerspective(frame, transform, CARD_SIZE)[12:-12, 12:-12]
            for transform in transforms]


def ink_mask(card, kernel):
    gray = cv2.cvtColor(card, cv2.COLOR_BGR2GRAY)
    background = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, kernel)
    ink = cv2.subtract(background, gray)
    threshold = max(8, np.percentile(ink, 99) * 0.29)
    mask = np.where(ink > threshold, 0, 255).astype(np.uint8)
    mask[:8, :] = mask[-8:, :] = 255
    mask[:, :8] = mask[:, -8:] = 255
    return mask


def prepare_card(card, *, reader="onejev"):
    mask = ink_mask(card, RULE_INK_KERNEL if reader == "rules" else INK_KERNEL)
    if reader == "rules":
        separate_colored_ink(mask, card)
    return clean_card(mask, card)


def separate_colored_ink(mask, card, *, recover=False):
    """Separate colored symbols from neutral shadows that touch their edges."""
    center_ink = mask[24:-24, 24:-24] == 0
    if not center_ink.any():
        return False
    chroma = cv2.cvtColor(card, cv2.COLOR_BGR2LAB)[:, :, 1:]
    paper = np.median(chroma[mask == 255], axis=0)
    distance_squared = np.square(chroma - paper).sum(axis=2)
    center_distance = distance_squared[24:-24, 24:-24][center_ink]
    if recover:
        if np.count_nonzero(center_distance >= 9 ** 2) < mask.size * .008:
            return False
        mask[distance_squared < 6.75 ** 2] = 255
        return True
    if (center_distance >= 25).mean() >= 0.60:
        mask[distance_squared < 3.5 ** 2] = 255
        return True
    return False


def remove_neutral_edges(components, mask, card):
    if not any(at_edge for _, _, at_edge in components):
        return components
    chroma = cv2.cvtColor(card, cv2.COLOR_BGR2LAB)[:, :, 1:]
    paper = np.median(chroma[mask == 255], axis=0)
    distances = []
    for contour, (x, y, w, h), _ in components:
        region = np.zeros((h, w), dtype=np.uint8)
        cv2.drawContours(region, [contour], 0, 255, cv2.FILLED, offset=(-x, -y))
        color = np.median(chroma[y:y + h, x:x + w][region != 0], axis=0)
        distances.append(np.linalg.norm(color - paper))
    if not any(distance >= 5 and not component[2]
               for component, distance in zip(components, distances)):
        return components
    return [component for component, distance in zip(components, distances)
            if not component[2] or distance >= 3]


def clean_card(mask, card):
    contours, _ = cv2.findContours(255 - mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    image = np.full_like(mask, 255)
    height, width = mask.shape
    components = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        near_top_or_bottom = y <= 14 or y + h >= height - 14
        near_side = x <= 14 or x + w >= width - 14
        horizontal_edge = near_top_or_bottom and w > width / 2 and w > 3 * h
        vertical_edge = near_side and h > height / 2 and h > 3 * w
        if horizontal_edge or vertical_edge:
            continue
        if cv2.contourArea(contour) > 200 and min(w, h) >= 10:
            components.append((contour, (x, y, w, h), near_side or near_top_or_bottom))
    boxes = []
    outlines = []
    for contour, (x, y, w, h), _ in remove_neutral_edges(components, mask, card):
        boxes.append((x, y, w, h))
        perimeter = cv2.arcLength(contour, True)
        corners = len(cv2.approxPolyDP(contour, 0.055 * perimeter, True))
        outlines.append({"corners": corners, "width_over_height": round(w / h, 2)})
        cv2.drawContours(image, [contour], -1, 0, thickness=cv2.FILLED)
    return image, boxes, outlines


def fingerprint(card):
    image, boxes, _ = card
    thumbnail = cv2.resize(image, (36, 48), interpolation=cv2.INTER_AREA)
    return len(boxes), thumbnail


def same_card(left, right):
    left_count, left_image = left
    right_count, right_image = right
    if left_count != right_count:
        return False
    ink = max(255 - left_image.mean(), 255 - right_image.mean())
    return cv2.absdiff(left_image, right_image).mean() <= 0.18 * ink


def same_pair(left, right):
    return all(same_card(a, b) for a, b in zip(left, right))


def read_card(card):
    import card_reader

    image, objects, outlines = card
    ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 97])
    if not ok:
        raise RuntimeError("카드 이미지를 인코딩하지 못했어요.")
    encoded = base64.b64encode(jpeg).decode("ascii")
    response = card_reader.call_api(card_reader.BASE_URL + "/v1/systemone", {
        "state": {
            "task": "Recognize the type and total number of dark printed symbols on this face-up card.",
            "card": "<image:1>",
            "vision_evidence": {
                "distinct_dark_regions": len(objects),
                "bounding_boxes": objects,
                "region_outlines": outlines,
            },
        },
        "media": [{"type": "image", "data": "data:image/jpeg;base64," + encoded}],
        "questions": QUESTIONS,
    }, timeout=8)
    shape = response["answers"]["shape"]
    count = response["answers"]["count"]
    count_choice = count["choice"]
    return {
        "shape": shape["choice"],
        "count": len(objects) if 1 <= len(objects) <= 5 and count_choice == str(len(objects)) else None,
        "shape_score": shape.get("probabilities", {}).get(shape["choice"], 0),
        "count_score": count.get("probabilities", {}).get(count_choice, 0),
    }


def shape_of_contour(contour):
    hull = cv2.convexHull(contour)
    width, height = cv2.minAreaRect(hull)[1]
    area = cv2.contourArea(hull)
    if min(width, height) <= 0 or area == 0 or cv2.contourArea(contour) / area < 0.80:
        return "unknown"
    aspect = max(width, height) / min(width, height)
    fill = area / (width * height)
    perimeter = cv2.arcLength(hull, True)
    corners = len(cv2.approxPolyDP(hull, 0.042 * perimeter, True))

    if aspect >= 2.8 and fill >= 0.60:
        return "bar"
    if aspect <= 2.4 and 3 <= corners <= 5 and 0.42 <= fill <= 0.76:
        triangle_area, _ = cv2.minEnclosingTriangle(hull)
        if triangle_area > 0 and area / triangle_area >= 0.75:
            return "triangle"
    if aspect <= 2.4 and corners == 4 and fill >= 0.83:
        return "square"
    if aspect <= 1.9 and corners >= 5 and 0.68 <= fill <= 0.90:
        return "circle"
    return "unknown"


def read_rules_card(card):
    image, objects, _ = card
    if any(h > image.shape[0] * .76 or w * h > image.size * .36 for _, _, w, h in objects):
        return {"shape": "unknown", "count": None, "reader": "rules"}
    contours, _ = cv2.findContours(255 - image, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if len(contours) == len(objects) and 1 <= len(contours) <= 5:
        shapes = {shape_of_contour(contour) for contour in contours}
        if len(shapes) == 1:
            shape = next(iter(shapes))
            if shape != "unknown":
                return {"shape": shape, "count": len(contours), "reader": "rules"}
    return {"shape": "unknown", "count": None, "reader": "rules"}


def confident(card):
    count = card.get("count")
    return (card["shape"] in {"circle", "square", "triangle", "bar"} and
            type(count) is int and 1 <= count <= 5 and
            (card.get("reader") == "rules" or
             all(0.60 <= card.get(key, 0) <= 1 for key in ("shape_score", "count_score"))))


def totals_by_shape(cards):
    face_up = [card for card in cards if card["shape"] != "empty"]
    if len(cards) != 2 or not all(map(confident, face_up)):
        return {}
    totals = Counter()
    for card in face_up:
        totals[card["shape"]] += card["count"]
    return dict(totals)


def decision_for_cards(cards):
    return "press" if 5 in totals_by_shape(cards).values() else "hold"


def describe_card(card):
    shape = SHAPE_LABELS.get(card["shape"], card["shape"])
    if card["shape"] in {"empty", "unknown"}:
        return shape
    label = f"{shape} {card['count'] or '?'}"
    if card.get("reader") != "rules":
        label += f" ({min(card['shape_score'], card['count_score']):.0%})"
    return label


def slot_thumbnail(crop):
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    return cv2.resize(gray, (48, 70), interpolation=cv2.INTER_AREA)


def empty_slots(layout, directory):
    paths = layout.get("empty_slots")
    if paths is None:
        return ((), ())
    if len(paths) != 2:
        raise ValueError("램프의 빈 자리 참조 이미지가 두 개여야 해요.")
    thumbnails = []
    for names in paths:
        views = []
        for name in [names] if isinstance(names, str) else names:
            image = cv2.imread(str(directory / name))
            if image is None:
                raise ValueError(f"빈 자리 참조 이미지를 읽을 수 없어요. {name}")
            views.append(slot_thumbnail(image))
        thumbnails.append(views)
    return thumbnails


def matches_empty(thumb, reference):
    delta = cv2.absdiff(thumb, reference)
    return cv2.mean(delta)[0] <= 5 and np.count_nonzero(delta > 12) <= delta.size * .075


def rule_observation(frame, transforms, empty, verifier=None):
    if verifier is not None:
        cards = [dict(shape=s, count=n, reader="rules") for s, n in verifier.slots(frame)]
        return cards, [slot_thumbnail(crop) for crop in crop_slots(frame, transforms)]
    cards, thumbnails = [], []
    for crop, references in zip(crop_slots(frame, transforms), empty, strict=True):
        thumb = slot_thumbnail(crop)
        thumbnails.append(thumb)
        if any(matches_empty(thumb, reference) for reference in references):
            cards.append({"shape": "empty", "count": 0, "reader": "rules"})
            continue
        mask = ink_mask(crop, RULE_INK_KERNEL)
        separated = mask.copy()
        separate_colored_ink(separated, crop)
        card = read_rules_card(clean_card(separated, crop))
        if card["shape"] == "unknown" and separate_colored_ink(mask, crop, recover=True):
            card = read_rules_card(clean_card(mask, crop))
        cards.append(card)
    return cards, thumbnails


def gate_command(board, command, expected, timeout):
    board.reset_input_buffer()
    board.write(command + b"\n")
    board.flush()
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if board.read_until(size=80).strip() == expected:
            return
    raise RuntimeError(f"ESP32에서 게이트 응답 {expected.decode()}를 받지 못했어요.")


def close_gate(board, angle=None):
    if angle is not None:
        gate_command(board, f"SERVO {angle}".encode(), f"ANGLE {angle}".encode(), 2.0)
        return
    try:
        gate_command(board, b"SERVO HOME", b"ANGLE HOME", 3.0)
    except RuntimeError as exc:
        raise RuntimeError("ESP32의 SERVO HOME 응답이 없어요. 이전 펌웨어에서는 확인한 닫힘 각도를 "
                           "--gate-close-angle로 지정해 주세요.") from exc


def dump_gate(board, close_angle=None):
    gate_command(board, b"DUMP", b"DONE", 4.2)
    close_gate(board, close_angle)
    return {"ok": True, "message": "게이트 한 번 열기·닫힘 완료 · ESP32 DONE"}


def press_then_dump(request, gate, close_angle=None):
    result = request("press-red")
    if not result.get("ok"):
        return result
    print(result["message"], flush=True)
    print("빨간 버튼 누름·복귀 확인 · 게이트 DUMP", flush=True)
    return dump_gate(gate, close_angle)


@contextmanager
def gate_connection(port, close_angle=None):
    import serial

    owners = subprocess.run(["/usr/sbin/lsof", "-t", str(port),
                             str(port).replace("/cu.", "/tty.")],
                            capture_output=True, text=True, check=False)
    if owners.stdout.strip():
        raise RuntimeError(f"게이트 포트를 다른 앱이 사용 중이에요. {port}")
    board = serial.Serial(baudrate=115200, timeout=.10, write_timeout=.5, exclusive=True)
    board.port = str(port)
    board.dtr = False
    board.rts = False
    with board:
        sleep(.45)
        close_gate(board, close_angle)
        yield board


def watch_rules(latest, transforms, empty, request, once, *, ready, stop, after_change,
                gate=None, gate_close_angle=None, verifier=None):
    print("룰베이스 연속 감지 중 · 같은 모양의 합이 5면 빨간 버튼을 한 번 눌러요.", flush=True)
    accepted = reported = candidate = None
    previous_thumbs = None
    stable_since = last_frame = 0.
    press_due = False
    pending = None
    with ThreadPoolExecutor(max_workers=1, thread_name_prefix="halli-action") as actions:
        while not stop.is_set():
            if pending is not None:
                if pending.done():
                    result = pending.result()
                    pending = None
                    if not result.get("ok"):
                        raise RuntimeError(result["message"])
                    print(result["message"], flush=True)
                    if gate is not None:
                        candidate = previous_thumbs = None
                    if once:
                        return
                elif gate is not None:
                    stop.wait(.012)
                    continue
            if not latest:
                stop.wait(.01)
                continue
            stamp, frame = latest[-1]
            if monotonic() - stamp >= CAMERA_STALL_SECONDS:
                ready.clear()
                candidate = None
                stop.wait(.018)
                continue
            if stamp == last_frame:
                stop.wait(.008)
                continue
            if last_frame and stamp - last_frame >= CAMERA_STALL_SECONDS:
                candidate = None
            last_frame = stamp
            started = monotonic()
            cards, thumbs = rule_observation(frame, transforms, empty, verifier)
            reading_ms = (monotonic() - started) * 1000
            ready.set()
            labels = tuple((card["shape"], card["count"]) for card in cards)
            changing = (previous_thumbs is not None and any(
                cv2.mean(cv2.absdiff(new, old))[0] > 5
                for new, old in zip(thumbs, previous_thumbs, strict=True)))
            previous_thumbs = thumbs
            if labels != candidate or changing:
                candidate, stable_since = labels, stamp
                continue
            if stamp - stable_since < RULE_STABLE_SECONDS or monotonic() - stamp > .30:
                continue
            detail = " / ".join(map(describe_card, cards))
            if any(shape == "unknown" for shape, _ in labels):
                if labels != reported:
                    print(f"판독 보류 · {detail}", flush=True)
                    reported = labels
                continue
            if labels != accepted:
                totals = totals_by_shape(cards)
                accepted = labels
                press_due = 5 in totals.values() and not after_change
                after_change = False
                print(f"카드 확인 · {detail} · 판독 {reading_ms:.1f}ms", flush=True)
                reported = labels
            if not press_due or pending or stop.is_set():
                continue
            press_due = False
            delay_ms = (monotonic() - stable_since) * 1000
            print(f"누름 판정 · {detail} · 첫 프레임부터 {delay_ms:.0f}ms", flush=True)
            if request is None:
                print("시험 모드 · press-red 1건 감지", flush=True)
                if once:
                    return
            elif gate is None:
                pending = actions.submit(request, "press-red")
            else:
                print("Judge 합 5 확정 · 빨간 버튼 먼저", flush=True)
                pending = actions.submit(press_then_dump, request, gate, gate_close_angle)


def watch(latest, transforms, request, once, *, ready=None, stop=None, after_change=False,
          reader="onejev"):
    read = read_rules_card if reader == "rules" else read_card
    print("연속 감지 중. 어느 모양의 합이든 5가 되면 빨간 버튼을 한 번 눌러요.")
    start = monotonic()
    last_time = 0
    stable_pair = None
    checked_pair = None
    retry_pair = None
    retry_at = 0
    stable_since = start
    cached = [None, None]
    last_pressed = None
    stop = stop if stop is not None else Event()
    while not stop.is_set():
        timestamp, frame = latest[-1] if latest else (start, None)
        if monotonic() - timestamp >= CAMERA_STALL_SECONDS:
            if ready is not None:
                ready.clear()
            stable_pair = None
            stop.wait(0.02)
            continue
        if timestamp - last_time >= CAMERA_STALL_SECONDS:
            stable_pair = None
        if frame is None or timestamp == last_time:
            sleep(0.02)
            continue
        if ready is not None:
            ready.set()
        last_time = timestamp
        images = cards_on(frame, transforms, reader=reader)
        pair = [fingerprint(card) for card in images]
        if stable_pair is None or not same_pair(pair, stable_pair):
            stable_pair, stable_since = pair, timestamp
            continue
        if timestamp - stable_since < STABLE_SECONDS:
            continue
        if checked_pair is not None and same_pair(pair, checked_pair):
            continue
        if timestamp < retry_at and retry_pair is not None and same_pair(pair, retry_pair):
            continue

        if any(count == 0 for count, _ in pair):
            if timestamp - stable_since >= 0.40:
                last_pressed = None
                after_change = False
                checked_pair = pair
                print("대기 · 두 카드 위치에 앞면을 보여 주세요.")
            continue

        inference_start = monotonic()
        cards = []
        for i, image in enumerate(images):
            if stop.is_set():
                return
            cached_card = cached[i]
            if (cached_card is None or not same_card(pair[i], cached_card[0])
                    or not confident(cached_card[1])):
                cached_card = (pair[i], read(image))
                cached[i] = cached_card
            cards.append(cached_card[1])

        if stop.is_set():
            return
        current_time, current_frame = latest[-1]
        current_pair = [fingerprint(card) for card in cards_on(current_frame, transforms, reader=reader)]
        if monotonic() - current_time > 0.5 or not same_pair(pair, current_pair):
            continue
        totals = totals_by_shape(cards)
        if totals:
            checked_pair = pair
            retry_pair = None
        else:
            retry_pair = pair
            retry_at = monotonic() + 0.35
        should_press = 5 in totals.values()
        labels = tuple((card["shape"], card["count"]) for card in cards)
        if after_change and totals:
            if should_press:
                last_pressed = labels
            after_change = False
        summary = " / ".join(f"{SHAPE_LABELS[shape]} {count}" for shape, count in totals.items())
        # Send directly on the verified transition. Timeouts must never retry a press.
        if should_press and labels != last_pressed:
            last_pressed = labels
            action_start = monotonic()
            result = request("press-red") if request else None
            print(f"누름 판정 · {summary} · "
                  f"카드 판정 {action_start - inference_start:.2f}초")
            if result is None:
                print("시험 모드 · press-red 1건 감지")
            else:
                if not result.get("ok"):
                    raise RuntimeError(result["message"])
                print(result["message"])
            if once:
                return
        elif not should_press:
            if totals:
                last_pressed = None
            detail = " / ".join(map(describe_card, cards))
            reason = f"모양별 합계 {summary}" if totals else "판독 보류"
            print(f"대기 · {detail} · {reason}")


def run_detector(args):
    layouts = load_layouts(args.layout)
    if args.image:
        layout = next(iter(layouts.values()))
    else:
        camera, layout = select_camera(layouts)
    size, fps, transforms = get_layout(layout)
    read = read_rules_card if args.reader == "rules" else read_card
    empty = empty_slots(layout, args.layout.resolve().parent) if args.reader == "rules" else None
    verifier = None
    if args.reader == "rules" and layout.get("deal_verification"):
        from deal_verification import DealVision
        verifier = DealVision(args.layout.resolve().parent / layout["deal_verification"], size)
    request = None
    if not args.dry_run and not args.image:
        client = runpy.run_path(str(PROJECT / "gray-button"))
        status = client["start"]("status-red")
        if not status.get("ok") or not status.get("pose"):
            raise RuntimeError(status["message"])
        print(status["message"])
        request = client["request"]

    with ExitStack() as stack:
        gate = None
        if args.gate_port and request is not None:
            gate = stack.enter_context(gate_connection(args.gate_port, args.gate_close_angle))
            print(f"Judge 게이트 포트 연결 · {args.gate_port}", flush=True)
        if not args.image:
            stack.enter_context(camera_owner())
            camera_source = [None]
            ready, stop = stack.enter_context(control_server(args.dry_run, camera_source, gate is not None))
        if args.reader == "onejev":
            import card_reader

            runtime = stack.enter_context(TemporaryDirectory(prefix="card-button-"))
            card_reader.RUN = Path(runtime)
            stack.enter_context(card_reader.local_model())
        if args.image:
            frame = cv2.imread(str(args.image))
            if frame is None or frame.shape[1::-1] != size:
                raise ValueError("이미지 크기가 카드 배치 파일과 일치해야 해요.")
            if empty is None:
                cards = [read(card) for card in cards_on(frame, transforms, reader=args.reader)]
            else:
                cards, _ = rule_observation(frame, transforms, empty, verifier)
            print(json.dumps({"cards": cards, "totals": totals_by_shape(cards),
                              "decision": decision_for_cards(cards)},
                             ensure_ascii=False))
        elif not stop.is_set():
            print(f"카메라 자동 선택 · {camera} · {size[0]}×{size[1]}")
            print(f"카드 판독 방식 · {args.reader}")
            with camera_frames(camera, size, fps) as latest:
                camera_source[0] = latest
                if empty is None:
                    watch(latest, transforms, request, args.once, ready=ready, stop=stop,
                          after_change=args.after_change, reader=args.reader)
                else:
                    watch_rules(latest, transforms, empty, request, args.once, ready=ready, stop=stop,
                                after_change=args.after_change, gate=gate, gate_close_angle=args.gate_close_angle,
                                verifier=verifier)


def main():
    parser = argparse.ArgumentParser(description="카드 두 장을 보고 빨간 버튼을 눌러요.")
    parser.add_argument("command", nargs="?", default="watch",
                        choices=("start", "stop", "status", "watch"),
                        help="백그라운드 켜기, 끄기, 상태 확인, 현재 터미널에서 실행")
    parser.add_argument("--layout", type=Path, default=PROJECT / "card-layout.json")
    parser.add_argument("--reader", choices=("onejev", "rules"), default="rules",
                        help="카드 판독 방식")
    parser.add_argument("--gate-port", type=Path,
                        help="Judge가 합 5를 확정했을 때 게이트를 여는 ESP32 포트")
    parser.add_argument("--gate-close-angle", type=int, metavar="DEGREES",
                        help="이전 ESP32 펌웨어에 사용할 확인된 닫힘 각도 (0~180)")
    parser.add_argument("--dry-run", action="store_true", help="카드 판정만 확인")
    parser.add_argument("--once", action="store_true", help="첫 합계 5 판정 후 종료")
    parser.add_argument("--image", type=Path, help="저장된 전체 화면에서 인식만 한 번 확인")
    parser.add_argument("--after-change", action="store_true", help="현재 카드가 바뀐 뒤부터 누름")
    args = parser.parse_args()
    if args.gate_port and args.reader != "rules":
        parser.error("--gate-port는 룰베이스 Judge에서 사용해 주세요.")
    if args.gate_close_angle is not None and (not args.gate_port or not 0 <= args.gate_close_angle <= 180):
        parser.error("--gate-close-angle에는 --gate-port와 0~180 사이의 각도가 필요해요.")
    if args.command == "watch":
        run_detector(args)
    else:
        if args.once or args.image:
            parser.error("--once와 --image는 현재 터미널에서 실행할 때 사용해 주세요.")
        print(control_message(manage_detector(args)))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n카드 감지를 종료했어요.")
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(f"오류 · {exc}")
