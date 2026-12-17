"""Loopback operator console for the Mac-connected dealer and no-MCU game."""
from collections import deque
from contextlib import suppress
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import runpy
import secrets
import socket
import subprocess
from threading import Condition, Thread
from time import monotonic, sleep
from urllib.error import HTTPError
from urllib.request import urlopen
import webbrowser

import card_button as vision
from deal_verification import DealVision, inspect_supply
from halli_game import CameraTable, ConsoleMcu, LimaDealer, MacGame, NoCardPlaced, PROJECT

ASSETS = PROJECT / "console"
PORT = 8741
LABELS = vision.SHAPE_LABELS


class EndSession(Exception):
    pass


class WebMcu(ConsoleMcu):
    def __init__(self, console):
        super().__init__()
        self.console = console
        self.virtual_collection = True

    def wait_to_start(self):
        pass  # The authenticated start button is the start signal.

    def send(self, line):
        if line == "DUMP":
            self.console.event("득점 라운드 수거 처리 · 이전 카드 제외, 다음 배분")
            self.lines.put("DONE")
        elif line.startswith("SCORE "):
            self.console.update(scores=list(map(int, line.split()[1:])))


class WebGame(MacGame):
    def __init__(self, table, mcu, press, scores):
        super().__init__(table, table, mcu, press=press)
        self._scores.update(enumerate(scores, start=1))

    def update_display(self, old, new):
        super().update_display(old, new)
        self.mcu.console.update(phase=new.value, piles=self.deck_counts)

    def _do_deal(self):
        console = self.mcu.console
        side = "AB"[self._next_deck]
        with console.lock:
            console.update(target=side, deal=console.data["deal"] + 1)
        console.event(f"{side} 슬롯 배분")
        failed_outlet = None
        while True:
            with console.lock:
                while True:
                    if console.data["stopping"] or console.closed:
                        raise EndSession()
                    issues = console.blockers()
                    outlet = console.data["outlet"]
                    if failed_outlet is not None and not (
                        outlet == "grippable" or (outlet == "clear" and failed_outlet != "clear")
                    ):
                        issues.append("공급기 출구 변화 대기")
                    if not issues:
                        break
                    console.data["stage"] = f"{side} 배분 대기 · " + " / ".join(issues)
                    console.lock.wait(timeout=.25)
                console.update(stage=f"{side} 슬롯 배분")
            try:
                return super()._do_deal()
            except NoCardPlaced as exc:
                # The guest has confirmed that no pick took place and it is HOME.
                # The same slot stays pending until the camera sees a usable change.
                failed_outlet = exc.outlet
                console.event(f"{side} 미배분 · HOME 확인 · 출구가 준비되면 같은 차례 재개")


class Console:
    def __init__(self, completed_round=None):
        self.lock = Condition()
        self.latest = deque(maxlen=1)
        self.jpeg = b""
        self.cam_time = self.robot_time = self.red_time = 0
        self.table = None
        self.events = deque(maxlen=80)
        self.red = runpy.run_path(str(PROJECT / "gray-button"))["request"]
        self.data = dict(active=False, stopping=False, phase="IDLE", deal=0, target=None,
                         scores=[0, 0], piles=[0, 0], prompt=None, message="", stage="",
                         camera="검색 중", slots=[["unknown", 0]] * 2, aligned=False,
                         outlet="unknown", stable=False, q=[], home=False, model=[],
                         robot="연결 확인 중", red="확인 중", red_ready=False, pressing=False,
                         usb=[], judge=False, resume_pending=False)
        self.child = None
        self.active_dealer = None
        self.closed = False
        self.completed_round = completed_round
        if completed_round is not None:
            self.data.update(scores=completed_round["scores"], deal=completed_round["deal"],
                             resume_pending=True)
            self.events.extend(completed_round.get("events", [])[:self.events.maxlen])
            self.events.appendleft([completed_round["time"], "득점 반영 · AI %d / 사람 %d" %
                                    tuple(completed_round["scores"])])

    def event(self, message):
        with self.lock:
            self.events.appendleft([datetime.now().strftime("%H:%M:%S"), message])

    def update(self, **values):
        with self.lock:
            self.data.update(values)
            self.lock.notify_all()

    def blockers(self):
        d = self.data
        now = monotonic()
        issues = []
        if now - self.cam_time > 1:
            issues.append("카메라 프레임 대기")
        elif not d["aligned"]:
            issues.append("카메라 기준 위치 확인")
        else:
            for side, (shape, count) in zip("AB", d["slots"]):
                if shape == "unknown":
                    reading = LABELS.get(shape, shape) + (f" {count}" if count else "")
                    issues.append(f"{side} 슬롯 {reading} · 카드 앞면과 가림 확인")
            if d["outlet"] not in ("clear", "short", "very_short", "angled", "grippable"):
                issues.append("공급기 출구 확인")
            if not issues and not d["stable"]:
                issues.append("연속 프레임 확인 중")
        if now - self.robot_time > 3:
            issues.append(d["robot"])
        elif not d["home"] and not (self.active_dealer and self.active_dealer.ready_at_lever):
            issues.append("두산 HOME 복귀 필요")
        if now - self.red_time > 5 or not d["red_ready"]:
            issues.append("빨간 팔 대기 자세 확인 필요")
        return issues

    def snapshot(self):
        with self.lock:
            now = monotonic()
            return dict(self.data, blocked=self.blockers(), camera_live=now-self.cam_time < 1,
                        robot_live=now-self.robot_time < 3, red_live=now-self.red_time < 5,
                        events=list(self.events), time=datetime.now().strftime("%H:%M:%S"))

    def camera_loop(self):
        while not self.closed:
            try:
                device, layout = vision.select_camera(vision.load_layouts(PROJECT / "card-layout.json"))
                size, fps, transforms = vision.get_layout(layout)
                verifier = DealVision(PROJECT / layout["deal_verification"], size)
                with vision.camera_owner(), vision.camera_frames(device, size, fps) as source:
                    self.table = (transforms, verifier)
                    previous, streak, last = None, 0, 0
                    deadline = monotonic() + 6
                    while not self.closed:
                        sleep(.045)
                        if monotonic() > deadline:
                            raise RuntimeError("카메라 입력 시간 초과")
                        if not source or source[-1][0] == last:
                            continue
                        stamp, frame = source[-1]
                        slots = verifier.slots(frame)
                        outlet = verifier.pickup_evidence(frame)
                        aligned = verifier.aligned(frame)
                        reading = slots, outlet, aligned
                        streak = streak + 1 if reading == previous and stamp-last < .5 else 1
                        previous, last, deadline = reading, stamp, monotonic()+4
                        ok, encoded = vision.cv2.imencode(".jpg", frame, [vision.cv2.IMWRITE_JPEG_QUALITY, 76])
                        with self.lock:
                            self.latest.append((stamp, frame))
                            self.cam_time = stamp
                            if ok:
                                self.jpeg = encoded.tobytes()
                            self.update(camera=device, slots=slots, outlet=outlet,
                                        aligned=aligned, stable=streak >= 3)
            except Exception as exc:
                self.update(camera=str(exc))
                sleep(2)

    def feedback_loop(self):
        script = (ASSETS / "doosan_feedback.py").read_text()
        command = 'cd ~/halli-demo/halli_galli_dealer && source ./env.sh && exec python3 -u -c "$1"'
        while not self.closed:
            try:
                with subprocess.Popen(["limactl","shell","halli-doosan","bash","-lc",command,"feedback",script],
                                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                      stdin=subprocess.DEVNULL) as proc:
                    self.child = proc
                    for line in proc.stdout:
                        if self.closed:
                            proc.terminate()
                            break
                        if line.startswith("{"):
                            result = json.loads(line)
                            with self.lock:
                                self.robot_time = monotonic() if result["q"] else 0
                                result.setdefault("robot", "관절 피드백 수신")
                                self.update(**result)
                        elif line.strip():
                            self.update(robot=line.strip()[-140:])
            except (ValueError, OSError) as exc:
                self.update(robot=str(exc))
            sleep(2)

    def devices_loop(self):
        from serial.tools.list_ports import comports
        while not self.closed:
            try:
                if not self.data["pressing"]:
                    red = self.red("status-red", timeout=1)
                    with self.lock:
                        self.red_time = monotonic()
                        self.update(red=red["message"], red_ready=bool(red.get("ok") and red.get("pose")))
            except (RuntimeError, OSError, ValueError) as exc:
                self.update(red=str(exc), red_ready=False)
            try:
                ports = [p.device for p in comports() if p.device.startswith("/dev/cu.usb")]
                self.update(usb=ports)
            except OSError:
                self.update(usb=[])
            judge = False
            try:
                with urlopen("http://127.0.0.1:18011/", timeout=.5):
                    pass
            except HTTPError as exc:
                judge = exc.code == 404 and b"Unknown endpoint" in exc.read(256)
            except OSError:
                pass
            self.update(judge=judge)
            sleep(1.5)

    def inspect_feed(self, nonce):
        return inspect_supply(self.latest, self.table[1], nonce,
                              lambda: self.data["stopping"], self.event, include_direction=True)

    def action(self, action, body):
        with self.lock:
            if action == "start":
                if self.data["active"]:
                    raise ValueError("이미 게임이 진행 중이에요.")
                reasons = self.blockers()
                if reasons:
                    raise ValueError(" / ".join(reasons))
                initial = tuple(tuple(card) for card in self.data["slots"])
                carry = self.completed_round
                if carry and any(card != ("empty", 0) and card != tuple(recorded)
                                 for card, recorded in zip(initial, carry["slots"])):
                    raise ValueError("득점 이후 슬롯에 새 카드가 있어 배분 차례를 확인해 주세요.")
                scores = list(carry["scores"]) if carry else [0, 0]
                self.update(active=True, stopping=False, deal=carry["deal"] if carry else 0,
                            scores=scores, piles=[0,0], phase="INIT", stage="", message="",
                            target=None, resume_pending=False)
                self.completed_round = None
                Thread(target=self.game_loop, args=(initial, scores, carry is not None), daemon=True).start()
            elif action == "finish" and self.data["active"]:
                self.update(stopping=True)
                self.event("게임 종료 요청")
                self.lock.notify_all()
            else:
                raise ValueError("현재 사용할 수 없는 명령이에요.")

    def dealer_line(self, line):
        if line.startswith(("[MOVE]", "[GRIPPER]", "[LIFT]", "[FEED]", "[PICK]", "[DELIVERY]", "[CYCLE]")):
            self.update(stage=line)
            self.event(line)

    def press(self):
        if self.data["stopping"]:
            raise EndSession()
        self.update(pressing=True)
        try:
            self.event("합 5 · 빨간 팔 누름 시작")
            result = self.red("press-red")
            if not result.get("ok"):
                raise RuntimeError(result["message"])
            self.event(result["message"])
        finally:
            self.update(pressing=False)

    def game_loop(self, initial, scores, continuing):
        phase, message = "END", "게임 종료"
        try:
            transforms, verifier = self.table
            with LimaDealer(self.inspect_feed, self.dealer_line, continuous=True) as dealer:
                with self.lock:
                    self.active_dealer = dealer
                table = CameraTable(self.latest, transforms, dealer=dealer, verifier=verifier)
                # A scored round may still be on the physical table in no-MCU mode.
                table.collected = [c if c[0] != "empty" else None for c in initial]
                if any(table.collected) and not continuing:
                    self.event("시작 전 놓여 있던 카드 제외 · A부터 새 게임")
                game = WebGame(table, WebMcu(self), self.press, scores)
                self.event("득점 다음 라운드 · A부터 연속 배분" if continuing else "새 게임 시작")
                game.run()
        except EndSession:
            pass
        except Exception as exc:
            phase, message = "REVIEW", str(exc)
        finally:
            with self.lock:
                self.active_dealer = None
                self.update(active=False, stopping=False, phase=phase, message=message, prompt=None, target=None)
                self.event(message)
                self.lock.notify_all()


def serve(resume_round=None):
    url = f"http://127.0.0.1:{PORT}"
    token = secrets.token_urlsafe(32)
    completed_round = None
    if resume_round is not None:
        completed_round = json.loads(resume_round.read_text(encoding="utf-8"))
        if (completed_round.get("status") != "committed"
                or len(completed_round.get("scores", [])) != 2
                or not all(type(v) is int for v in completed_round["scores"])
                or len(completed_round.get("slots", [])) != 2
                or not isinstance(completed_round.get("deal"), int)):
            raise ValueError("득점이 확정된 라운드 기록이 필요해요.")
    console = Console(completed_round)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, mime, data):
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            with suppress(BrokenPipeError, ConnectionResetError):
                self.wfile.write(data)

        def do_GET(self):
            if self.headers.get("Host") != f"127.0.0.1:{PORT}":
                return self.send_error(403)
            path = self.path.split("?")[0]
            if path == "/":
                html = (ASSETS / "index.html").read_text().replace("__TOKEN__", token)
                return self.reply(200,"text/html; charset=utf-8",html.encode())
            if path == "/api/state":
                return self.reply(200,"application/json", json.dumps(console.snapshot()).encode())
            if path == "/frame.jpg" and console.jpeg:
                return self.reply(200,"image/jpeg",console.jpeg)
            if path in ("/app.js","/style.css"):
                mime = "text/javascript" if path.endswith(".js") else "text/css"
                return self.reply(200,mime,(ASSETS / path[1:]).read_bytes())
            self.send_error(404)

        def do_POST(self):
            if (self.headers.get("Host") != f"127.0.0.1:{PORT}" or self.headers.get("Origin") != url
                    or self.headers.get("X-Console-Key") != token):
                return self.send_error(403)
            if self.path not in ("/api/start", "/api/finish"):
                return self.send_error(404)
            try:
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length <= 1024:
                    raise ValueError("요청 크기 오류")
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError("요청 형식 오류")
                console.action(self.path[5:], body)
            except (ValueError, OSError) as exc:
                return self.reply(409, "application/json", json.dumps({"error": str(exc)}).encode())
            self.reply(200,"application/json",b'{"ok":true}')

    try:
        http = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    except OSError:
        # Only reuse our own running console.
        with urlopen(url, timeout=1) as existing:
            if b'halli-console-app' not in existing.read(4096):
                raise RuntimeError("콘솔 포트를 다른 프로그램이 사용 중이에요.")
        webbrowser.open(url)
        return 0
    if vision.control_request("status") == "preview":
        subprocess.run([str(PROJECT / "card-button"), "stop"], check=True)
    console.event("콘솔 연결 · 실물 장치 상태 확인")
    for monitor in (console.camera_loop, console.feedback_loop, console.devices_loop):
        Thread(target=monitor, daemon=True).start()
    print(url, flush=True)
    webbrowser.open(url)
    try:
        http.serve_forever()
    finally:
        console.closed = True
        if console.child and console.child.poll() is None:
            console.child.terminate()
        http.server_close()
    return 0
