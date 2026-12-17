"""Connect the Mac camera and red-button action to the team's Halli Galli controller."""

import argparse
import base64
from collections import deque
from threading import Event
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
import logging
from pathlib import Path
from queue import SimpleQueue
import runpy
import subprocess
import sys
from time import monotonic, sleep
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
from uuid import uuid4

import card_button as vision
from deal_verification import DealCheck, DealVision, inspect_supply
from lima_deal_one import inspection_reply

PROJECT = Path(__file__).resolve().parent
from halligalli import Card, Classifier, Dealer, GameConfig, GameController, Mcu, State
from halligalli.hardware import SerialMcu
from halligalli.mocks import MockClassifier, MockDealer, MockMcu


class MacSerialMcu(SerialMcu):
    def verify_idle(self):
        # Read through boot, then check for a continuous stream of false presses.
        started = monotonic()
        events = 0
        self._ser.timeout = 0.12
        try:
            while monotonic() - started < 2.6:
                line = self._ser.read_until(size=128).strip()
                if monotonic() - started >= 0.8 and line in (b"B1", b"B2"):
                    events += 1
        finally:
            self._ser.timeout = None
        if events >= 3:
            raise RuntimeError(f"시작 전 버튼 이벤트가 {events}건 들어왔어요. "
                               "두 버튼의 입력이 안정되면 게임을 시작해 주세요.")


class ConsoleMcu(Mcu):
    """Use the terminal for scores and acknowledgement of manual card clearing."""

    def __init__(self, virtual_collection=False):
        self.virtual_collection = virtual_collection
        self.lines = SimpleQueue()

    def wait_to_start(self):
        input("준비 완료 · 두산 HOME과 작업 구역을 확인한 뒤 Enter로 시작하세요. ")

    def read_line(self):
        return self.lines.get()

    def send(self, line):
        if line == "DUMP":
            if not self.virtual_collection:
                input("두산 팔이 HOME에서 멈췄는지 확인한 뒤 카드를 치우고, "
                      "작업 구역 밖에서 Enter를 누르세요. ")
            self.lines.put("DONE")
        elif line.startswith("SCORE "):
            _, ai, human = line.split()
            print(f"점수 · AI {ai} / 상대 {human}", flush=True)

    def close(self):
        self.lines.put(None)


class MatchButtons(Mcu):
    """Map the observed wire code for the AI button onto player 1."""

    def __init__(self, transport, ai_button):
        self.transport = transport
        self.players = {ai_button: "B1", ("B1" if ai_button == "B2" else "B2"): "B2"}

    def read_line(self):
        wire_line = self.transport.read_line()
        return self.players.get(wire_line, wire_line)

    def send(self, line):
        self.transport.send(line)

    def close(self):
        self.transport.close()


class JudgeClient:
    def __init__(self, url, game_id):
        self.url = url.rstrip("/")
        self.game_id = game_id

    def call(self, path, data=None):
        headers = {"Content-Type": "application/json"}
        body = None if data is None else json.dumps({"game_id": self.game_id, **data}).encode()
        request = Request(f"{self.url}/v1/{path}", data=body, headers=headers)
        try:
            with urlopen(request, timeout=16) as response:
                return json.load(response)
        except HTTPError as exc:
            try:
                message = json.load(exc)["error"]
            except (ValueError, KeyError):
                message = f"HTTP {exc.code}"
            raise RuntimeError(f"4090 Judge · {message}") from exc
        except (OSError, URLError, ValueError) as exc:
            raise RuntimeError(f"4090 Judge 응답을 확인할 수 없어요. {exc}") from exc


class RosDealer:
    def __init__(self, judge, game):
        self.judge = judge
        current = game["dealer"]
        self.next_seq = 1 if current is None else current["deal_seq"]
        if current is not None and current["status"] == "open":
            self.next_seq += 1

    def wait_for_open(self, side):
        seq = self.next_seq
        cycle = self.judge.call("dealer-ready", {"deal_seq": seq, "slot": side})
        print(f"딜러 대기 · {self.judge.game_id} / {seq} / {side}", flush=True)
        while cycle["status"] == "ready":
            sleep(.05)
            cycle = self.judge.call(f"games/{self.judge.game_id}")["dealer"]
        if (cycle["deal_seq"], cycle["slot"], cycle["status"]) != (seq, side, "open"):
            raise RuntimeError("현재 슬롯에 해당하는 딜러 Open 신호를 확인할 수 없어요.")
        self.next_seq += 1
        print(f"딜러 Open 수신 · {side} 카드 판독 시작", flush=True)


class NoCardPlaced(RuntimeError):
    def __init__(self, outlet, message):
        super().__init__(message)
        self.outlet = outlet


class LimaDealer:
    def __init__(self, inspect_feed=None, on_line=None, *, continuous=False):
        self.inspect_feed = inspect_feed
        self.on_line = on_line
        self.continuous = continuous
        self._process = None
        self._at_lever = False

    def __enter__(self):
        return self

    def __exit__(self, exc_type, *_):
        try:
            self.close()
        except (OSError, RuntimeError) as exc:
            if exc_type is None:
                raise
            logging.warning("두산 종료 상태 확인 실패 · %s", exc)

    @property
    def ready_at_lever(self):
        return self._at_lever and self._process is not None and self._process.poll() is None

    @staticmethod
    def _command(side):
        script = (PROJECT / "lima_deal_one.py").read_text()
        command = 'cd "$HOME/halli-demo/halli_galli_dealer" && source ./env.sh && exec python3 -u -c "$@"'
        return ["limactl", "shell", "halli-doosan", "bash", "-lc", command, "dealer", script, side]

    def _start(self, *args):
        return subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, bufsize=1)

    def _read_until(self, process, marker=None):
        last = ""
        unplaced = None
        for line in process.stdout:
            line = line.strip()
            if not line:
                continue
            last = line
            if line == marker:
                return
            if line.startswith("HALLI_INSPECT "):
                if not process.stdin.closed:
                    nonce = line.split()[-1]
                    verdict = inspection_reply(nonce, self.inspect_feed(nonce))
                    process.stdin.write(f"{nonce} {verdict}\n")
                    process.stdin.flush()
            elif line.startswith("HALLI_NO_PLACEMENT "):
                verdict = line.split()[-1]
                if verdict in ("clear", "short", "very_short", "angled", "unknown"):
                    unplaced = verdict
                elif verdict in ("angled_upper", "angled_lower", "angled_ready_upper", "angled_ready_lower"):
                    unplaced = "angled"
            elif self.on_line:
                self.on_line(line)
        if process.wait() or marker is not None:
            if unplaced is not None:
                raise NoCardPlaced(unplaced, last)
            raise RuntimeError(f"두산 배분 중단 · {last or '응답 없음'}")

    def wait_for_open(self, side, *, retry_staged=False):
        if side not in ("A", "B"):
            raise ValueError("배분 위치는 A 또는 B여야 해요.")
        if not self.continuous:
            if retry_staged:
                raise ValueError("보정이 끝난 카드 집기는 연속 배분 모드에서 실행해 주세요.")
            args = self._command(side)
            if self.inspect_feed is None:
                subprocess.run(args, check=True)
            else:
                with self._start(*args, "--verified-feed") as process:
                    self._read_until(process)
            return
        if self.inspect_feed is None:
            raise ValueError("연속 배분에는 공급기 카메라 판독이 필요해요.")
        if self._process is None:
            self._process = self._start(*self._command("--continuous"))
            self._read_until(self._process, "HALLI_READY")
        self._at_lever = False
        try:
            request = f"PICK {side}" if retry_staged else side
            self._process.stdin.write(f"{request}\n")
            self._process.stdin.flush()
            self._read_until(self._process, f"HALLI_PLACED {side}")
        except NoCardPlaced:
            process, self._process = self._process, None
            with process:
                pass
            raise
        self._at_lever = True

    def close(self):
        process, self._process = self._process, None
        self._at_lever = False
        if process is not None:
            with process:
                process.stdin.close()
                self._read_until(process, "HALLI_PARKED")
                if process.wait():
                    raise RuntimeError("두산 HOME 복귀 후 딜러 종료 실패")




class MacGame(GameController):
    def __init__(self, dealer, classifier, mcu, press=None):
        self.console_input = isinstance(mcu, ConsoleMcu)
        config = GameConfig(dump_timeout=6.0)
        if self.console_input:
            config.grace_period = 0.0
        super().__init__(dealer, classifier, mcu, config,
                         start_signal=mcu.wait_to_start if self.console_input else lambda: None,
                         on_transition=self.update_display)
        self.table = classifier
        self.mcu = mcu
        self.press = press
        self.displayed = None

    def update_display(self, old, new):
        scores = self.scores
        score = (scores[1], scores[2])
        if score != self.displayed:
            self.mcu.send(f"SCORE {score[0]} {score[1]}")
            self.displayed = score

    def _do_deal(self):
        if getattr(self.table, "verifier", None):
            self.table.expected_before = tuple(
                (deck.top.type, deck.top.num) if deck.top else ("empty", 0) for deck in self._decks
            )
        super()._do_deal()

    def _do_dump(self):
        if getattr(self.mcu, "virtual_collection", False):
            self.table.collected = list(self.table.physical_cards)
        super()._do_dump()

    def _do_wait(self):
        if self.press is None:
            return super()._do_wait()
        verified = getattr(self.table, "verified_cards", None)
        if verified is not None:
            expected = tuple((d.top.type, d.top.num) if d.top else ("empty", 0) for d in self._decks)
            if verified != expected:
                raise RuntimeError("카메라의 두 카드와 게임의 맨 위 카드가 달라 버튼 판정을 보류했어요.")
        if self.console_input:
            self.press()
            self.on_buzzer(1)
            return super()._do_wait()
        with ThreadPoolExecutor(max_workers=1) as arm:
            motion = arm.submit(self.press)
            # Keep receiving physical button events while the arm is in flight.
            super()._do_wait()
            motion.result()  # Finish the button action before moving the gate.


class ServerJudgedGame(MacGame):
    def __init__(self, table, mcu, press, judge, game, *, ejections=None):
        super().__init__(table, table, mcu, press=press)
        self.ejections = ejections
        if ejections is not None:
            self._start_signal = ejections.prepare
        self.table = table
        self.judge = judge
        self.claim_seq = game["last_claim"]
        self._scores.update({1: game["scores"]["ai"], 2: game["scores"]["human"]})
        self.gate_claim = None

    def claim(self, player, expects):
        slots, images, regions = [], [], []
        for i, deck in enumerate(self._decks):
            top = deck.top
            slots.append(None if top is None else {"shape": top.type, "count": top.num, "pile": len(deck)})
            image, region = (None, None) if top is None else self.table.card_evidence(i)
            images.append(image)
            regions.append(region)
        self.claim_seq += 1
        arm_in_flight = (expects == "award" and self.press is not None and self.state is State.WAIT
                         and not self.console_input)
        answer = self.judge.call("claims", {"claim_seq": self.claim_seq, "slots": slots,
                                           "slot_images": images, "slot_regions": regions, "expected": expects,
                                           "first_button": "ai" if player == 1 else "human",
                                           "arm_in_flight": arm_in_flight})
        result = answer["result"]
        if self.ejections and expects == "award":
            gate = answer["game"].get("gate") or {}
            if (answer.get("replayed") is not False or gate.get("claim_seq") != self.claim_seq
                    or result.get("points", 0) <= 0):
                raise RuntimeError(f"새 득점이 확인되지 않았어요. {result}")
        if result["verdict"] != expects:
            raise RuntimeError(f"4090 Judge가 {self.judge.game_id}의 {self.claim_seq}번 판정을 보류했어요. {result}")
        scores = answer["game"]["scores"]
        self._scores.update({1: scores["ai"], 2: scores["human"]})
        print(f"4090 Judge · {result} · 점수 {scores}")
        return answer["game"]["gate"]

    def _award(self, player):
        self.gate_claim = self.claim(player, "award")
        self._ignore_until = monotonic() + self._cfg.grace_period

    def _penalize(self, player, reason):
        self.claim(player, "penalty")

    def on_buzzer(self, player):
        with self._lock:
            if self.gate_claim is not None or self._state is State.DUMP:
                return
            try:
                super().on_buzzer(player)
            except RuntimeError as exc:
                self._mcu_error = exc

    def _do_dump(self):
        if self.gate_claim is None:
            raise RuntimeError("확정된 버튼 입력이 없어 게이트를 열지 않았어요.")
        claim = {"claim_seq": self.gate_claim["claim_seq"]}
        if self.gate_claim["status"] == "waiting_for_arm":
            self.judge.call("arm-returned", claim)
        if self.ejections:
            self.ejections.before(self.table.verified_cards, self.claim_seq)
        if not self.judge.call("gate-claim", claim)["execute"]:
            raise RuntimeError("4090 Judge의 게이트 실행권을 확인할 수 없어요.")
        if self.ejections:
            self.ejections.observe(super()._do_dump)
            self._check_mcu()
        else:
            super()._do_dump()
        ack = self.judge.call("gate-done", claim)
        with self._lock:
            if self.ejections and self.ejections.confirm(ack["game"]):
                self._transition(State.END)
            self.gate_claim = None
            self._ignore_until = 0.


def read_card(prepared):
    result = vision.read_rules_card(prepared)
    if vision.confident(result):
        return Card(result["count"], result["shape"])
    return None


class CameraTable(Dealer, Classifier):
    def __init__(self, latest, transforms, empty=((), ()), dealer=None, verifier=None):
        self.latest = latest
        self.transforms = transforms
        self.finished = False
        self.empty = empty
        self.dealer = dealer
        self.scoring_frame = None
        self.verifier = verifier
        self.check = None
        self.verified_cards = None
        self.expected_before = None
        self.collected = [None, None]
        self.physical_cards = None

    def card_evidence(self, deck_index):
        if self.scoring_frame is None:
            raise RuntimeError("Judge에 보낼 카드 프레임을 아직 읽지 못했어요.")
        crop, = vision.crop_slots(self.scoring_frame, [self.transforms[deck_index]])
        silhouette, boxes, outlines = vision.prepare_card(crop)
        ok, image = vision.cv2.imencode(".png", silhouette)
        if not ok:
            raise RuntimeError("Judge용 카드 이미지를 인코딩할 수 없어요.")
        regions = {"distinct_dark_regions": len(boxes), "bounding_boxes": boxes, "region_outlines": outlines}
        return "data:image/png;base64," + base64.b64encode(image).decode("ascii"), regions

    def deal_card(self, deck_index):
        side = "A" if deck_index == 0 else "B"
        if self.verifier:
            if not self.latest or monotonic() - self.latest[-1][0] > .5:
                raise RuntimeError("배분 전 카메라 프레임이 오래됐어요.")
            before = self.latest[-1][1]
            visible = self.verifier.slots(before)
            effective = []
            for i, card in enumerate(visible):
                if card == ("empty", 0):
                    self.collected[i] = None
                effective.append(("empty", 0) if card == self.collected[i] else card)
            if self.expected_before is not None and tuple(effective) != self.expected_before:
                labels = [vision.SHAPE_LABELS.get(shape, shape) + (f" {n}" if n else "")
                          for shape, n in self.verifier.slots(before)]
                raise RuntimeError(f"배분 전 슬롯 확인 · A {labels[0]} / B {labels[1]}. "
                                   "새 게임은 두 슬롯을 비운 뒤 시작해 주세요.")
            self.check = DealCheck(self.verifier, before, deck_index,
                                   require_outlet=self.dealer is not None,
                                   allow_staged_card=isinstance(self.dealer, LimaDealer))
        if self.dealer is not None:
            if self.check is None:
                self.dealer.wait_for_open(side)
                return
            done = Event()

            def observe_outlet():
                stamp = monotonic()
                while not done.wait(.025):
                    if not self.latest:
                        continue
                    now, frame = self.latest[-1]
                    if now > stamp and monotonic() - now < .4:
                        if now - stamp > .5:
                            self.check.feed_frames = 0
                        self.check.see_feed(frame)
                        stamp = now

            with ThreadPoolExecutor(max_workers=1) as worker:
                observation = worker.submit(observe_outlet)
                try:
                    self.dealer.wait_for_open(side)
                finally:
                    done.set()
                    observation.result()
            return
        answer = input(f"카드를 {side} 위치에 놓고 Enter · 종료 q ")
        self.finished = answer.strip().lower() == "q"

    def classify_card(self, deck_index):
        if self.finished:
            return Card(0, "H")
        if self.check is not None:
            self.verified_cards = None
            result, frame = self.await_verified_card()
            if result["decision"] == "review":
                print(json.dumps(result, ensure_ascii=False), flush=True)
                raise RuntimeError(result["reason"])
            self.scoring_frame = frame
            self.physical_cards = result["cards"]
            self.collected[deck_index] = None
            self.verified_cards = tuple(("empty", 0) if c == self.collected[i] else c
                                        for i, c in enumerate(self.physical_cards))
            live_cards = [dict(shape=shape, count=count, reader="rules") for shape,count in self.verified_cards]
            result.update(round_cards=self.verified_cards, totals=vision.totals_by_shape(live_cards),
                          decision=vision.decision_for_cards(live_cards))
            print(json.dumps(result, ensure_ascii=False), flush=True)
            shape, count = self.verified_cards[deck_index]
            return Card(count, shape)
        started = monotonic()
        stamp = started
        previous = previous_thumb = None
        stable_since = started
        while monotonic() - started < 3.0:
            if not self.latest or self.latest[-1][0] <= stamp:
                sleep(0.02)
                continue
            stamp, frame = self.latest[-1]
            observed, thumbs = vision.rule_observation(frame, self.transforms, self.empty)
            reading = observed[deck_index]
            card = Card(reading["count"], reading["shape"]) if vision.confident(reading) else None
            thumb = thumbs[deck_index]
            changing = previous_thumb is not None and (
                vision.cv2.mean(vision.cv2.absdiff(thumb, previous_thumb))[0] > 5
            )
            previous_thumb = thumb
            if card != previous or changing:
                previous, stable_since = card, stamp
            elif card is not None and stamp - stable_since >= vision.STABLE_SECONDS:
                self.scoring_frame = frame
                return card
        raise RuntimeError("카드를 3초 안에 읽지 못했어요. 지정 위치에 앞면을 놓아 주세요.")

    def await_verified_card(self):
        stamp = monotonic()
        deadline = stamp + 3
        frames = deque(maxlen=3)
        result = {"decision": "review", "reason": "신선한 카메라 프레임 부족"}
        while monotonic() < deadline:
            sleep(.025)
            if not self.latest:
                continue
            now, frame = self.latest[-1]
            if now <= stamp or monotonic() - now > .4:
                continue
            if now - stamp > .5:
                frames.clear()
            stamp = now
            frames.append(frame)
            if len(frames) == 3:
                result = self.check.result(list(frames))
                if result["decision"] != "review":
                    return result, frame
        return result, None


def demo():
    samples = PROJECT / "examples/cards"
    cards = []
    for suffix, expected in (("a", 4), ("b", 1)):
        path = samples / f"innomaker-4-1-{suffix}.png"
        image = vision.cv2.imread(str(path))
        if image is None:
            raise RuntimeError(f"샘플 이미지를 읽을 수 없어요. {path}")
        card = read_card(vision.prepare_card(image, reader="rules"))
        if card != Card(expected, "bar"):
            raise RuntimeError(f"샘플 판독 결과가 라벨과 달라요. {path}")
        cards.append(card)
    dealer = MockDealer([*cards, Card(0, "H")])
    transport = MockMcu()
    print("저장 카드 2장과 가상 MCU로 시연해요.")
    game = MacGame(dealer, MockClassifier(dealer), MatchButtons(transport, "B2"),
                   press=lambda: transport.press(2))
    scores = game.run()
    expected = ["SCORE 0 0", "SCORE 2 0", "DUMP"]
    if scores != {1: 2, 2: 0} or transport.sent != expected:
        raise RuntimeError(f"시연 결과가 예상과 달라요. {scores} {transport.sent}")
    print(f"가상 MCU 송신 · {' → '.join(transport.sent)} · DONE 수신")


def red_button_action():
    client = runpy.run_path(str(PROJECT / "gray-button"))
    status = client["start"]("status-red")
    if not status.get("ok") or not status.get("pose"):
        raise RuntimeError(status["message"])

    def press():
        result = client["request"]("press-red")
        if not result.get("ok"):
            raise RuntimeError(result["message"])
        print(result["message"])

    return press


def replay_deal(args):
    layout = vision.load_layouts(args.layout)[args.camera]
    verifier = DealVision(args.layout.resolve().parent / layout["deal_verification"], layout["size"])

    def load(path):
        frame = vision.cv2.imread(str(path))
        if frame is None:
            raise ValueError(f"프레임을 읽을 수 없어요. {path}")
        return frame

    check = DealCheck(verifier, load(args.before), "AB".index(args.slot))
    for frame in distinct_frames(map(load, args.feed)):
        check.see_feed(frame)
    result = check.result(list(distinct_frames(map(load, args.after))))
    print(json.dumps(result, ensure_ascii=False), flush=True)
    return 2 if result["decision"] == "review" else 0


def distinct_frames(frames):
    previous = None
    for frame in frames:
        if previous is None or not vision.np.array_equal(frame, previous):
            yield frame
        previous = frame


def play(args):
    judge = game = None
    if args.judge_url:
        judge = JudgeClient(args.judge_url, args.game_id or uuid4().hex[:12])
        game = judge.call(f"games/{judge.game_id}")
        if game["gate"] is not None or game["review"] is not None:
            raise RuntimeError(f"Judge 게임 {judge.game_id}에 확인 중인 라운드가 있어요.")
        print(f"4090 Judge 연결 · 게임 {judge.game_id}", flush=True)
        if getattr(args, "scored_ejections", None) and (game["last_claim"] or game["last_gate"]):
            raise RuntimeError("배출 횟수 제한은 새 게임에서만 시작할 수 있어요.")
    dealer = RosDealer(judge, game) if args.ros_dealer else None
    if args.lima_dealer:
        dealer = LimaDealer(continuous=True)
    port = Path(args.port)
    if not args.no_mcu:
        if not port.exists():
            raise RuntimeError(f"ESP32 시리얼 포트가 없어요. {port}")
        other_name = args.port.replace("/cu.", "/tty.")
        owners = subprocess.run(["lsof", "-t", *dict.fromkeys((args.port, other_name))],
                                capture_output=True, text=True, check=False)
        if owners.stdout.strip():
            raise RuntimeError(f"{port}를 다른 앱이 사용 중이에요. Arduino Serial Monitor를 닫아 주세요.")

    camera, layout = vision.select_camera(vision.load_layouts(args.layout))
    size, fps, transforms = vision.get_layout(layout)
    if args.lima_dealer and vision.control_request("status") == "preview":
        print("카드 미리보기에서 게임으로 카메라를 전환해요.", flush=True)
        subprocess.run([str(PROJECT / "card-button"), "stop"], check=True)
    with vision.camera_owner(), vision.camera_frames(camera, size, fps) as latest, ExitStack() as resources:
        session = None
        if getattr(args, "scored_ejections", None):
            from scored_ejections import Ejections, GateButtons, GuardedDealer, start_check
            session = start_check(resources, latest, size, judge)
        if args.no_mcu:
            deadline = monotonic() + 5
            while not latest and monotonic() < deadline:
                sleep(.05)
            if not latest:
                raise RuntimeError("카드 카메라에서 프레임을 받지 못했어요.")
            mcu = ConsoleMcu(virtual_collection=args.lima_dealer and judge is None)
            print(f"카메라 · {camera} | ESP32 없이 빨간 팔 자동 동작")
        else:
            print("두 버튼에서 손을 뗀 상태로 ESP32 입력을 확인해요.")
            transport = MacSerialMcu(args.port)
            resources.callback(transport.close)
            transport.verify_idle()
            print(f"카메라 · {camera} | ESP32 · {port} | AI 버튼 신호 · {args.ai_button}")
            mcu = (GateButtons if session else MatchButtons)(transport, args.ai_button)
        directory = args.layout.resolve().parent
        profile = layout.get("deal_verification")
        verifier = DealVision(directory / profile, size) if profile else None
        if args.lima_dealer and verifier is None:
            raise ValueError("두산 배분 검증을 위한 카메라 보정 파일이 필요해요.")
        if session:
            verifier = session.evidence.camera
            dealer = resources.enter_context(GuardedDealer(session, judge))
        elif args.lima_dealer:
            dealer.inspect_feed = lambda nonce: inspect_supply(latest, verifier, nonce, include_direction=True)
            resources.enter_context(dealer)
        table = CameraTable(latest, transforms, vision.empty_slots(layout, directory), dealer, verifier)
        press = red_button_action() if args.red_arm or args.no_mcu else None
        if judge is None:
            MacGame(table, table, mcu, press=press).run()
        else:
            ejections = None
            if session:
                ejections = Ejections(args.scored_ejections, session, mcu)
                press = dealer.guarded_press(press)
            ServerJudgedGame(table, mcu, press, judge, game, ejections=ejections).run()
            if session:
                if len(ejections.done) != args.scored_ejections:
                    raise RuntimeError("목표 배출 횟수 전에 게임이 중단됐어요.")
                dealer.finish()


def main():
    parser = argparse.ArgumentParser(description="팀 아두이노와 Mac 카메라로 할리갈리를 진행해요.")
    subcommands = parser.add_subparsers(dest="mode", required=True)
    console = subcommands.add_parser("console", help="Mac 게임 콘솔과 실시간 디지털 트윈 열기")
    console.add_argument("--resume-round", type=Path, help="득점 완료 기록에서 다음 라운드 이어가기")
    subcommands.add_parser("demo", help="저장 카드와 가상 MCU로 검증")
    files = subcommands.add_parser("station-files", help="장비 연결 없이 nojudge의 로컬 파일 확인")
    files.add_argument("--copy-from", type=Path, help="같은 작업대의 원본 폴더에서 필요한 파일만 복사")
    replay = subcommands.add_parser("verify-deal", help="실제 배분 프레임으로 공급·착지·판정 검증")
    replay.add_argument("--layout", type=Path, default=PROJECT / "card-layout.json")
    replay.add_argument("--camera", default="Innomaker-U20CAM-720P")
    replay.add_argument("--slot", choices=("A", "B"), required=True)
    replay.add_argument("--before", type=Path, required=True)
    replay.add_argument("--feed", type=Path, nargs="+", required=True)
    replay.add_argument("--after", type=Path, nargs="+", required=True)
    live = subcommands.add_parser("play", help="실물 카메라와 로봇으로 실행")
    live.add_argument("--port", default="/dev/cu.usbserial-0001")
    live.add_argument("--ai-button", choices=("B1", "B2"),
                      help="AI 버튼을 직접 눌렀을 때 ESP32가 보낸 코드")
    live.add_argument("--no-mcu", action="store_true",
                      help="ESP32 없이 빨간 팔을 작동하고 카드는 손으로 정리")
    live.add_argument("--layout", type=Path, default=PROJECT / "card-layout.json")
    live.add_argument("--red-arm", action="store_true", help="대기 자세의 빨간 팔로 AI 버튼 누르기")
    live.add_argument("--judge-url", help="SSH 터널로 연결한 4090 Judge URL")
    live.add_argument("--game-id", help="4090 Judge가 점수를 보관할 게임 ID")
    live.add_argument("--scored-ejections", type=int,
                      help="기존 두 카메라 고속 배분 모드에서 득점·실물 배출 N회 후 종료")
    dealers = live.add_mutually_exclusive_group()
    dealers.add_argument("--lima-dealer", action="store_true", help="Mac 직결 두산으로 한 장씩 배분하고 카메라로 검증")
    dealers.add_argument("--ros-dealer", action="store_true", help="4090에서 두산 ROS의 딜러 Open 신호 대기")
    local = subcommands.add_parser(
        "nojudge", help="고속 딜링 · 로컬 합 5로 빨간 팔, B1/B2 신호로 게이트",
        description="M0609 고속 딜링 · 관절별 최대 150/150/180/220/220/220°/s, 집기 전 직선 구간 회전 최대 "
                    "220°/s. 카드 추출 속도 유지. 로컬 합 5일 때 빨간 팔이 누르고, 실제 B1/B2 입력으로 "
                    "게이트가 한 번 열렸다 닫힙니다.")
    local.add_argument("--count", type=int, required=True, help="새 배분의 마지막 번호")
    local.add_argument("--finish-held-b", action="store_true", help="기존 인출 대기점에서 든 카드를 B칸에 먼저 놓고 새 배분 시작")
    local.add_argument("--resume-held", action="store_true", help="현재 든 카드를 --next-card 순번으로 놓고 이어서 배분")
    local.add_argument("--resume-descent", action="store_true", help="공급기 위에서 멈춘 한 장의 남은 수직 하강부터 이어서 배분")
    local.add_argument("--resume-corner", action="store_true", help="기록된 모서리 하강 또는 중앙 복귀 중단점에서 레버 재누름 없이 재개")
    local.add_argument("--close-gate", action="store_true", help="배분 전 게이트를 91도로 닫고 응답 확인")
    local.add_argument("--port", default="/dev/cu.usbserial-0001")
    local.add_argument("--layout", type=Path, default=PROJECT / "card-layout.json")
    local.add_argument("--first", choices=("A","B"), default="B", help="현장 첫 배분 칸")
    local.add_argument("--from-open-a", action="store_true", help="A칸 릴리즈 후 집게가 열린 상태에서 시작")
    local.add_argument("--reach-10mm", action="store_true", help="원래 위치 기준 Y+10mm, ZYZ 중간 각도 -2°로 한 번에 운반")
    local.add_argument("--b-pitch-3deg", action="store_true",
                       help="Y+10mm 유지, 물리 B칸만 베이스 X축 +3°로 릴리즈")
    local.add_argument("--tilt-profile", type=Path, help="상단 영상과 현장 검증된 기울임 집기 자세를 연결한 JSON")
    local.add_argument("--next-card", type=int, default=1, help="이어갈 카드 번호. count는 마지막 번호")
    local.add_argument("--staged", action="store_true", help="레버 대기점에서 이미 나온 한 장으로 시작")
    local.add_argument("--check-only", action="store_true", help="배분 없이 카메라·빨간 팔·포트 확인")
    args = parser.parse_args()
    if args.mode == "nojudge" and (not 1 <= args.next_card <= args.count or
                                   (args.b_pitch_3deg and (not args.reach_10mm or args.finish_held_b)) or
                                   (args.finish_held_b and (args.staged or args.from_open_a or
                                    args.first != "A" or args.next_card != 1 or not args.reach_10mm)) or
                                   (args.resume_corner and args.tilt_profile) or
                                   ((args.resume_held or args.resume_descent or args.resume_corner) and
                                    (sum((args.resume_held,args.resume_descent,args.resume_corner))>1 or args.finish_held_b
                                     or args.staged or args.from_open_a or not args.reach_10mm)) or
                                   (args.from_open_a and (args.staged or args.reach_10mm))):
        parser.error("이어갈 카드 번호와 시작 위치를 확인하세요")
    if args.mode == "play" and args.scored_ejections is not None:
        if (args.scored_ejections < 1 or args.no_mcu or not args.red_arm or
                not args.lima_dealer or not args.judge_url):
            parser.error("배출 제한에는 양수, 실물 MCU, --red-arm, --lima-dealer, --judge-url이 필요해요.")
    if args.mode == "play" and not args.no_mcu and not args.ai_button:
        parser.error("ESP32로 실행하려면 --ai-button {B1,B2}를 지정해 주세요.")
    if args.mode == "play" and args.ros_dealer and not (args.judge_url and args.game_id):
        parser.error("--ros-dealer에는 --judge-url과 갤럭시북과 공유할 --game-id가 필요해요.")
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    try:
        if args.mode == "station-files":
            from station_files import check
            check(args.copy_from)
            return 0
        if args.mode == "nojudge":
            from nojudge import play as local_play
            local_play(args)
            return 0
        if args.mode == "console":
            from halli_console import serve
            return serve(args.resume_round)
        if args.mode == "verify-deal":
            return replay_deal(args)
        if args.mode == "demo":
            demo()
        else:
            play(args)
    except (KeyboardInterrupt, EOFError):
        print("\n게임을 종료했어요.")
        return 130
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"오류 · {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
