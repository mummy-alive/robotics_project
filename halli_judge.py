"""Authoritative Halli Galli scoring and gate sequencing on the GPU server."""

import argparse
import base64
from collections import Counter
from contextlib import closing
from hashlib import sha256
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import sqlite3
from threading import Lock
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


ROOT = Path(__file__).resolve().parent
from halligalli.game import Card, Deck, GameConfig, is_five

PLAYERS = ("ai", "human")
SHAPES = ("circle", "square", "triangle", "bar")
DEFAULT_MODEL_URL = "http://127.0.0.1:8009/v1/systemone"
GAME_ID = re.compile(r"[A-Za-z0-9_-]{1,64}\Z")
SHAPE_CHOICES = {
    "circle": "Repeated round disks or dots.",
    "square": "Repeated square or four-sided blocks.",
    "triangle": "Repeated three-sided triangles.",
    "bar": "Repeated long, thin bars or narrow ovals.",
    "unknown": "The printed symbols are obscured or unreadable.",
}
COUNT_CHOICES = {**{str(n): f"Exactly {n} printed symbols." for n in range(1, 6)},
                 "unknown": "The number of printed symbols cannot be read."}
REGION_QUESTIONS = {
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
QUESTIONS = {
    "verdict": {
        "type": "choice",
        "instructions": (
            "Decide the scoring outcome for the recorded first physical button press. "
            "Sum the top cards' symbol counts separately by shape. An empty position "
            "adds nothing. A correct press requires at least one shape total of exactly five. "
            "Buried cards count for points only; they do not affect the shape totals."
        ),
        "criteria": {
            "award": "The evidence is complete and a shape total is exactly five.",
            "penalty": "The evidence is complete and no shape total is exactly five.",
            "review": "Some card evidence or the first physical button is unclear.",
        },
    },
}


class JudgeError(ValueError):
    def __init__(self, message, status=HTTPStatus.BAD_REQUEST):
        super().__init__(message)
        self.status = status


def read_choice(answer, options):
    choice = answer["choice"]
    confidence = float(answer["probabilities"][choice])
    if choice not in options or not math.isfinite(confidence) or not 0 <= confidence <= 1:
        raise ValueError("The model returned an invalid choice.")
    return choice, confidence


class SystemOneJudge:
    def __init__(self, url, timeout=12.0):
        self.url = url
        self.timeout = timeout

    def request(self, payload):
        request = Request(self.url, data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=self.timeout) as response:
            return json.load(response)

    def answers(self, state, questions, media=()):
        payload = {"state": state, "questions": questions}
        if media:
            payload["media"] = media
        return self.request(payload)["answers"]

    def card_answers(self, images, regions):
        requests, sides = [], []
        for side, image, evidence in zip(("A", "B"), images, regions):
            if image is None:
                continue
            sides.append(side)
            requests.append({
                "state": {
                    "task": "Recognize the type and total number of printed symbols on this single face-up game card.",
                    "card": "<image:1>",
                    "vision_evidence": evidence,
                },
                "questions": REGION_QUESTIONS,
                "media": [{"type": "image", "data": image}],
            })
        replies = self.request({"requests": requests})["results"]
        if len(replies) != len(sides):
            raise ValueError("The model returned the wrong number of card readings.")
        return {f"{side}_{name}": reply["answers"][name]
                for side, reply in zip(sides, replies) for name in REGION_QUESTIONS}

    def crop_answers(self, images):
        state = {"task": "Read each face-up Halli Galli card. Ignore the ramp and shadows."}
        questions, media = {}, []
        for side, image in zip(("A", "B"), images):
            if image is None:
                continue
            media.append({"type": "image", "data": image})
            state[f"card_{side}"] = f"<image:{len(media)}>"
            questions[f"{side}_shape"] = {"type": "choice", "criteria": SHAPE_CHOICES,
                                          "instructions": f"Which shape repeats on card {side}?"}
            questions[f"{side}_count"] = {"type": "choice", "criteria": COUNT_CHOICES,
                                          "instructions": f"Count the separate printed symbols on card {side}."}
        return self.answers(state, questions, media)

    def __call__(self, slots, first_button, images, regions=None):
        if all(image is None for image in images):
            state = json.dumps({"top_slots": slots, "first_physical_button": first_button})
            answers = self.answers(state, QUESTIONS)
            choice, confidence = read_choice(answers["verdict"], QUESTIONS["verdict"]["criteria"])
            return choice, confidence, [None, None]

        answers = self.crop_answers(images) if regions is None else self.card_answers(images, regions)
        observed = [None, None]
        decks = [Deck(), Deck()]
        confidence = 1.
        agreed = True
        for i, (side, slot) in enumerate(zip(("A", "B"), slots)):
            if slot is None:
                continue
            shape, p_shape = read_choice(answers[f"{side}_shape"], SHAPE_CHOICES)
            count, p_count = read_choice(answers[f"{side}_count"], COUNT_CHOICES)
            count = None if count == "unknown" else int(count)
            observed[i] = {"shape": shape, "count": count}
            confidence = min(confidence, p_shape, p_count)
            if (shape, count) != (slot["shape"], slot["count"]):
                agreed = False
            if shape in SHAPES and count is not None:
                decks[i].push(Card(count, shape))
        if not agreed:
            return "review", confidence, observed
        return ("award" if is_five(decks) else "penalty"), confidence, observed


def read_claim(data):
    game = data.get("game_id")
    seq = data.get("claim_seq")
    slots = data.get("slots")
    images = data.get("slot_images")
    regions = data.get("slot_regions")
    player = data.get("first_button")
    arm_in_flight = data.get("arm_in_flight")
    expects = data.get("expected")
    if not isinstance(game, str) or not GAME_ID.fullmatch(game):
        raise JudgeError("Invalid game_id.")
    if type(seq) is not int or seq < 1:
        raise JudgeError("claim_seq must be a positive integer from the station.")
    if player not in PLAYERS or type(arm_in_flight) is not bool or expects not in ("award", "penalty"):
        raise JudgeError("Provide the first physical button, the red-arm motion state and the expected outcome.")
    if not isinstance(slots, list) or len(slots) != 2 or not isinstance(images, list) or len(images) != 2:
        raise JudgeError("Provide two observed ramp slots.")
    if regions is not None and (not isinstance(regions, list) or len(regions) != 2):
        raise JudgeError("Provide region evidence for both ramp slots.")
    for index, (slot, image) in enumerate(zip(slots, images)):
        region = None if regions is None else regions[index]
        if slot is None:
            if image is not None or region is not None:
                raise JudgeError("A confirmed empty slot does not have card evidence.")
            continue
        if not isinstance(slot, dict):
            raise JudgeError("Each slot must be a card, an unknown observation or a confirmed empty slot.")
        if slot == {"shape": "unknown"}:
            continue
        if (set(slot) != {"shape", "count", "pile"} or slot["shape"] not in SHAPES
                or type(slot["count"]) is not int or not 1 <= slot["count"] <= 5
                or type(slot["pile"]) is not int or slot["pile"] < 1):
            raise JudgeError("A face-up card needs a shape, symbol count and observed pile size.")
        if not isinstance(image, str) or not image.startswith(("data:image/jpeg;base64,", "data:image/png;base64,")):
            raise JudgeError("Each face-up card needs its cropped JPEG or PNG.")
        try:
            pixels = base64.b64decode(image.split(",", 1)[1], validate=True)
        except ValueError as exc:
            raise JudgeError("Invalid card image encoding.") from exc
        if not pixels.startswith((b"\xff\xd8", b"\x89PNG\r\n\x1a\n")):
            raise JudgeError("Invalid card image signature.")
        if regions is not None and not isinstance(region, dict):
            raise JudgeError("A face-up card needs its measured symbol regions.")
    return game, seq, slots, player, arm_in_flight, images, regions, expects


def initial_state():
    return {"scores": {name: 0 for name in PLAYERS}, "last_claim": 0,
            "review": None, "gate": None, "last_gate": None, "dealer": None}


class Judge:
    def __init__(self, database, model, min_confidence):
        self.database = database
        self.model = model
        self.min_confidence = min_confidence
        self.lock = Lock()
        with closing(self.connection()) as db, db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS games (id TEXT PRIMARY KEY, state TEXT NOT NULL);
                CREATE TABLE IF NOT EXISTS claims (
                    game TEXT NOT NULL, sequence INTEGER NOT NULL, evidence TEXT NOT NULL,
                    verdict TEXT NOT NULL, PRIMARY KEY (game, sequence)
                );
            """)

    def connection(self):
        return sqlite3.connect(self.database, timeout=8)

    def load(self, db, game):
        row = db.execute("SELECT state FROM games WHERE id = ?", (game,)).fetchone()
        state = json.loads(row[0]) if row else initial_state()
        state.setdefault("dealer", None)
        return state

    def save(self, db, game, state):
        db.execute("INSERT INTO games VALUES (?, ?) ON CONFLICT(id) DO UPDATE SET state=excluded.state",
                   (game, json.dumps(state)))

    def status(self, game):
        with self.lock, closing(self.connection()) as db:
            return self.load(db, game)

    def adjudicate(self, data):
        game, seq, slots, player, arm_in_flight, images, regions, expects = read_claim(data)
        evidence_fields = [slots, player, arm_in_flight, images, expects]
        if regions is not None:
            evidence_fields.append(regions)
        evidence = sha256(json.dumps(evidence_fields, sort_keys=True).encode()).hexdigest()
        with self.lock, closing(self.connection()) as db, db:
            state = self.load(db, game)
            saved = db.execute("SELECT evidence, verdict FROM claims WHERE game = ? AND sequence = ?",
                               (game, seq)).fetchone()
            if saved:
                if saved[0] != evidence:
                    raise JudgeError("A scored claim cannot be changed.", HTTPStatus.CONFLICT)
                return {"result": json.loads(saved[1]), "game": state, "replayed": True}
            if seq <= state["last_claim"] or state["gate"] is not None:
                raise JudgeError("Finish the current gate cycle and use a fresh claim sequence.", HTTPStatus.CONFLICT)
            review = state["review"]
            if review is not None and review != {"claim_seq": seq, "first_button": player}:
                raise JudgeError("Resolve the pending first-button claim before another claim.", HTTPStatus.CONFLICT)
            state["review"] = {"claim_seq": seq, "first_button": player}

            if any(slot == {"shape": "unknown"} for slot in slots):
                self.save(db, game, state)
                return {"result": {"verdict": "review", "reason": "unknown_card"}, "game": state}

            decks, totals = [Deck(), Deck()], Counter()
            for deck, slot in zip(decks, slots):
                if slot is not None:
                    deck.push(Card(slot["count"], slot["shape"]))
                    totals[slot["shape"]] += slot["count"]
            expected = "award" if is_five(decks) else "penalty"
            if expected != expects:
                self.save(db, game, state)
                return {"result": {"verdict": "review", "reason": "ambiguous_card_state",
                                   "shape_totals": dict(totals)}, "game": state}
            try:
                choice, confidence, observed = self.model(slots, player, images, regions)
            except (OSError, URLError, KeyError, TypeError, ValueError):
                self.save(db, game, state)
                return {"result": {"verdict": "review", "reason": "model_unavailable"}, "game": state}
            if choice != expected or confidence < self.min_confidence:
                self.save(db, game, state)
                return {"result": {"verdict": "review", "reason": "judge_uncertain",
                                   "model_verdict": choice, "confidence": confidence,
                                   "judge_cards": observed,
                                   "shape_totals": dict(totals)}, "game": state}

            points = (sum(slot["pile"] for slot in slots if slot is not None)
                      if expected == "award" else -GameConfig().wrong_penalty)
            state["scores"][player] += points
            state["last_claim"] = seq
            state["review"] = None
            if expected == "award":
                state["gate"] = {"claim_seq": seq, "status": "waiting_for_arm" if arm_in_flight else "ready"}
            result = {"verdict": expected, "player": player, "points": points,
                      "confidence": confidence, "shape_totals": dict(totals), "judge_cards": observed}
            db.execute("INSERT INTO claims VALUES (?, ?, ?, ?)", (game, seq, evidence, json.dumps(result)))
            self.save(db, game, state)
            return {"result": result, "game": state, "replayed": False}

    def gate_event(self, game, seq, event):
        if type(seq) is not int or seq < 1:
            raise JudgeError("A gate event needs its scoring claim_seq.")
        with self.lock, closing(self.connection()) as db, db:
            state = self.load(db, game)
            gate = state["gate"]
            if state["last_gate"] == seq and (gate is None or gate["claim_seq"] != seq):
                return {"execute": False, "game": state}
            if gate is None or gate["claim_seq"] != seq:
                raise JudgeError("This claim has no pending gate cycle.", HTTPStatus.CONFLICT)
            execute = False
            if event == "arm-returned" and gate["status"] == "waiting_for_arm":
                gate["status"] = "ready"
            elif event == "gate-claim" and gate["status"] == "ready":
                gate["status"] = "sent"
                execute = True
            elif event == "gate-done":
                if gate["status"] != "sent":
                    raise JudgeError("The station has not claimed this gate command.", HTTPStatus.CONFLICT)
                state["gate"] = None
                state["last_gate"] = seq
            self.save(db, game, state)
            return {"execute": execute, "game": state}

    def dealer_event(self, game, seq, slot, event):
        if type(seq) is not int or seq < 1 or slot not in ("A", "B"):
            raise JudgeError("Provide the positive deal_seq and ramp slot A or B.")
        with self.lock, closing(self.connection()) as db, db:
            state = self.load(db, game)
            current = state["dealer"]
            matches = current is not None and (current["deal_seq"], current["slot"]) == (seq, slot)
            if event == "Open":
                if not matches:
                    raise JudgeError("Open does not match the current deal and slot.", HTTPStatus.CONFLICT)
                current["status"] = "open"
            elif not matches:
                next_seq = 1 if current is None else current["deal_seq"] + 1
                if (seq != next_seq or state["gate"] or state["review"]
                        or (current is not None and current["status"] != "open")):
                    raise JudgeError("Finish the current deal and gate cycle first.", HTTPStatus.CONFLICT)
                state["dealer"] = {"deal_seq": seq, "slot": slot, "status": "ready"}
            self.save(db, game, state)
            return state["dealer"]


def make_server(address, judge):
    class Handler(BaseHTTPRequestHandler):
        def respond(self, status, payload):
            body = json.dumps(payload, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            game = path.removeprefix("/v1/games/")
            if path.startswith("/v1/games/") and GAME_ID.fullmatch(game):
                self.respond(HTTPStatus.OK, judge.status(game))
            else:
                self.respond(HTTPStatus.NOT_FOUND, {"error": "Unknown endpoint."})

        def do_POST(self):
            path = urlsplit(self.path).path
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 524288:
                    raise JudgeError("Invalid JSON body length.")
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise JudgeError("Provide a JSON object.")
                game = data.get("game_id")
                if not isinstance(game, str) or not GAME_ID.fullmatch(game):
                    raise JudgeError("Invalid game_id.")
                if path == "/v1/claims":
                    result = judge.adjudicate(data)
                elif path in {"/v1/arm-returned", "/v1/gate-claim", "/v1/gate-done"}:
                    result = judge.gate_event(game, data.get("claim_seq"), path.rsplit("/", 1)[1])
                elif path == "/v1/dealer-ready":
                    result = judge.dealer_event(game, data.get("deal_seq"), data.get("slot"), "ready")
                elif path == "/v1/dealer-open":
                    if data.get("event") != "Open":
                        raise JudgeError("Expected the dealer event Open.")
                    result = judge.dealer_event(game, data.get("deal_seq"), data.get("slot"), "Open")
                else:
                    raise JudgeError("Unknown endpoint.", HTTPStatus.NOT_FOUND)
            except JudgeError as exc:
                self.respond(exc.status, {"error": str(exc)})
            except (UnicodeError, ValueError):
                self.respond(HTTPStatus.BAD_REQUEST, {"error": "Invalid JSON body."})
            else:
                self.respond(HTTPStatus.OK, result)

    return ThreadingHTTPServer(address, Handler)


def main():
    parser = argparse.ArgumentParser(description="Run the Halli Galli scoring and gate Judge.")
    parser.add_argument("--port", type=int, default=8011)
    parser.add_argument("--model-url", default=DEFAULT_MODEL_URL)
    parser.add_argument("--database", type=Path, default=ROOT / "halli-judge.sqlite3")
    parser.add_argument("--min-confidence", type=float, default=.60)
    args = parser.parse_args()
    if not 0 <= args.min_confidence <= 1:
        parser.error("--min-confidence must be between 0 and 1")
    judge = Judge(args.database, SystemOneJudge(args.model_url), args.min_confidence)
    with make_server(("127.0.0.1", args.port), judge) as server:
        print(f"Halli Galli Judge ready at http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
