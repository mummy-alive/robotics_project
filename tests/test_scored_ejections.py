"""Offline integration with a temporary score database and simulated device messages."""
import base64
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from station_replay import station_replay
from unittest.mock import Mock, patch

import cv2
import numpy as np

from halli_game import Card, MockMcu, PROJECT, ServerJudgedGame, State
from halli_judge import Judge, initial_state
from scored_ejections import CALIBRATION, EMPTY, Ejections, GateButtons


class TestJudge:
    __test__ = False
    game_id = "offline"

    def __init__(self, path):
        self.judge = Judge(path, lambda *a: ("award", .95, []), .60)

    def call(self, path, body):
        if path == "claims":
            return self.judge.adjudicate(dict(body, game_id=self.game_id))
        return self.judge.gate_event(self.game_id, body["claim_seq"], path)


class Table:
    count = 0
    pair = (("bar", 4), ("bar", 1))

    def deal_card(self, i):
        assert i == self.count % 2
        self.count += 1
        if self.count > 10:
            raise AssertionError("unexpected sixth round")

    def classify_card(self, i):
        self.verified_cards = self.pair if i else (self.pair[0], EMPTY[1])
        return Card(self.pair[i][1], "bar")

    def card_evidence(self, i):
        path = PROJECT / "examples/cards" / ("innomaker-4-1-" + "ab"[i] + ".png")
        return "data:image/png;base64," + base64.b64encode(path.read_bytes()).decode(), {}


class Board(MockMcu):
    def send(self, line):
        super().send(line)
        if line == "SERVO 91":
            self.inject("ANGLE 91")


class EjectionTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.camera = Mock(folder=Path(tmp.name), top=[(0, None)])
        self.camera.evidence.camera.slots.return_value = EMPTY
        self.board = Board()
        self.buttons = GateButtons(self.board, "B1")
        # Scoring tests stub the vision stage. Only the replay test uses actual gate images.
        blank = np.zeros((412, 295, 3), dtype=np.uint8)
        with patch("scored_ejections.cv.imread", return_value=blank):
            self.check = Ejections(5, self.camera, self.buttons)
        self.table = Table()
        self.judge = TestJudge(self.camera.folder / "scores.sqlite")
        self.game = ServerJudgedGame(self.table, self.buttons, lambda: self.board.press(1),
                                     self.judge, initial_state(), ejections=self.check)

    def simulate(self, blocked=None):
        def check_frames(position, cards, seconds, name):
            if name == blocked:
                raise RuntimeError("unverified " + name)
        with patch.object(self.check, "stable", side_effect=check_frames), \
                patch("scored_ejections.monotonic", side_effect=range(0, 100, 3)), \
                redirect_stdout(StringIO()):
            return self.game.run()

    def test_five_ejections_stop_before_deal_eleven(self):
        self.assertEqual(self.simulate(), {1: 10, 2: 0})
        self.assertEqual(self.game.state, State.END)
        self.assertEqual(self.table.count, 10)
        self.assertEqual(self.board.sent.count("DUMP"), 5)
        self.assertEqual(self.board.sent.count("SERVO 91"), 1)  # initial positioning only
        self.assertEqual(self.check.done, [1, 2, 3, 4, 5])
        state = self.judge.judge.status(self.judge.game_id)
        self.assertEqual(state["last_gate"], 5)
        self.assertIsNone(state["gate"])
        with self.assertRaises(RuntimeError):
            self.check.confirm(state)

    def test_done_and_uncleared_tray_do_not_count(self):
        with self.assertRaisesRegex(RuntimeError, "unverified cleared"):
            self.simulate("cleared")
        self.assertEqual(self.table.count, 2)
        self.assertEqual(self.check.done, [])
        state = self.judge.judge.status(self.judge.game_id)
        self.assertEqual(state["gate"]["status"], "sent")
        self.assertIsNone(state["last_gate"])

    def test_no_opening_evidence_does_not_count(self):
        with self.assertRaisesRegex(RuntimeError, "unverified open"):
            self.simulate("open")
        self.assertEqual(self.check.done, [])
        self.assertEqual(self.board.sent.count("DUMP"), 1)

    def test_missing_done_blocks_next_card(self):
        self.board._auto_done = False
        self.game._cfg.dump_timeout = .05
        with self.assertRaisesRegex(RuntimeError, "DONE"):
            self.simulate()
        self.assertEqual(self.table.count, 2)
        self.assertEqual(self.check.done, [])

    def test_unverified_loaded_cards_block_dump(self):
        with self.assertRaisesRegex(RuntimeError, "unverified loaded"):
            self.simulate("loaded")
        self.assertNotIn("DUMP", self.board.sent)

    def test_mismatched_acknowledgement(self):
        self.check.pending = 2
        self.check.observed = True
        with self.assertRaises(RuntimeError):
            self.check.confirm(dict(initial_state(), last_gate=1))
        self.assertFalse(self.check.done)

    @station_replay
    def test_calibration_frames(self):
        self.check = Ejections(5, self.camera, self.buttons)
        for name, expected in [("02-05-held.png", "open"), ("step-05-91-held.png", "closed"),
                               ("start.png", "unknown"), ("step-01-84-held.png", "unknown"),
                               ("step-02-86-held.png", "unknown"), ("step-03-88-held.png", "unknown"),
                               ("step-04-90-held.png", "unknown")]:
            self.assertEqual(self.check.position(cv2.imread(str(CALIBRATION / name))), expected, name)
