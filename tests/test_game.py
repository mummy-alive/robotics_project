"""게임 로직 테스트. 프로젝트 루트에서: python -m unittest discover -s tests -v"""

from __future__ import annotations

import os
import random
import sys
import threading
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from halligalli import Card, Deck, GameConfig, GameController, State, is_five
from halligalli.mocks import (MockClassifier, MockDealer, MockMcu, MockPlayers,
                              make_random_cards)

HALT = Card(0, "H")
S = State


class Harness:
    """mock으로 게임 한 판을 돌리고 상태 이력을 기록한다."""

    def __init__(self, cards, *, wait_timeout=2.0, grace_period=2.0,
                 on_deal=None, on_classify=None, on_transition=None, mcu=None):
        self.mcu = mcu or MockMcu()
        self.dealer = MockDealer(cards, on_deal=on_deal)
        self.classifier = MockClassifier(self.dealer, on_classify=on_classify)
        self.history = []
        self._user_on_transition = on_transition
        self.game = GameController(
            self.dealer, self.classifier, self.mcu,
            GameConfig(wait_timeout=wait_timeout, grace_period=grace_period),
            start_signal=lambda: None,
            on_transition=self._on_transition,
        )

    def _on_transition(self, old, new):
        self.history.append(new)
        if self._user_on_transition is not None:
            self._user_on_transition(old, new)

    def run(self, timeout=10.0):
        """게임이 멈춰도 테스트가 매달리지 않게 별도 스레드에서 돌린다."""
        result = {}

        def target():
            try:
                result["scores"] = self.game.run()
            except BaseException as exc:  # noqa: BLE001
                result["error"] = exc

        thread = threading.Thread(target=target, daemon=True)
        thread.start()
        thread.join(timeout)
        if thread.is_alive():
            raise AssertionError(f"게임이 {timeout}초 안에 끝나지 않음: {self.history}")
        if "error" in result:
            raise result["error"]
        return result["scores"]


def deck_of(*cards):
    deck = Deck()
    for card in cards:
        deck.push(card)
    return deck


class IsFiveTest(unittest.TestCase):
    def test_same_type_sum_five(self):
        self.assertTrue(is_five([deck_of(Card(2, "R")), deck_of(Card(3, "R"))]))

    def test_different_types_do_not_add(self):
        self.assertFalse(is_five([deck_of(Card(2, "R")), deck_of(Card(3, "G"))]))

    def test_same_type_not_five(self):
        self.assertFalse(is_five([deck_of(Card(3, "R")), deck_of(Card(3, "R"))]))
        self.assertFalse(is_five([deck_of(Card(5, "R")), deck_of(Card(1, "R"))]))

    def test_single_five(self):
        self.assertTrue(is_five([deck_of(Card(5, "B")), deck_of()]))
        self.assertTrue(is_five([deck_of(Card(5, "B")), deck_of(Card(2, "G"))]))

    def test_only_top_cards_count(self):
        self.assertFalse(is_five([deck_of(Card(2, "R"), Card(1, "G")), deck_of(Card(3, "R"))]))

    def test_empty(self):
        self.assertFalse(is_five([deck_of(), deck_of()]))


class GameScenarioTest(unittest.TestCase):
    def test_correct_buzzer(self):
        """합이 5일 때 부저 -> 테이블 카드 수만큼 득점 후 덤프."""
        def on_transition(old, new):
            if new is S.WAIT:
                h.mcu.press(1)

        h = Harness([Card(1, "G"), Card(2, "R"), Card(3, "R"), HALT],
                    on_transition=on_transition)
        scores = h.run()
        self.assertEqual(scores, {1: 3, 2: 0})
        self.assertEqual(h.mcu.sent, ["DUMP"])
        self.assertEqual(h.history, [
            S.DEAL, S.CHECK, S.DEAL, S.CHECK, S.DEAL, S.CHECK,
            S.WAIT, S.DUMP, S.DEAL, S.CHECK, S.END])
        # 덤프로 덱이 비워졌고, 정지 카드는 덱에 올라가지 않는다.
        self.assertEqual(h.game.deck_counts, [0, 0])

    def test_timeout(self):
        """합이 5인데 아무도 안 누름 -> 득점 없이 덤프하고 계속 진행."""
        h = Harness([Card(2, "R"), Card(3, "R"), HALT], wait_timeout=0.2)
        scores = h.run()
        self.assertEqual(scores, {1: 0, 2: 0})
        self.assertEqual(h.mcu.sent, ["DUMP"])
        self.assertEqual(h.history, [
            S.DEAL, S.CHECK, S.DEAL, S.CHECK, S.WAIT, S.DUMP, S.DEAL, S.CHECK, S.END])

    def test_wrong_buzzer_during_deal(self):
        """DEAL 중 부저 -> 1점 감점, 진행은 끊기지 않음."""
        seen = []

        def on_deal(index):
            if index == 0:
                seen.append(h.game.state)
                h.game.on_buzzer(2)

        h = Harness([Card(1, "R"), Card(1, "G"), HALT], on_deal=on_deal)
        scores = h.run()
        self.assertEqual(seen, [S.DEAL])
        self.assertEqual(scores, {1: 0, 2: -1})
        self.assertEqual(h.mcu.sent, [])
        self.assertEqual(h.history, [
            S.DEAL, S.CHECK, S.DEAL, S.CHECK, S.DEAL, S.CHECK, S.END])

    def test_wrong_buzzer_during_dump(self):
        """정답 없이(타임아웃) DUMP 중 부저 -> 1점 감점."""
        def on_transition(old, new):
            if new is S.DUMP:
                h.game.on_buzzer(1)

        h = Harness([Card(5, "R"), HALT], wait_timeout=0.1, on_transition=on_transition)
        self.assertEqual(h.run(), {1: -1, 2: 0})

    def test_buzzer_during_check_sum_five(self):
        """CHECK 중 부저, 판별 결과 합 5 -> 정답. WAIT를 거치지 않고 DUMP."""
        def on_classify(card):
            if card == Card(3, "R"):
                h.game.on_buzzer(2)

        h = Harness([Card(2, "R"), Card(3, "R"), HALT], on_classify=on_classify)
        scores = h.run()
        self.assertEqual(scores, {1: 0, 2: 2})
        self.assertNotIn(S.WAIT, h.history)
        self.assertEqual(h.mcu.sent, ["DUMP"])

    def test_buzzer_during_check_not_five(self):
        """CHECK 중 부저, 판별 결과 합이 5가 아님 -> 감점."""
        def on_classify(card):
            if card == Card(2, "R"):
                h.game.on_buzzer(1)

        h = Harness([Card(2, "R"), Card(2, "G"), HALT], on_classify=on_classify)
        scores = h.run()
        self.assertEqual(scores, {1: -1, 2: 0})
        self.assertEqual(h.mcu.sent, [])

    def test_multiple_buzzers_during_check(self):
        """CHECK 중 부저 여러 개 -> 가장 먼저 온 것만 정답, 나머지는 감점 없음."""
        def on_classify(card):
            if card == Card(5, "B"):
                h.game.on_buzzer(2)
                h.game.on_buzzer(1)

        h = Harness([Card(5, "B"), HALT], on_classify=on_classify)
        self.assertEqual(h.run(), {1: 0, 2: 1})

    def test_late_buzzer_after_correct_is_ignored(self):
        """정답 직후 2초 이내의 부저 -> 득점도 감점도 없음."""
        def on_transition(old, new):
            if new is S.WAIT:
                h.mcu.press(1)
                h.mcu.press(2)  # 간발의 차로 늦음

        h = Harness([Card(2, "R"), Card(3, "R"), HALT], on_transition=on_transition)
        self.assertEqual(h.run(), {1: 2, 2: 0})

    def test_buzzer_after_grace_period_is_penalized(self):
        """무시 구간이 지난 뒤 DUMP 중 부저 -> 감점."""
        def on_transition(old, new):
            if new is S.WAIT:
                h.mcu.press(1)
            elif new is S.DUMP:
                timer = threading.Timer(0.25, h.mcu.press, args=(2,))
                timer.daemon = True
                timer.start()

        h = Harness([Card(2, "R"), Card(3, "R"), HALT], grace_period=0.05,
                    on_transition=on_transition, mcu=MockMcu(done_delay=0.6))
        self.assertEqual(h.run(), {1: 2, 2: -1})

    def test_halt_card_ends_game(self):
        """정지 카드 -> 덤프 없이 종료. INIT/END의 부저는 무시."""
        h = Harness([HALT])
        h.game.on_buzzer(1)  # INIT
        scores = h.run()
        h.game.on_buzzer(2)  # END
        self.assertEqual(scores, {1: 0, 2: 0})
        self.assertEqual(h.game.scores, {1: 0, 2: 0})
        self.assertEqual(h.game.state, S.END)
        self.assertEqual(h.history, [S.DEAL, S.CHECK, S.END])
        self.assertEqual(h.mcu.sent, [])
        self.assertEqual(h.game.deck_counts, [0, 0])

    def test_buzzer_on_halt_card_is_not_penalized(self):
        """정지 카드 판별 중 부저 -> 감점 없이 그대로 종료."""
        h = Harness([HALT], on_classify=lambda card: h.game.on_buzzer(1))
        self.assertEqual(h.run(), {1: 0, 2: 0})

    def test_decks_alternate(self):
        h = Harness([Card(1, "R"), Card(1, "G"), Card(1, "B"), HALT])
        h.run()
        self.assertEqual(h.game.deck_counts, [2, 1])
        self.assertEqual(h.game.top_cards, [Card(1, "B"), Card(1, "G")])

    def test_unknown_mcu_line_is_ignored(self):
        def on_transition(old, new):
            if new is S.WAIT:
                h.mcu.inject("garbage")
                h.mcu.inject("DONE")  # 엉뚱한 시점의 DONE
                h.mcu.press(2)

        h = Harness([Card(5, "G"), HALT], on_transition=on_transition)
        self.assertEqual(h.run(), {1: 0, 2: 1})


class FullMockGameTest(unittest.TestCase):
    def test_random_game_runs_to_end(self):
        """mock만으로 한 판을 끝까지 돌린다."""
        for seed in range(3):
            rng = random.Random(seed)
            mcu = MockMcu(done_delay=0.02)
            dealer = MockDealer(make_random_cards(rng, 30), deal_time=0.01)
            classifier = MockClassifier(dealer, classify_time=0.005)
            players = MockPlayers(mcu, rng, reaction_range=(0.01, 0.05))
            game = GameController(
                dealer, classifier, mcu,
                GameConfig(wait_timeout=0.1, grace_period=0.03),
                start_signal=lambda: None,
                on_transition=players.on_transition,
            )
            scores = game.run()
            self.assertEqual(game.state, S.END)
            self.assertEqual(set(scores), {1, 2})
            self.assertEqual(dealer.deal_count, 31)


if __name__ == "__main__":
    unittest.main()
