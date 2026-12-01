"""하드웨어 없이 게임을 돌리기 위한 mock 구현."""

from __future__ import annotations

import queue
import random
import threading
import time
from typing import Callable, Iterable, List, Optional

from .game import FRUIT_TYPES, HALT_TYPE, Card, State
from .interfaces import Classifier, Dealer, Mcu


class MockDealer(Dealer):
    """정해진 순서의 카드를 한 장씩 놓는 딜러."""

    def __init__(
        self,
        cards: Iterable[Card],
        deal_time: float = 0.0,
        on_deal: Optional[Callable[[int], None]] = None,
    ) -> None:
        """on_deal: 딜 동작 도중에 (몇 번째 딜인지, 0부터)로 불리는 테스트용 훅."""
        self._cards: List[Card] = list(cards)
        self._deal_time = deal_time
        self._on_deal = on_deal
        self.deal_count = 0
        self.last_card: Optional[Card] = None

    def deal_card(self, deck_index: int) -> None:
        if not self._cards:
            raise RuntimeError("MockDealer: 카드가 떨어졌습니다 (정지 카드가 없음)")
        if self._on_deal is not None:
            self._on_deal(self.deal_count)
        time.sleep(self._deal_time)  # 로봇팔 동작 시간 흉내
        self.last_card = self._cards.pop(0)
        self.deal_count += 1


class MockClassifier(Classifier):
    """MockDealer가 방금 놓은 카드를 그대로 알려주는 판별기."""

    def __init__(
        self,
        dealer: MockDealer,
        classify_time: float = 0.0,
        on_classify: Optional[Callable[[Card], None]] = None,
    ) -> None:
        """on_classify: 판별 도중에 (판별 중인 카드)로 불리는 테스트용 훅."""
        self._dealer = dealer
        self._classify_time = classify_time
        self._on_classify = on_classify

    def classify_card(self, deck_index: int) -> Card:
        card = self._dealer.last_card
        assert card is not None, "deal_card()보다 먼저 호출됨"
        if self._on_classify is not None:
            self._on_classify(card)
        time.sleep(self._classify_time)  # 모델 추론 시간 흉내
        return card


class MockMcu(Mcu):
    """시리얼 대신 큐로 동작하는 MCU. press()로 버튼 입력을 흉내 낸다."""

    def __init__(self, done_delay: float = 0.0, auto_done: bool = True) -> None:
        """DUMP를 받으면 done_delay초 뒤 DONE을 보낸다 (auto_done=False면 안 보냄)."""
        self._rx: "queue.Queue[Optional[str]]" = queue.Queue()
        self._done_delay = done_delay
        self._auto_done = auto_done
        self.sent: List[str] = []

    def press(self, player: int) -> None:
        self.inject(f"B{player}")

    def inject(self, line: str) -> None:
        """MCU가 PC로 보낸 줄을 흉내 낸다."""
        self._rx.put(line)

    def read_line(self) -> Optional[str]:
        return self._rx.get()

    def send(self, line: str) -> None:
        self.sent.append(line)
        if line == "DUMP" and self._auto_done:
            if self._done_delay > 0:
                timer = threading.Timer(self._done_delay, self.inject, args=("DONE",))
                timer.daemon = True
                timer.start()
            else:
                self.inject("DONE")

    def close(self) -> None:
        self._rx.put(None)


class MockPlayers:
    """데모용 가짜 플레이어. GameController의 on_transition에 연결해서 쓴다.

    합이 5가 되면(WAIT 진입) 각자 반응 시간 뒤에 버튼을 누르고,
    가끔은 딜 도중에 잘못 누른다.
    """

    def __init__(
        self,
        mcu: MockMcu,
        rng: Optional[random.Random] = None,
        react_prob: float = 0.9,
        mistake_prob: float = 0.1,
        reaction_range: tuple = (0.2, 1.2),
    ) -> None:
        self._mcu = mcu
        self._rng = rng or random.Random()
        self._react_prob = react_prob
        self._mistake_prob = mistake_prob
        self._reaction_range = reaction_range

    def on_transition(self, old: State, new: State) -> None:
        if new is State.WAIT:
            for player in (1, 2):
                if self._rng.random() < self._react_prob:
                    self._press_later(player, self._rng.uniform(*self._reaction_range))
        elif new is State.DEAL and self._rng.random() < self._mistake_prob:
            self._press_later(self._rng.choice((1, 2)), 0.05)

    def _press_later(self, player: int, delay: float) -> None:
        timer = threading.Timer(delay, self._mcu.press, args=(player,))
        timer.daemon = True
        timer.start()


def make_random_cards(rng: random.Random, count: int) -> List[Card]:
    """과일 카드 count장 뒤에 정지 카드 한 장이 오는 카드 순서를 만든다."""
    cards = [Card(rng.randint(1, 5), rng.choice(FRUIT_TYPES)) for _ in range(count)]
    cards.append(Card(0, HALT_TYPE))
    return cards
