"""할리갈리 메인 게임 로직: 데이터, 합 판정, 상태 기계, 부저 처리.

스레드 구성
- 메인 스레드: run()의 상태 기계. deal_card() / classify_card()가 블로킹한다.
- 수신 스레드: MCU에서 줄을 읽어 부저는 on_buzzer()로, DONE은 이벤트 큐로 넘긴다.

공유 값(상태, 점수, 덱, 보류 부저, 무시 구간)은 모두 self._lock으로 보호한다.
"""

from __future__ import annotations

import enum
import logging
import queue
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence

from .interfaces import Classifier, Dealer, Mcu

log = logging.getLogger("halligalli")

FRUIT_TYPES = ("R", "G", "B")
HALT_TYPE = "H"
PLAYERS = (1, 2)


# ---------------------------------------------------------------- 구조체

@dataclass(frozen=True)
class Card:
    num: int
    type: str  # "R", "G", "B" 또는 "H"(정지 카드)

    @property
    def is_halt(self) -> bool:
        return self.type == HALT_TYPE

    def __str__(self) -> str:
        return "H" if self.is_halt else f"{self.type}{self.num}"


class Deck:
    """테이블 위 덱 하나. 쌓인 순서대로 카드를 가진다."""

    def __init__(self) -> None:
        self.cards: List[Card] = []

    def push(self, card: Card) -> None:
        self.cards.append(card)

    @property
    def top(self) -> Optional[Card]:
        return self.cards[-1] if self.cards else None

    def __len__(self) -> int:
        return len(self.cards)

    def clear(self) -> None:
        self.cards.clear()


def is_five(decks: Sequence[Deck]) -> bool:
    """[가정] 두 덱의 맨 위 카드에서 같은 type의 num 합이 정확히 5인가.

    맨 위 카드가 한 장뿐이거나 두 장의 type이 다르면 type별로 따로 합산하므로,
    num이 5인 카드 한 장만으로도 참이 된다. 규칙이 확정되면 이 함수만 고치면 된다.
    """
    totals: Dict[str, int] = {}
    for deck in decks:
        top = deck.top
        if top is not None:
            totals[top.type] = totals.get(top.type, 0) + top.num
    return any(total == 5 for total in totals.values())


# ---------------------------------------------------------------- 설정

class State(enum.Enum):
    INIT = "INIT"
    DEAL = "DEAL"
    CHECK = "CHECK"
    WAIT = "WAIT"
    DUMP = "DUMP"
    END = "END"


@dataclass
class GameConfig:
    wait_timeout: float = 5.0   # 합이 5일 때 부저를 기다리는 시간(초)
    grace_period: float = 2.0   # 정답 처리 직후 부저를 무시하는 시간(초)
    wrong_penalty: int = 1      # 오답 부저 감점
    # DUMP 전송 후 DONE을 기다리는 최대 시간(초). None이면 무기한 대기.
    dump_timeout: Optional[float] = None


class GameError(RuntimeError):
    """게임을 계속할 수 없는 오류 (MCU 연결 끊김, DONE 미수신 등)."""


def _wait_for_enter() -> None:
    # [미정] 게임 시작 신호. 임시로 키보드 Enter를 쓴다.
    input("Enter를 누르면 게임을 시작합니다... ")


_EV_BUZZ = "BUZZ"
_EV_DONE = "DONE"
_EV_MCU_ERROR = "MCU_ERROR"


# ---------------------------------------------------------------- 상태 기계

class GameController:
    """게임 한 판을 진행한다. run()은 한 번만 호출한다."""

    def __init__(
        self,
        dealer: Dealer,
        classifier: Classifier,
        mcu: Mcu,
        config: Optional[GameConfig] = None,
        start_signal: Callable[[], None] = _wait_for_enter,
        on_transition: Optional[Callable[[State, State], None]] = None,
    ) -> None:
        """
        start_signal: 게임 시작 신호가 올 때까지 블로킹하는 함수.
        on_transition: 상태가 바뀔 때마다 (이전, 새 상태)로 불린다. lock을 잡은 채
            메인 스레드에서 불리므로 오래 블로킹하면 안 된다.
        """
        self._dealer = dealer
        self._classifier = classifier
        self._mcu = mcu
        self._cfg = config or GameConfig()
        self._start_signal = start_signal
        self._on_transition = on_transition

        self._lock = threading.RLock()
        self._events: "queue.Queue[str]" = queue.Queue()

        # 이하 self._lock으로 보호
        self._state = State.INIT
        self._scores: Dict[int, int] = {p: 0 for p in PLAYERS}
        self._decks = [Deck(), Deck()]
        self._next_deck = 0
        self._last_deck = 0
        self._pending: List[int] = []           # CHECK 중 보류된 부저 (도착 순)
        self._winner: Optional[int] = None      # WAIT에서 인정된 정답 부저
        self._ignore_until = 0.0                # 이 시각(monotonic)까지 부저 무시
        self._mcu_error: Optional[BaseException] = None

    # ------------------------------------------------------------ 조회

    @property
    def state(self) -> State:
        with self._lock:
            return self._state

    @property
    def scores(self) -> Dict[int, int]:
        with self._lock:
            return dict(self._scores)

    @property
    def deck_counts(self) -> List[int]:
        with self._lock:
            return [len(d) for d in self._decks]

    @property
    def top_cards(self) -> List[Optional[Card]]:
        with self._lock:
            return [d.top for d in self._decks]

    # ------------------------------------------------------------ 부저 처리

    def on_buzzer(self, player: int) -> None:
        """부저 수신 처리. 수신 스레드에서 불린다 (어느 스레드에서 불러도 안전)."""
        with self._lock:
            state = self._state
            now = time.monotonic()

            if state in (State.INIT, State.END):
                log.info("부저 P%d @%s -> 무시", player, state.value)
                return

            if now < self._ignore_until:
                log.info("부저 P%d @%s -> 무시 (정답 직후 %.1f초 이내)",
                         player, state.value, self._cfg.grace_period)
                return

            if state is State.WAIT:
                if self._winner is None:
                    # 인정은 여기서 확정하고, 득점과 전이는 메인 루프가 한다.
                    self._winner = player
                    self._ignore_until = now + self._cfg.grace_period
                    log.info("부저 P%d @WAIT -> 정답", player)
                    self._events.put(_EV_BUZZ)
                else:
                    log.info("부저 P%d @WAIT -> 무시 (이미 P%d 정답)", player, self._winner)
            elif state is State.CHECK:
                self._pending.append(player)
                log.info("부저 P%d @CHECK -> 보류 (판별 결과 대기)", player)
            else:  # DEAL, DUMP
                self._penalize(player, f"{state.value} 중 부저")

    def _penalize(self, player: int, reason: str) -> None:
        # lock을 잡은 상태에서 호출
        self._scores[player] -= self._cfg.wrong_penalty
        log.info("감점 P%d -%d (%s) | 점수 %s",
                 player, self._cfg.wrong_penalty, reason, self._scores)

    def _award(self, player: int) -> None:
        # lock을 잡은 상태에서 호출
        points = sum(len(d) for d in self._decks)
        self._scores[player] += points
        self._ignore_until = time.monotonic() + self._cfg.grace_period
        log.info("득점 P%d +%d (테이블 카드 %d장) | 점수 %s",
                 player, points, points, self._scores)

    # ------------------------------------------------------------ MCU 수신 스레드

    def _reader_loop(self) -> None:
        while True:
            try:
                line = self._mcu.read_line()
            except Exception as exc:  # 연결 끊김 등
                log.error("MCU 수신 오류: %r", exc)
                with self._lock:
                    self._mcu_error = exc
                self._events.put(_EV_MCU_ERROR)
                return
            if line is None:
                return
            line = line.strip()
            if line in ("B1", "B2"):
                self.on_buzzer(int(line[1]))
            elif line == "DONE":
                log.info("MCU: DONE 수신")
                self._events.put(_EV_DONE)
            elif line:
                log.warning("MCU: 알 수 없는 메시지 %r 무시", line)

    # ------------------------------------------------------------ 메인 루프

    def run(self) -> Dict[int, int]:
        """게임 한 판을 끝까지 진행하고 최종 점수를 돌려준다. 끝나면 MCU를 닫는다."""
        reader = threading.Thread(target=self._reader_loop, name="mcu-reader", daemon=True)
        reader.start()
        handlers = {
            State.DEAL: self._do_deal,
            State.CHECK: self._do_check,
            State.WAIT: self._do_wait,
            State.DUMP: self._do_dump,
        }
        try:
            log.info("상태 INIT: 시작 신호 대기")
            self._start_signal()
            with self._lock:
                self._transition(State.DEAL)
            while True:
                state = self.state
                if state is State.END:
                    break
                handlers[state]()
            return self._do_end()
        finally:
            self._mcu.close()
            reader.join(timeout=1.0)

    def _transition(self, new: State) -> None:
        # lock을 잡은 상태에서 호출
        old = self._state
        self._state = new
        log.info("상태 %s -> %s", old.value, new.value)
        if self._on_transition is not None:
            self._on_transition(old, new)

    def _check_mcu(self) -> None:
        with self._lock:
            err = self._mcu_error
        if err is not None:
            raise GameError("MCU 연결이 끊어졌습니다") from err

    def _do_deal(self) -> None:
        self._check_mcu()
        with self._lock:
            deck_index = self._next_deck
        log.info("딜: 덱 %d에 카드 놓기", deck_index)
        self._dealer.deal_card(deck_index)  # 블로킹. 이 동안의 부저는 감점.
        with self._lock:
            self._last_deck = deck_index
            self._next_deck = 1 - deck_index
            self._transition(State.CHECK)

    def _do_check(self) -> None:
        with self._lock:
            deck_index = self._last_deck
        card = self._classifier.classify_card(deck_index)  # 블로킹. 이 동안의 부저는 보류.

        # 덱 갱신, 보류 부저 판정, 전이를 한 번에 처리해 그 사이에 부저가 끼어들지 못하게 한다.
        with self._lock:
            if card.is_halt:
                # 정지 카드는 나오는 즉시 게임 종료. 덱에 올리지 않고 부저도 따지지 않는다.
                log.info("판별: 정지 카드")
                self._transition(State.END)
                return

            self._decks[deck_index].push(card)
            pending, self._pending = self._pending, []
            log.info("판별: 덱 %d <- %s | 맨 위 %s, 카드 수 %s",
                     deck_index, card,
                     [str(d.top) if d.top else "-" for d in self._decks],
                     [len(d) for d in self._decks])

            if is_five(self._decks):
                log.info("합 = 5")
                if pending:
                    # 판별보다 빨리 누른 경우: 가장 먼저 온 것만 정답, 나머지는 무시.
                    log.info("보류 부저 P%d -> 정답", pending[0])
                    for player in pending[1:]:
                        log.info("보류 부저 P%d -> 무시 (늦음)", player)
                    self._award(pending[0])
                    self._transition(State.DUMP)
                else:
                    self._winner = None
                    self._transition(State.WAIT)
            else:
                for player in pending:
                    self._penalize(player, "합이 5가 아님")
                self._transition(State.DEAL)

    def _do_wait(self) -> None:
        deadline = time.monotonic() + self._cfg.wait_timeout
        while True:
            remaining = deadline - time.monotonic()
            try:
                event = self._events.get(timeout=max(0.0, remaining))
            except queue.Empty:
                event = None
            # 타임아웃과 부저가 동시에 일어나도 lock 안에서 _winner로 한쪽만 확정한다.
            with self._lock:
                if self._winner is not None:
                    self._award(self._winner)
                    self._winner = None
                    self._transition(State.DUMP)
                    return
                if event is None:
                    log.info("%.1f초 동안 부저 없음 -> 득점 없이 덤프", self._cfg.wait_timeout)
                    self._transition(State.DUMP)
                    return
            # 그 외 이벤트(뒤늦은 DONE 등)는 버리고 남은 시간만큼 계속 기다린다.

    def _do_dump(self) -> None:
        # 이전 라운드에서 남은 이벤트를 비운다.
        while True:
            try:
                self._events.get_nowait()
            except queue.Empty:
                break
        self._check_mcu()

        log.info("MCU: DUMP 전송")
        self._mcu.send("DUMP")
        deadline = (None if self._cfg.dump_timeout is None
                    else time.monotonic() + self._cfg.dump_timeout)
        while True:
            timeout = None if deadline is None else max(0.0, deadline - time.monotonic())
            try:
                event = self._events.get(timeout=timeout)
            except queue.Empty:
                raise GameError(
                    f"DUMP 후 {self._cfg.dump_timeout}초 안에 DONE을 받지 못했습니다") from None
            if event == _EV_DONE:
                break
            if event == _EV_MCU_ERROR:
                self._check_mcu()

        with self._lock:
            for deck in self._decks:
                deck.clear()
            self._next_deck = 0
            self._transition(State.DEAL)

    def _do_end(self) -> Dict[int, int]:
        scores = self.scores
        log.info("게임 종료 | 최종 점수 %s", scores)
        print("=== 최종 점수 ===")
        for player in PLAYERS:
            print(f"플레이어 {player}: {scores[player]}점")
        best = max(scores.values())
        winners = [p for p in PLAYERS if scores[p] == best]
        print("무승부" if len(winners) > 1 else f"승자: 플레이어 {winners[0]}")
        return scores
