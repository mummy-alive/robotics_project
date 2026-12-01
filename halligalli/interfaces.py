"""하드웨어 의존 부분의 인터페이스.

메인 로직(game.py)은 이 인터페이스만 알고, 실제 구현(hardware.py)과
mock 구현(mocks.py)은 바꿔 끼울 수 있다.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from .game import Card


class Dealer(ABC):
    """딜러 로봇팔."""

    @abstractmethod
    def deal_card(self, deck_index: int) -> None:
        """카드 한 장을 집어 deck_index(0 또는 1) 덱에 내려놓는다.

        내려놓기가 끝날 때까지 블로킹한다.
        """


class Classifier(ABC):
    """카드 판별기 (딜러 쪽 AI 모델)."""

    @abstractmethod
    def classify_card(self, deck_index: int) -> "Card":
        """deck_index 덱에 방금 놓인 맨 위 카드를 판별해 돌려준다. 블로킹."""


class Mcu(ABC):
    """MCU와의 줄 단위 ASCII 통신.

    MCU -> PC: "B1", "B2", "DONE"
    PC -> MCU: "DUMP"
    """

    @abstractmethod
    def read_line(self) -> Optional[str]:
        """한 줄을 받을 때까지 블로킹한다. 연결이 닫히면 None을 돌려준다."""

    @abstractmethod
    def send(self, line: str) -> None:
        """한 줄을 보낸다 (줄바꿈은 구현이 붙인다)."""

    @abstractmethod
    def close(self) -> None:
        """연결을 닫는다. 블로킹 중인 read_line()은 None을 돌려줘야 한다."""
