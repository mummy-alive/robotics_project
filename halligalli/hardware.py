"""실제 하드웨어 구현.

딜러와 판별기는 제어/호출 방식이 아직 정해지지 않아 stub이다.
정해지면 이 파일의 TODO 부분만 채우면 된다.
"""

from __future__ import annotations

from typing import Optional

from .game import Card
from .interfaces import Classifier, Dealer, Mcu

DEFAULT_BAUD = 115200  # [가정]


class DoosanDealer(Dealer):
    """두산 로봇팔 딜러. [미정] 제어 방식(ROS 2, 두산 API 등)이 정해지지 않았다."""

    def deal_card(self, deck_index: int) -> None:
        # TODO: 디스펜서에서 카드 집기 -> deck_index 덱으로 이동 -> 내려놓기.
        #       내려놓기가 끝날 때까지 블로킹해야 한다.
        raise NotImplementedError("두산 로봇팔 제어 방식 미정")


class AiClassifier(Classifier):
    """AI 카드 판별기. [미정] 모델 호출 방식과 반환 형식이 정해지지 않았다."""

    def classify_card(self, deck_index: int) -> Card:
        # TODO: 모델을 호출하고 결과를 Card(num, type)로 변환해 돌려준다.
        #       정지 카드는 type="H".
        raise NotImplementedError("AI 판별 모델 호출 방식 미정")


class SerialMcu(Mcu):
    """USB 시리얼로 연결된 MCU. [미정] 포트는 실행할 때 지정한다."""

    def __init__(self, port: str, baud: int = DEFAULT_BAUD) -> None:
        import serial  # pyserial. mock만 쓸 때는 설치하지 않아도 되게 여기서 import한다.

        self._serial_error = serial.SerialException
        self._closed = False
        # timeout=None: 한 줄이 올 때까지 블로킹 (polling 없음).
        # 참고: ESP32 dev 보드는 포트를 열 때 리셋될 수 있다. 부트 메시지는
        # 알 수 없는 줄로 로그에 남고 무시된다.
        self._ser = serial.Serial(port, baud, timeout=None)

    def read_line(self) -> Optional[str]:
        while not self._closed:
            try:
                raw = self._ser.readline()
            except (self._serial_error, OSError, TypeError):
                if self._closed:
                    return None
                raise
            if raw:
                return raw.decode("ascii", errors="replace").strip()
        return None

    def send(self, line: str) -> None:
        self._ser.write((line + "\n").encode("ascii"))
        self._ser.flush()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._ser.cancel_read()  # 블로킹 중인 readline()을 깨운다
        except Exception:
            pass
        self._ser.close()
