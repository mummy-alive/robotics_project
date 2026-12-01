"""할리갈리 메인 게임 실행.

mock으로 한 판:   python main.py
실제 하드웨어:    python main.py --mode real --port COM3
"""

from __future__ import annotations

import argparse
import logging
import random

from halligalli import GameConfig, GameController
from halligalli.hardware import DEFAULT_BAUD, AiClassifier, DoosanDealer, SerialMcu
from halligalli.mocks import (MockClassifier, MockDealer, MockMcu, MockPlayers,
                              make_random_cards)


def main() -> None:
    parser = argparse.ArgumentParser(description="Robot vs 인간 할리갈리 메인 로직")
    parser.add_argument("--mode", choices=("mock", "real"), default="mock")
    parser.add_argument("--port", help="MCU 시리얼 포트 (real 모드에서 필수)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--auto-start", action="store_true",
                        help="Enter를 기다리지 않고 바로 시작")
    parser.add_argument("--seed", type=int, default=None, help="mock: 난수 시드")
    parser.add_argument("--cards", type=int, default=20,
                        help="mock: 정지 카드 전에 나올 카드 수")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s.%(msecs)03d [%(threadName)s] %(message)s",
        datefmt="%H:%M:%S",
    )

    kwargs = {}
    if args.auto_start:
        kwargs["start_signal"] = lambda: None

    if args.mode == "mock":
        rng = random.Random(args.seed)
        dealer = MockDealer(make_random_cards(rng, args.cards), deal_time=0.5)
        classifier = MockClassifier(dealer, classify_time=0.2)
        mcu = MockMcu(done_delay=1.0)
        kwargs["on_transition"] = MockPlayers(mcu, rng).on_transition
    else:
        if not args.port:
            parser.error("--mode real 에는 --port 가 필요합니다")
        dealer = DoosanDealer()
        classifier = AiClassifier()
        mcu = SerialMcu(args.port, args.baud)

    GameController(dealer, classifier, mcu, GameConfig(), **kwargs).run()


if __name__ == "__main__":
    main()
