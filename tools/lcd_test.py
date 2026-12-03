"""LCD 점수 표시 테스트: 키보드로 점수를 올려 LCD에 반영되는지 확인한다.

사용법 (프로젝트 루트에서):  python tools/lcd_test.py --port COM5

- a: 왼쪽(인간) +1
- d: 오른쪽(AI) +1
- s: 램프(덤프 서보) 구동. 열렸다가 닫히면 MCU가 DONE을 보낸다
- j / l: 서보 각도 5도 감소 / 증가 (현재 각도를 화면에 표시)
- r: 0 : 0 으로 초기화
- q: 종료
"""

from __future__ import annotations

import argparse
import os
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from halligalli.hardware import DEFAULT_BAUD, SerialMcu

ANGLE_INIT = 82 # 펌웨어의 ANGLE_INIT과 같아야 한다 (포트를 열면 보드가 리셋되어 이 각도가 된다)
ANGLE_STEP = 5

try:
    import msvcrt  # Windows: Enter 없이 키 하나씩 읽는다

    def read_key() -> str:
        return msvcrt.getwch()
except ImportError:  # 그 외 OS: 글자를 치고 Enter
    def read_key() -> str:
        line = input()
        return line[:1]


def main() -> None:
    parser = argparse.ArgumentParser(description="LCD 점수 표시 테스트")
    parser.add_argument("--port", required=True, help="MCU 시리얼 포트 (예: COM5)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    args = parser.parse_args()

    mcu = SerialMcu(args.port, args.baud)

    def reader() -> None:
        # MCU가 보내는 줄(LCD 주소, 버튼 등)을 그대로 보여준다.
        while True:
            line = mcu.read_line()
            if line is None:
                return
            print(f"  [MCU] {line}")

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    left = right = 0
    angle = ANGLE_INIT
    print(f"{args.port} @ {args.baud} 연결됨. "
          "a = 인간(왼쪽) +1, d = AI(오른쪽) +1, s = 램프 구동, j/l = 서보 -5/+5도, r = 초기화, q = 종료")
    print(f"점수 인간 {left} : AI {right}")
    try:
        while True:
            key = read_key().lower()
            if key in ("q", "\x03"):
                break
            if key == "s":
                mcu.send("DUMP")
                print("-> DUMP (램프 구동)")
                angle = ANGLE_INIT  # 덤프가 끝나면 펌웨어가 대기 각도로 되돌린다
                continue
            if key in ("j", "l"):
                angle = max(0, min(180, angle + (-ANGLE_STEP if key == "j" else ANGLE_STEP)))
                mcu.send(f"SERVO {angle}")
                print(f"서보 각도 {angle}도")
                continue
            if key == "a":
                left += 1
            elif key == "d":
                right += 1
            elif key == "r":
                left = right = 0
            else:
                continue
            # 프로토콜은 "SCORE <AI> <인간>" 순서. 화면에는 "인간 : AI"로 표시된다.
            mcu.send(f"SCORE {right} {left}")
            print(f"점수 인간 {left} : AI {right}")
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        mcu.close()
        thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
