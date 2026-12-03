"""하드웨어 점검 도구: LCD, 서보, 버튼을 한 화면에서 테스트한다.

보드에 firmware/hardware_test 펌웨어가 올라가 있어야 한다 (게임용 펌웨어와 다르다).
사용법 (프로젝트 루트에서):  python tools/hw_test.py --port COM5

키 (Enter 없이 누른다)
  LCD    a / d : AI(왼쪽) / 인간(오른쪽) 점수 +1      r : 0 : 0      i : LCD 다시 찾기
  서보   j / l : -5도 / +5도      J / L (Shift) : -1도 / +1도      k : 서보 힘 풀기
         0 ~ 9 : 숫자 x 20도로 바로 이동 (0 = 0도, 5 = 100도, 9 = 180도)
         c : 지금 각도를 '닫힘'으로 기억      o : 지금 각도를 '열림'으로 기억
         s : 덤프 동작 (열림 -> 2초 -> 닫힘)
  버튼   누르면 [MCU] BTN1 DOWN / UP 이 찍힌다 (BTN1 = D14 AI, BTN2 = D26 인간)
  q : 종료

서보는 부팅할 때 움직이지 않는다. j 나 l 을 처음 누르면 --angle 각도에서 켜진다.
"""

from __future__ import annotations

import argparse
import os
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from halligalli.hardware import DEFAULT_BAUD, SerialMcu

try:
    import msvcrt  # Windows: Enter 없이 키 하나씩 읽는다

    def read_key() -> str:
        return msvcrt.getwch()
except ImportError:  # 그 외 OS: 글자를 치고 Enter
    def read_key() -> str:
        return input()[:1]

HELP = ("a/d = 점수, r = 점수 초기화, i = LCD 다시 찾기 | "
        "j/l = 서보 -5/+5, J/L = -1/+1, 0~9 = 숫자x20도로 이동, k = 힘 풀기, c/o = 닫힘/열림 기억, s = 덤프 | q = 종료")


def main() -> None:
    parser = argparse.ArgumentParser(description="LCD / 서보 / 버튼 하드웨어 점검")
    parser.add_argument("--port", required=True, help="MCU 시리얼 포트 (예: COM5)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--angle", type=int, default=82,
                        help="서보를 처음 켤 때의 각도 (기본 82 = 닫힘 각도)")
    args = parser.parse_args()

    mcu = SerialMcu(args.port, args.baud)

    def reader() -> None:
        while True:
            line = mcu.read_line()
            if line is None:
                return
            print(f"  [MCU] {line}")

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    left = right = 0
    angle = None        # None이면 서보 꺼짐
    close_angle = None
    open_angle = None
    steps = {"j": -5, "l": 5, "J": -1, "L": 1}

    print(f"{args.port} @ {args.baud} 연결됨. 서보는 꺼져 있음 (j/l 을 누르면 {args.angle}도에서 켜짐)")
    print(HELP)
    try:
        while True:
            key = read_key()
            if key in ("q", "Q", "\x03"):
                break

            if key in steps:
                if angle is None:
                    angle = args.angle  # 처음에는 움직이지 않고 시작 각도에서 켜기만 한다
                else:
                    angle = max(0, min(180, angle + steps[key]))
                mcu.send(f"SERVO {angle}")
                print(f"서보 {angle}도")
                continue

            if key.isdigit():
                angle = int(key) * 20  # 0 = 0도, 1 = 20도, ... 9 = 180도
                mcu.send(f"SERVO {angle}")
                print(f"서보 {angle}도 (바로 이동)")
                continue

            key = key.lower()
            if key == "k":
                angle = None
                mcu.send("SERVO OFF")
                print("서보 힘 풀기")
            elif key == "c":
                if angle is None:
                    print("서보가 꺼져 있음. j/l 로 먼저 각도를 맞추세요")
                else:
                    close_angle = angle
                    print(f"닫힘 = {close_angle}도 (열림 = {open_angle})")
            elif key == "o":
                if angle is None:
                    print("서보가 꺼져 있음. j/l 로 먼저 각도를 맞추세요")
                else:
                    open_angle = angle
                    print(f"열림 = {open_angle}도 (닫힘 = {close_angle})")
            elif key == "s":
                if close_angle is None or open_angle is None:
                    print("c(닫힘)와 o(열림)를 먼저 기억시키세요")
                else:
                    mcu.send(f"DUMP {close_angle} {open_angle}")
                    angle = close_angle
                    print(f"덤프: {open_angle}도로 열고 2초 뒤 {close_angle}도로 닫음")
            elif key == "i":
                mcu.send("LCD")
                print("LCD 다시 찾는 중...")
            elif key in ("a", "d", "r"):
                if key == "a":
                    left += 1
                elif key == "d":
                    right += 1
                else:
                    left = right = 0
                mcu.send(f"SCORE {left} {right}")
                print(f"점수 {left} : {right}")
            elif key in ("h", "?"):
                print(HELP)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        try:
            mcu.send("SERVO OFF")  # 끝낼 때 서보가 힘을 준 채로 남지 않게 한다
        except Exception:
            pass
        mcu.close()
        thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
