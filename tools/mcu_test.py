"""MCU 단독 테스트 도구: 버튼 선착 판정과 덤프 모터를 PC에서 확인한다.

사용법 (프로젝트 루트에서):  python tools/mcu_test.py --port COM5

- 버튼을 누르면 B1/B2가 시각, 직전 부저와의 간격, 누적 횟수와 함께 찍힌다.
- Enter: DUMP 전송. DONE이 올 때까지 걸린 시간을 보여준다.
- q + Enter: 종료.
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from halligalli.hardware import DEFAULT_BAUD, SerialMcu


def stamp() -> str:
    now = time.time()
    return time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}"


def main() -> None:
    parser = argparse.ArgumentParser(description="MCU 버튼/덤프 테스트")
    parser.add_argument("--port", required=True, help="MCU 시리얼 포트 (예: COM5)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    args = parser.parse_args()

    mcu = SerialMcu(args.port, args.baud)
    counts = {"B1": 0, "B2": 0}
    shared = {"last_buzz": None, "dump_sent": None}
    lock = threading.Lock()

    def reader() -> None:
        while True:
            line = mcu.read_line()
            if line is None:
                return
            now = time.monotonic()
            with lock:
                if line in counts:
                    counts[line] += 1
                    last = shared["last_buzz"]
                    gap = "" if last is None else f" (직전 부저 후 {(now - last) * 1000:.0f} ms)"
                    shared["last_buzz"] = now
                    print(f"{stamp()}  {line}{gap} | 누적 B1={counts['B1']} B2={counts['B2']}")
                elif line == "DONE":
                    sent = shared["dump_sent"]
                    took = "" if sent is None else f" (DUMP 후 {now - sent:.2f} s)"
                    shared["dump_sent"] = None
                    print(f"{stamp()}  DONE{took}")
                else:
                    print(f"{stamp()}  (기타) {line!r}")

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    print(f"{args.port} @ {args.baud} 연결됨. 버튼을 눌러 보세요. Enter = DUMP, q = 종료")
    try:
        while True:
            command = input().strip().lower()
            if command == "q":
                break
            with lock:
                shared["dump_sent"] = time.monotonic()
                print(f"{stamp()}  -> DUMP")
            mcu.send("DUMP")
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        mcu.close()
        thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
