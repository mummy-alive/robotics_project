# Halli Galli Dealer: 명령어 모음

## 바로 실행 (sh 파일)

sh 파일은 환경(`env.sh`)을 알아서 불러오므로 `source` 없이 어느 터미널에서나 실행됩니다.
첫 인자로 `sim`(에뮬레이터)이나 `net`(main PC와 통신)을 붙일 수 있습니다.

```bash
cd ~/week11/halli_galli_dealer

# 터미널 1: driver
./driver.sh real                 # 실제 로봇
./driver.sh real net             # 실제 로봇 + main PC 신호 받기
./driver.sh sim                  # 에뮬레이터 + RViz   (nogui: RViz 없이)

# 터미널 2
./teach.sh                       # 위치 저장 (실제 로봇)
./gripper.sh init|open|close|half
./dealer.sh check
./dealer.sh goto HOME
./dealer.sh smoke                # 접촉 없음
./dealer.sh smoke --full         # 실제 배분 A, B
./dealer.sh smoke --full --no-go # 같은 동작을 GO 없이 이어서 (카드 확인 질문은 그대로)
./dealer.sh action press|pick|place_A|place_B|home
./dealer.sh run                  # 신호 대기 (main PC면 ./dealer.sh net run)

# 에뮬레이터: 앞에 sim
./dealer.sh sim goto HOME
./dealer.sh sim smoke --full
./dealer.sh sim run

# 신호 보내기 (터미널 3)
./deal.sh                        # 순서대로 (sim: ./deal.sh sim, main PC: ./deal.sh net)
./deal.sh A | B | reset | status
```

main PC가 다른 ROS_DOMAIN_ID를 쓰면 앞에 붙입니다: `ROS_DOMAIN_ID=7 ./driver.sh real net`,
`ROS_DOMAIN_ID=7 ./dealer.sh net run`.

---

아래는 sh 파일 없이 직접 실행하는 방법입니다.
터미널을 새로 열 때마다 먼저 환경을 불러옵니다.

```bash
cd ~/week11/halli_galli_dealer
source env.sh            # 이 PC 안에서만
source env.sh net        # main PC에서 배분 신호를 받을 때 (driver 터미널도 똑같이)
source env.sh net 7      # + ROS_DOMAIN_ID=7 (main PC와 같은 번호)
source env.sh sim        # 에뮬레이터 (6번 참고)
```

## 0. Driver 실행 (터미널 1)

```bash
./scripts/check_link.sh              # 컨트롤러 연결 확인 (ping, 12345 포트)
./scripts/launch_driver.sh real      # 실제 로봇
./scripts/launch_driver.sh real nogui
./scripts/launch_driver.sh virtual   # 에뮬레이터 (docker)
```

## 1. 위치 저장 (로봇 안 움직임)

시작하면 로봇을 **서보 ON + MANUAL 모드**로 만듭니다 (서보가 꺼져 있으면 `y` 확인 후 ON).
콕핏 버튼을 누른 채 손으로 움직이거나(hand guiding) 펜던트로 jog 한 뒤, 번호를 입력하면 현재 자세가 저장됩니다.
`m` = 서보 ON + MANUAL 다시 설정.

```bash
python3 teach_dealer.py
#   <번호>    현재 자세 저장       c  현재 관절/TCP 보기
#   x <번호>  삭제                 v  검사      q  종료
```

| # | 이름 | 설명 |
|---|---|---|
| 1 | HOME | 대기 자세 (배분 시작과 끝) |
| 2 | PRESS_ABOVE | 카드 배분기 버튼 바로 위 |
| 3 | PRESS_DOWN | 버튼을 누른 자세 |
| 4 | PRESS_AWAY | 누른 뒤 배분기에서 떨어지는 경유 위치 |
| 5 | PICK_ABOVE | 나온 카드 바로 위 |
| 6 | PICK_DOWN | 카드를 집는 높이 (집은 뒤 위로 `LIFT_MM` 직선 이동) |
| 7 | A_ABOVE | 플레이어 A 자리 위 |
| 8 | A_DOWN | A 자리에 내려놓는 높이 |
| 9 | B_ABOVE | 플레이어 B 자리 위 |
| 10 | B_DOWN | B 자리에 내려놓는 높이 |

배분 순서: HOME → PRESS_ABOVE → PRESS_DOWN → PRESS_ABOVE → PRESS_AWAY → PICK_ABOVE → PICK_DOWN
→ (위로 직선) → A/B_ABOVE → A/B_DOWN → A/B_ABOVE → HOME

저장 파일: `dealer_positions.json` (이전 버전: `dealer_positions.json.bak`)

## 2. 검사 / 그리퍼 테스트

```bash
python3 dealer.py check              # 위치 파일 검사 (로봇 연결 불필요)
python3 gripper.py init              # 그리퍼 activation (손가락이 움직임)
python3 gripper.py open
python3 gripper.py close
python3 gripper.py half              # 카드 놓을 때 쓰는 반쯤 열기
```

## 3. Smoke test (동작마다 `GO` 입력, HOME에서 시작)

```bash
python3 dealer.py goto HOME          # 현재 자세 -> HOME
python3 dealer.py smoke              # 접촉 없음: HOME -> 각 ABOVE -> HOME
python3 dealer.py smoke --no-gripper # 그리퍼 명령은 출력만
python3 dealer.py smoke --full       # A, B에 실제로 한 장씩 배분
```

## 4. 한 동작씩 실행 (동작마다 `GO`)

그리퍼 init을 하지 않으므로 처음에 `python3 gripper.py init` 실행.

```bash
python3 dealer.py action home
python3 dealer.py action press       # 누르기 (카드 안 나오면 다시, 최대 3번) -> PRESS_AWAY에서 끝
python3 dealer.py action pick        # 집기 -> 위로 직선 이동 후 끝
python3 dealer.py action place_A     # A에 놓기 -> A_ABOVE에서 끝
python3 dealer.py action place_B
python3 dealer.py goto <이름>         # 저장된 위치 하나로 이동
```

## 5. 배분 모드 (신호 대기)

```bash
source env.sh net                    # main PC와 통신할 때
python3 dealer.py run                # HOME에서 시작, Ctrl+C 종료
```

신호 보내기 (main PC 또는 다른 터미널):

```bash
./scripts/send_deal.sh               # 순서대로 (A -> B -> A ...)
./scripts/send_deal.sh A             # 플레이어 A 지정
./scripts/send_deal.sh B
./scripts/send_deal.sh reset         # 다음 순서를 A로
./scripts/send_deal.sh status        # 상태 보고 요청
ros2 topic echo /dealer/status       # 결과 보기
```

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/dealer/deal` | std_msgs/String | `next`/`""`, `A`, `B`, `reset`, `status` |
| `/dealer/status` | std_msgs/String | `ready next=A`, `dealing A`, `done A next=B`, `failed A: no card`, `busy`, `error ...` |

`error`가 오면 더 이상 배분하지 않습니다. 로봇 상태를 확인하고 `dealer.py run`을 다시 실행합니다.

### 4090 Judge 연동

Mac과 갤럭시북에서 각각 4090의 Judge 포트 `8011`을 로컬 `18011`로 SSH 포워딩합니다.
Mac의 `halli-game play`에는 `--judge-url http://127.0.0.1:18011 --ros-dealer --game-id halli-match`를 추가합니다.
갤럭시북에서 두 터미널을 열고 아래 명령을 각각 실행합니다. 두 터미널의 ROS 도메인은 딜러 드라이버와 일치해야 합니다.

```bash
# 갤럭시북 브리지 터미널, halli_galli_dealer 안에서 실행
source ./env.sh
python3 ../halli_dealer_bridge.py --game-id halli-match
```

```bash
# 갤럭시북 딜러 터미널, 같은 디렉터리에서 실행
./dealer.sh run --judge-game-id halli-match
```

기존 `./deal.sh next`로 배분을 요청하면 딜러가 Judge의 대기 슬롯과 순번을 읽습니다.
그리퍼 열기가 카드 투입 위치에서 끝나면 `/halli/dealer_event` (`std_msgs/String`)로
`{"event":"Open","game_id":"halli-match","deal_seq":1,"slot":"A"}`를 발행합니다.
Mac은 이 신호를 확인한 뒤 카드를 판독합니다. 게이트가 닫히고 MCU가 `DONE`을 보낸 뒤 새 배분을 준비합니다.

## 6. 에뮬레이터 (로봇 없이)

```bash
# 터미널 1
source env.sh sim
./scripts/launch_driver.sh virtual nogui

# 터미널 2
source env.sh sim
python3 dealer.py check
python3 dealer.py goto HOME          # 에뮬레이터는 [0,0,0,0,0,0]에서 시작
python3 dealer.py smoke
python3 dealer.py smoke --full
python3 dealer.py run                # + 터미널 3에서 source env.sh sim; ./scripts/send_deal.sh
```

- `sim` 모드는 `dealer_positions_sim.json`을 씁니다 (실제 위치 파일은 안 건드림).
  여기서 PICK_DOWN, A_*, B_*는 테스트용으로 대충 정한 값입니다.
- 에뮬레이터에는 flange serial이 없어서 그리퍼 명령은 **출력만** 합니다
  (실제로 보내면 DRL이 멈추고 에뮬레이터가 이상해짐 → driver와 컨테이너 재시작 필요).
- 에뮬레이터에서는 펜던트가 없으므로 위치를 손으로 저장할 수 없습니다.
  `teach_dealer.py`는 실제 로봇에서 쓰세요.

## 설정값 (`dealer.py` 위쪽)

| 이름 | 값 | 의미 |
|---|---|---|
| TRAVEL_VEL / ACC | 20 / 40 | 일반 이동 (deg/s, deg/s²) |
| SLOW_VEL / ACC | 5 / 10 | 누르기, 집기, 놓기 |
| START_TOL | 1.0 deg | 시작 위치 허용 오차 |
| TARGET_TOL | 0.5 deg | 도착 허용 오차 |
| MAX_PRESS | 3 | 최대 누르기 횟수 |

## 파일

| 파일 | 역할 |
|---|---|
| `driver.sh`, `teach.sh`, `dealer.sh`, `gripper.sh`, `deal.sh` | 바로 실행용 (env.sh 자동) |
| `env.sh` | ROS 환경 + 이 폴더로 이동 |
| `teach_dealer.py` | 위치 저장 |
| `dealer.py` | 검사, smoke, action, goto, run |
| `gripper.py` | Robotiq 그리퍼 (flange serial, DRL) |
| `dealer_common.py` | 위치 목록, 저장/검사, 관절/TCP 읽기 |
| `dsr_lab.py` | 관절/속도 제한 (week11에서 복사) |
| `dealer_positions.json` | 저장된 위치 |
| `scripts/` | driver 실행, 연결 확인, 신호 보내기 |

---

## 4090 서버(Isaac Lab)에서 신호 받기

노트북에서 rosbridge(9091)를 띄우고, 역방향 SSH 터널로 서버에 연결합니다.
서버(team1 컨테이너)에서는 `ws://localhost:9091`이 노트북 rosbridge입니다.

```bash
# 노트북
./driver.sh real                 # 터미널 1
./dealer.sh run                  # 터미널 2
./rosbridge.sh                   # 터미널 3
./tunnel.sh                      # 터미널 4 (kwakjs 비밀번호 입력, 켜 둔 채로)
```

서버 Jupyter(team1)에서 신호 보내기:

```python
import roslibpy
ros = roslibpy.Ros(host="localhost", port=9091); ros.run()
deal = roslibpy.Topic(ros, "/dealer/deal", "std_msgs/String"); deal.advertise()
status = roslibpy.Topic(ros, "/dealer/status", "std_msgs/String")
status.subscribe(lambda m: print("dealer:", m["data"]))
deal.publish(roslibpy.Message({"data": "A"}))   # "next" / "A" / "B" / "reset" / "status"
```
