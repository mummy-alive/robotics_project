# 팀 작업대에서 nojudge 실행하기

이 모드는 두산, SO-101과 게이트를 실제로 작동시킵니다. 서버 채점 없이 상단 카메라로 판정합니다. 첫 실행자는 [오프라인 데모](README.md)부터 실행하세요.

**실기 재개 전 확인 사항** — 레버 보정 중 두산 보호정지 5.7060이 발생했습니다. 장비 담당자가 원인을 점검하고 정상 복구와 레버 경로 검증을 마칠 때까지 실기 명령을 실행하지 마세요. 레버를 누른 자세에서 배분을 다시 시작할 수 없습니다. [두산 충돌 감지 안내](https://robotics.doosan.com/hc/en-us/articles/17721614996623-Collision-Detected-by-Safety-Controller)를 참고하세요.

## 1. 준비할 환경

| 구성 | 이 브랜치가 기대하는 환경 |
| --- | --- |
| Mac | Python 3.12, [Mac 의존성](requirements-mac.txt), 카메라 사용 권한과 AVFoundation을 지원하는 FFmpeg, Lima의 `limactl` |
| 카메라 | Innomaker-U20CAM-720P 상단 카메라 1280×720. 기본 nojudge에 RealSense와 외부 GPU는 필요하지 않음 |
| 빨간 팔 | SO-101, LeRobot 모터 보정 파일 `~/.cache/huggingface/lerobot/calibration/robots/so_follower/follower_red.json`, 저장된 버튼 대기 자세 및 누름 궤적 |
| 게이트 | [ESP32 스케치](firmware/halligalli_mcu/halligalli_mcu.ino), 115200 baud, 기본 포트 `/dev/cu.usbserial-0001`. 이 작업대는 닫힘 91°, 열림 5° 사용 |
| 두산 | M0609, Robotiq 2F-85, Lima 인스턴스 `halli-doosan`, ROS 2 Humble, 두산 드라이버와 `dsr_msgs2`, 네임스페이스 `dsr01`, ROS_DOMAIN_ID=76 |

기존 작업대에서는 검증된 LeRobot 환경을 지정하세요. 새 환경이라면 데모 환경과 분리해 `python -m pip install -r requirements-mac.txt`로 설치한 뒤 그 환경의 Python을 지정하세요. `FFMPEG`를 지정하지 않으면 Python 실행 파일과 같은 폴더에서 찾습니다.

```sh
export LEROBOT_PYTHON="$HOME/miniforge3/envs/lerobot/bin/python"
export FFMPEG="$(dirname "$LEROBOT_PYTHON")/ffmpeg"
```

<a id="calibration"></a>
## 2. 같은 작업대의 보정 자료 설치

팀의 M0609 작업대와 빨간 SO-101용 [보정 ZIP](calibration/nojudge-station.zip)이 포함되어 있습니다. 프로젝트 루트에서 Windows는 `py -3 install_station.py`, WSL 또는 Mac은 `python3 install_station.py`를 실행하세요. 뒤에 `--check`를 붙이면 파일을 쓰지 않고 검증합니다. Python 패키지를 추가로 설치할 필요가 없습니다.

- 프로젝트 루트에 `card-layout.json`과 `recordings/` 아래 판독 및 버튼 자료를 설치합니다. 기존 nojudge 필수 자료 24개와 일반 카드 판독용 기준 자료 9개가 들어 있습니다.
- `follower_red.json`은 실행 계정의 `~/.cache/huggingface/lerobot/calibration/robots/so_follower/`에 설치합니다. Windows 사용자 홈과 WSL 사용자 홈은 별개입니다. 모터 프로그램을 실행하는 환경에 설치하세요.
- ZIP 전체의 SHA-256과 설치된 파일의 바이트를 확인합니다. 다른 보정값이 이미 있으면 경로를 표시하고 덮어쓰지 않습니다. 기존 자료를 보존하세요.
- 이 설치기는 Windows에서도 사용할 수 있습니다. 현재 실기 제어 코드는 macOS의 카메라 입력, 시리얼 포트와 Lima 환경에 의존합니다. Windows 장치 연결과 실제 동작은 별도 설정이 필요합니다.
- 기존 Mac에서 원본을 직접 쓰려면 `./halli-game station-files --copy-from "/path/to/original-project"`를 사용합니다. 이 경로는 기본 24개만 복사합니다.

Lima 내부 티칭 좌표는 별도로 관리합니다. 다른 작업대에 기존 좌표를 그대로 적용하지 마세요. 모서리 집기는 검증된 형태로 제한됩니다.

<a id="lerobot"></a>
### LeRobot 팔과 리더의 보정 파일

실제 모터 프로그램을 실행할 계정에서 Windows는 `py -3 install_station.py --lerobot-only`, WSL 또는 macOS는 `python3 install_station.py --lerobot-only`로 설치합니다. `--check`를 추가하면 기존 파일만 대조합니다. 장비에 연결하거나 모터 값을 쓰지 않습니다. 다른 보정값이 있으면 덮어쓰지 않습니다.

[전용 ZIP](calibration/lerobot-calibration.zip) 안의 경로는 실행 계정의 `~/.cache/huggingface/lerobot/calibration/`을 기준으로 합니다. 기존 작업대용 ZIP의 빨간 팔 파일과 내용이 같습니다.

| 역할 | 보정 파일 |
| --- | --- |
| 빨간 팔 | [robots/so_follower/follower_red.json](calibration/lerobot/robots/so_follower/follower_red.json) |
| 두 번째 팔 (코드에서 green, 버튼 기록에서 gray) | [robots/so_follower/follower.json](calibration/lerobot/robots/so_follower/follower.json) |
| 조작용 리더 | [teleoperators/so_leader/leader.json](calibration/lerobot/teleoperators/so_leader/leader.json) |

각 파일에 모터 6개의 ID, 구동 모드, 홈 오프셋, 범위가 들어 있습니다. COM 포트 번호는 포함되지 않습니다. 팀 장비별 데이터이므로 다른 개체에 그대로 적용하지 마세요.

## 3. 실물 연결과 배분

장비 담당자가 현장 접근을 통제하고 비상정지 수단, 두 팔의 이동 경로, 케이블, 레버, 트레이와 배출구를 확인합니다. 체결 상태와 보정값을 확인하고, 빨간 팔은 저장된 버튼 대기 자세, 두산은 티칭된 HOME 또는 PRESS_AWAY, 새 배분은 출구가 빈 상태에서 시작합니다.

- Lima 내부의 `~/halli-demo/halli_galli_dealer`에 [딜러 모듈](halli_galli_dealer/)과 현장 티칭 파일을 준비합니다. 기존 티칭 파일을 덮어쓰지 마세요. [드라이버 설정](halli_galli_dealer/COMMANDS.md)을 확인하세요. 이 브랜치는 Mac의 최신 `lima_deal_one.py`를 Lima에 전달합니다.
- 두산 드라이버는 해당 VM에서 도메인 76으로 하나만 실행합니다. 기존 드라이버가 정상 동작 중이면 다시 시작하지 마세요. 드라이버 시작은 제어권 전환을 요청할 수 있습니다.
- Arduino IDE의 시리얼 모니터를 닫습니다. 다른 포트를 쓰면 아래 명령에 `--port 포트경로`를 추가하세요.

담당자가 준비를 마친 뒤 드라이버가 필요할 때만 VM 터미널에서 실행합니다.

```sh
cd ~/halli-demo/halli_galli_dealer
ROS_DOMAIN_ID=76 ./driver.sh real nogui
```

Mac의 프로젝트 폴더에서 아래 명령으로 상단 영상, 빨간 팔 대기 자세와 ESP32 연결을 확인합니다. **시리얼 연결 시 게이트가 움직일 수 있습니다.** 이 명령은 두산에 배분 명령을 보내지 않으며 두산의 준비 상태도 확인하지 않습니다.

```sh
./halli-game nojudge --count 1 --first A --reach-10mm --b-pitch-3deg --check-only
```

아래는 실제 5장 배분 명령입니다. 현장에서 제어기 대기와 정상 운전 조건을 확인한 후 실행합니다. 옵션을 빼면 시작 칸과 릴리즈 위치가 달라질 수 있습니다.

```sh
./halli-game nojudge --count 5 --first A --reach-10mm --b-pitch-3deg --close-gate
```

- `--count`는 마지막 카드 번호입니다. 새 20장은 5를 20으로 바꿉니다. `--first A`는 실제 A칸에서 시작해 B칸과 교대로 배분합니다.
- `--reach-10mm`는 두 칸의 Y 보정을 운반 목표에 반영하고 `--b-pitch-3deg`는 B칸 자세를 변경합니다. `--close-gate`는 시작 시 91°를 요청합니다.
- `--staged`는 이미 나온 카드 한 장을 PRESS_AWAY에서 레버 재누름 없이 집을 때 사용합니다. 보호정지 복구 기능은 없습니다.
- 팔의 요청 속도와 실제 상한은 다를 수 있습니다. `[PROFILE]`에서 적용 상한을 확인하세요.

## 4. 결과 읽기

터미널 첫 부분에 이번 `recordings/dealer-camera/nojudge-*/` 경로가 나옵니다. 해당 폴더의 `results.jsonl`을 확인하세요.

| 기록 | 의미 |
| --- | --- |
| `PLACED` / `RELEASE` | 릴리즈 보고 / 후속 영상 판정. 카드 정상 착지는 판정 내용까지 확인 |
| `review` / `frame_reads` | 판독 불확실. 후속 3장이 서로 다르면 각 판독값 기록 |
| `RED_START` / `RED_RETURN` | 같은 기호 합이 정확히 5일 때 누름 시작 / 대기 자세 복귀 |
| `NO_SWITCH` | 누름 뒤 B1 또는 B2 입력을 받지 못함 |
| `GATE_DONE` / `GATE_UNVERIFIED` | ESP32 응답과 개폐 영상 확인 / 개폐 검증 실패 |
| `HOME` | 마지막 카드 뒤 딜러가 복귀를 보고하고 정상 종료 |

카드가 다섯 장 쌓이는 것 자체는 버튼 조건이 아닙니다. B1 또는 B2가 이미 들어왔으면 추가로 빨간 팔을 누르지 않고 게이트 동작을 처리합니다. `DONE`만으로는 게이트가 움직였다고 판단하지 않습니다.
