# Halli Galli Robot

두산 M0609가 카드를 나눠 주고, 위쪽 카메라가 두 칸의 기호를 읽습니다. `nojudge`에서는 같은 기호의 합이 5가 되면 빨간 SO-101이 버튼을 누릅니다. ESP32가 B1 또는 B2 입력을 보내면 게이트가 열렸다 닫힙니다.

## LeRobot 모터 보정값 3개 받기

[LeRobot 전용 ZIP](https://raw.githubusercontent.com/mummy-alive/robotics_project/codex/halli-nojudge/calibration/lerobot-calibration.zip) · [JSON 원본](calibration/lerobot/) · [파일별 설명](STATION.md#lerobot)

같은 팀 장비를 사용하는 경우 최신 브랜치의 프로젝트 폴더에서 실행합니다. 기존 작업대 자료 34개를 설치한 PC에서도 사용할 수 있습니다.

```powershell
py -3 .\install_station.py --lerobot-only
py -3 .\install_station.py --lerobot-only --check
```

`Verified 3 files`가 표시되면 두 팔과 리더의 보정 파일이 모두 원본과 일치합니다.

## Windows에서 팀 작업대 보정 자료 받기

[보정 ZIP 다운로드](https://raw.githubusercontent.com/mummy-alive/robotics_project/codex/halli-nojudge/calibration/nojudge-station.zip) · [설치 코드](install_station.py)

이 브랜치의 프로젝트 루트에서 PowerShell로 실행합니다. Git으로 받았다면 ZIP도 이미 포함되어 있습니다.

```powershell
py -3 .\install_station.py
py -3 .\install_station.py --check
```

Python 표준 라이브러리만 사용하며 장비에는 연결하지 않습니다. `Verified 34 files`가 나오면 완료입니다. [설정 경로와 Windows 실행 범위](STATION.md#calibration)를 확인하세요.

## 처음 실행하기

Python 3.12와 Git이 있는 macOS 또는 Linux 터미널에서 아래 명령을 실행하세요. 데모는 저장소에 포함된 [막대 4개](examples/cards/innomaker-4-1-a.png)와 [막대 1개](examples/cards/innomaker-4-1-b.png) 사진을 읽습니다. 카메라, 로봇, 시리얼 포트, 외부 판정 서버에 연결하지 않습니다.

```sh
git clone --branch codex/halli-nojudge --single-branch https://github.com/mummy-alive/robotics_project.git
cd robotics_project
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements-demo.txt
./halli-game demo
```

마지막에 `SCORE 0 0 → SCORE 2 0 → DUMP · DONE 수신`이 표시되면 가상 게임의 판독, 득점, 배출 신호 처리가 끝난 것입니다. 다음부터는 프로젝트 폴더에서 `./halli-game demo`만 실행하면 됩니다. 여러 Python 환경을 쓰는 경우 `.venv/bin/python halli_game.py demo`로 실행 환경을 지정할 수 있습니다.

| 하려는 일 | 명령 | 장비 연결 |
| --- | --- | --- |
| Python 표준 라이브러리로 가상 카드 5장 플레이 | `python3 main.py --mode mock --auto-start --cards 5 --seed 1` | 없음 |
| 샘플 이미지 2장으로 판독과 득점 확인 | `./halli-game demo` | 없음 |
| nojudge 옵션 확인 | `./halli-game nojudge --help` | 없음 |
| 기존 작업대의 설정 및 기준 자료 확인 | `./halli-game station-files` | 없음 |
| 오프라인 테스트 | `.venv/bin/python -m unittest discover -s tests` | 없음 |

저장소에는 실험 전체 녹화와 로그를 포함하지 않습니다. 이 자료가 필요한 재생 테스트는 기본 실행에서 건너뜁니다. 원본 자료가 있는 곳에서 `recordings/`, `tests/fixtures/`를 연결하고 `HALLI_REPLAY=1 .venv/bin/python -m unittest discover -s tests`로 전체 테스트를 실행할 수 있습니다.

## 실제 장비에서 실행하기

**현재 실기 상태** — 마지막 레버 보정 동작에서 두산 충돌 감지 [5.7060](https://robotics.doosan.com/hc/en-us/articles/17721614996623-Collision-Detected-by-Safety-Controller)이 발생했습니다. 원인 확인과 복구 후 레버 동작 검증이 남아 있습니다. 아래 시연 절차는 이 작업을 마친 뒤 담당자가 사용하세요. 오프라인 데모와 테스트는 실기 동작을 검증하지 않습니다.

[작업대 설정과 nojudge 실행 가이드](STATION.md)에서 필요한 장비, 로컬 자료 이전, 장비 연결 확인, 딜링 명령과 결과 확인 방법을 볼 수 있습니다.

| 구성 | 코드 |
| --- | --- |
| 명령행과 게임 진행 | [halli_game.py](halli_game.py), [halligalli](halligalli/) |
| 상단 카메라 판독과 배분 확인 | [tray_view.py](tray_view.py), [deal_verification.py](deal_verification.py) |
| 고속 배분 및 모서리 집기 | [lima_deal_one.py](lima_deal_one.py), [두산 ROS 2](halli_galli_dealer/COMMANDS.md) |
| 로컬 판정, 버튼과 게이트 | [nojudge.py](nojudge.py), [paired_button_action.py](paired_button_action.py), [ESP32 펌웨어](firmware/halligalli_mcu/halligalli_mcu.ino) |
| 점수를 기록하는 별도 판정 서버 | [halli_judge.py](halli_judge.py), [scored_ejections.py](scored_ejections.py) |
