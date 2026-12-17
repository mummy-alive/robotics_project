"""Check or copy the original station's nojudge inputs without opening any device."""
import hashlib
import json
from pathlib import Path
import shutil

from card_button import get_layout, load_layouts
from fast_deal import ONE_MANIFEST
from tray_view import OverheadView

ROOT = Path(__file__).resolve().parent
CAMERA = Path("recordings/dealer-camera")
CELL = CAMERA / "workcell-20261216"
MANIFEST = CELL / "manifest.json"
STANDBY = Path("recordings/button-standby.json")
LAYOUT = Path("card-layout.json")
FRAMES = (
    "trayA-dj1zhu0q/top.jpg",
    "supervised-j68lyogg/06-B-picked-clear-1-top.jpg",
    "nojudge-zga5ya90/09-A-picked-clear-1-top.jpg",
    "nojudge-wo2pzqzx/14-A-picked-clear-1-top.jpg",
    *(f"corner-3b_fzcqb/still-{n:03d}-top.png" for n in (6, 18, 23)),
    *(f"corner-wtyq9rn_/still-{n:03d}-top.png" for n in (10, 11, 12)),
)


def inputs(source):
    raw = (source / MANIFEST).read_bytes()
    if hashlib.sha256(raw).hexdigest() != ONE_MANIFEST:
        raise ValueError("작업대 기준 목록 불일치")
    manifest = json.loads(raw)
    for name, digest in manifest["sha256"].items():
        if hashlib.sha256((source / CELL / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"작업대 보정 파일 불일치 · {name}")
    layout = load_layouts(source / LAYOUT).get(manifest["camera"])
    if not layout or get_layout(layout)[0] != (1280, 720):
        raise ValueError("상단 카메라 설정 불일치")
    red = json.loads((source / STANDBY).read_text()).get("red", {})
    if not {"raw", "goals", "homing"} <= red.keys() or not ("stroke" in red or "guided" in red):
        raise ValueError("빨간 팔 대기 자세 또는 누름 기록 누락")
    return [LAYOUT, STANDBY, MANIFEST, *(CELL / name for name in manifest["sha256"]),
            *(CAMERA / name for name in FRAMES)]


def check(copy_from=None):
    source = copy_from.resolve() if copy_from else ROOT
    if not (source / MANIFEST).is_file():
        raise ValueError(f"{source / MANIFEST} 없음 · 같은 작업대의 원본 경로를 --copy-from으로 지정하세요.")
    files = inputs(source)
    missing = [str(p) for p in files if not (source / p).is_file()]
    if missing:
        raise ValueError("누락된 파일 · " + ", ".join(missing))
    if copy_from:
        for p in files:
            dest = ROOT / p
            if dest.resolve() != dest or (dest.exists() and dest.read_bytes() != (source / p).read_bytes()):
                raise ValueError(f"기존 파일 또는 링크를 덮어쓸 수 없어요 · {p}")
        for p in files:
            dest = ROOT / p
            if not dest.exists():
                dest.parent.mkdir(parents=True, exist_ok=True)
                with (source / p).open("rb") as src, dest.open("xb") as out:
                    shutil.copyfileobj(src, out)
    OverheadView()
    print(f"nojudge 설정과 상단 기준 자료 {len(files)}개 확인 · 장비 연결 및 동작 없음")
    print("LeRobot 모터 보정, ROS, 실제 장비 상태는 별도 확인이 필요합니다.")
