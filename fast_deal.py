"""Two-camera high-speed deals. The game and this runner send the same Lima source.

Importing the module does not access hardware. A live run uses a fresh directory,
waits for its own start.go after preflight and checks stop before every reply.
"""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import tempfile
from threading import Thread
from time import monotonic, sleep

import cv2 as cv
import numpy as np

import card_button as vision
from deal_verification import DealVision, inspect_supply
from halli_game import LimaDealer, PROJECT

CAMERA = PROJECT / "recordings/dealer-camera"
REFERENCES = CAMERA / "fast-reference"
ONE_CELL = CAMERA / "workcell-20261216"
ONE_MANIFEST = "e221a24aef93b5b689b58a66992ef1bd8e59ac1604514f350fd473f2738d5da6"


def batch_vision(size=(1280, 720)):
    if tuple(size) != (1280, 720):
        raise ValueError("고속 배분용 카메라 해상도 불일치")
    # 12/16 camera pixels for reading cards. This never changes a robot pose.
    return DealVision(CAMERA / "batch-profile.json", size)


def reference_alignment():
    # The frozen workcell and cover checks retain their 12/14 rail coordinates.
    camera = DealVision(CAMERA / "profile.json", (1280, 720))
    for key in ("anchor", "card_strip", "outlet"):
        camera.regions[key] = [n-d for n, d in zip(camera.regions[key], (6, 3, 6, 3))]
    camera.regions["slots"] = [[n-d for n, d in zip(box, (5, 2, 5, 2))]
                               for box in camera.regions["slots"]]
    return camera


def reference(name, size, directory=REFERENCES):
    image = cv.imread(str(directory / name))
    if image is None or image.shape != (*size, 3):
        raise ValueError(f"카메라 기준 사진 확인 실패 · {name}")
    return image


class OneCardVision(DealVision):
    """Fixed calibration for the supervised one-card run. Never learn from live input."""
    def __init__(self, over_feeder):
        super().__init__(ONE_CELL / "reader.json", (1280, 720))
        self.empty_strip = np.load(ONE_CELL / "empty.npy", allow_pickle=False)
        if self.empty_strip.shape != (76, 53, 3) or not np.isfinite(self.empty_strip).all():
            raise ValueError("공급기 출구 기준 데이터 오류")
        offset = self.dispenser_offset(over_feeder)
        if offset is None or super().slot_strip_evidence(over_feeder, offset) != ("clear", None):
            raise ValueError("인출 자세의 빈 출구를 확인할 수 없어요.")
        self.raised_strip = self.strip(over_feeder, offset)

    def strip(self, frame, offset):
        x, y, right, bottom = self.regions["card_strip"]
        dx, dy = offset
        return frame[y+dy:bottom+dy, x+dx:right+dx].astype(np.float32)

    def slot_strip_evidence(self, frame, offset):
        state, end = super().slot_strip_evidence(frame, offset)
        if state not in ("unknown", "very_short", "clear"):
            return state, end
        profile = self.slot_strip_profile(frame, offset)
        if profile is None or not all(profile[2]):
            return "unknown", None
        if max(profile[0]) > 0:
            return (state, end) if state != "clear" else ("unknown", None)
        # On this cover even an empty strip has a dark seam. Require uninterrupted
        # blue across the full exit, plus agreement with the measured empty strip.
        patch = self.strip(frame, offset)
        if patch.shape != self.empty_strip.shape:
            return "unknown", None
        blue = patch[:, :, 0]
        if (np.min(blue - patch[:, :, 2]) < 42 or blue.min() < 80
                or cv.blur(blue, (2, 5)).min() < 95):
            return "unknown", None
        # The raised-arm lighting sample is only corroboration for a positive
        # clear result. Never apply it to an ambiguous or short reading.
        references = (self.empty_strip, self.raised_strip) if state == "clear" else (self.empty_strip,)
        for sample in references:
            error = np.abs(patch - sample)
            if error.mean() <= 12 and cv.blur(error, (4, 6)).max() <= 38:
                return "clear", None
        return "unknown", None


def cover_contrast(top):
    patch = top[395:494, 100:176].astype(np.int16)
    return patch[:, :, 0] - patch[:, :, 2]


class BatchEvidence:
    """Read local feeder and card evidence. Scene comparison is for replay."""

    scene_failure = "작업대 영상 확인 실패"

    def __init__(self, *, single=False, overhead_only=False):
        self.single = single
        self.overhead_only = overhead_only
        if single:
            raw = (ONE_CELL / "manifest.json").read_bytes()
            if hashlib.sha256(raw).hexdigest() != ONE_MANIFEST:
                raise ValueError("한 장용 기준 목록이 변경됐어요.")
            self.manifest = json.loads(raw)
            for name, digest in self.manifest["sha256"].items():
                if hashlib.sha256((ONE_CELL / name).read_bytes()).hexdigest() != digest:
                    raise ValueError(f"한 장용 기준 파일이 변경됐어요 · {name}")
            self.lever = reference("stationary.png", (720, 1280), ONE_CELL)
            self.lift = reference("over-feeder.jpg", (720, 1280), ONE_CELL)
            self.camera = OneCardVision(self.lift)
            self.wall = reference("wall.png", (164, 344), ONE_CELL)[59:103, 136:234]
        else:
            self.camera = batch_vision()
            self.reference_camera = reference_alignment()
            self.lever = reference("lever-top.jpg", (720, 1280))
            self.lift = reference("lift-top.jpg", (720, 1280))
            self.lift[35:222, 615:746] = self.lever[35:222, 615:746]
        self.cover = cover_contrast(self.lever)
        if overhead_only:
            return
        self.held = reference("held-side.jpg", (480, 640))
        self.empty = reference("empty-jaws.jpg", (480, 640))
        self.card_patch = cv.cvtColor(self.held[141:224, 299:411], cv.COLOR_BGR2GRAY)

    def aligned(self, top):
        if top is None or not self.camera.aligned(top):
            return False
        if not self.single:
            return self.reference_camera.aligned(top)
        # Verify the rail and the tray separately against the same fixed scene.
        offsets = []
        for x, y, right, bottom in ((205, 400, 284, 485), self.tray_anchor):
            patch = self.lever[y:bottom, x:right]
            search = top[y-5:bottom+5, x-5:right+5]
            scores = cv.matchTemplate(search, patch, cv.TM_CCOEFF_NORMED)
            _, score, _, (a, b) = cv.minMaxLoc(scores)
            if not score >= .94 or max(abs(a-5), abs(b-5)) > 3:
                return False
            offsets.append((a, b))
        return max(abs(a-b) for a, b in zip(*offsets)) <= 2

    tray_anchor = (383, 315, 553, 414)

    @staticmethod
    def mount_delta(top, sample):
        # Estimate translation only on the fixed camera bracket and table
        # edge. Never resample live pixels or change the physical targets.
        region = np.s_[5:337, 10:365]
        try:
            score, shift = cv.findTransformECC(
                cv.cvtColor(sample[region], cv.COLOR_BGR2GRAY),
                cv.cvtColor(top[region], cv.COLOR_BGR2GRAY),
                np.eye(2, 3, dtype=np.float32), cv.MOTION_TRANSLATION,
                (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 20, .005))
        except cv.error:
            return None
        if not score >= .94 or not np.max(np.abs(shift[:, 2])) <= 3:
            return None
        return shift

    def scene_ok(self, top, lift=False):
        if not self.aligned(top):
            return False
        expected = self.lift if lift and not self.single else self.lever
        if self.single:
            shift = self.mount_delta(top, self.lift if lift else self.lever)
            if shift is None:
                return False
            # The mount and table in the 13:52 raised view are one pixel
            # above and left of the measured 14:43 stationary landmarks.
            table_shift = shift.copy()
            if lift:
                table_shift[:, 2] -= 1
            if np.max(np.abs(table_shift[:, 2])) > 3:
                return False
            expected = cv.warpAffine(self.lever, table_shift, (728, 710),
                                     flags=cv.INTER_LINEAR, borderMode=cv.BORDER_REPLICATE)
        changed = cv.absdiff(top[:710, :728], expected[:710, :728]).max(axis=2) > 48
        if self.single and lift:
            # The raised arm changes illumination over the fixed camera mount.
            # Use that region only from today's over-feeder observation. The
            # table, cables, slots and cover still use the 14:43 calibration.
            mount = cv.warpAffine(self.lift, shift, (365, 372),
                                  flags=cv.INTER_LINEAR, borderMode=cv.BORDER_REPLICATE)
            changed[:372, :365] = cv.absdiff(top[:372, :365], mount).max(axis=2) > 48
        changed[372:710, :322] = False
        changed[405:535, 420:516] = False
        changed[537:650, 440:532] = False
        changed[333:687, 518:728] = False
        return changed.sum() <= 2200

    def cover_in_place(self, top, side):
        if (top is None or side is None or side.shape != self.held.shape
                or self.camera.dispenser_offset(top) is None):
            return False
        # The upper left of the blue cover and its side wall stay outside the jaws.
        delta = np.abs(cover_contrast(top) - self.cover)
        wall = cv.absdiff(side[364:408, 376:474], self.held[364:408, 376:474])
        if self.single and cv.absdiff(side[364:408, 376:474], self.wall).mean() >= 20.0:
            return False
        return (delta > 55).mean() < .06 and wall.mean() < 20.0

    def lift_result(self, top, side, *, allow_retry):
        if not self.cover_in_place(top, side):
            return "unknown"
        reading, end = self.camera.pickup_observation(top)
        roi = cv.cvtColor(side[124:255, 282:428], cv.COLOR_BGR2GRAY)
        scores = cv.matchTemplate(roi, self.card_patch, cv.TM_CCOEFF_NORMED)
        _, score, _, (x, y) = cv.minMaxLoc(scores)
        if reading == "clear" and score > .84 and abs(x - 17) <= 8 and 10 <= y <= 36:
            return "clear"
        # Retry only with independent positive evidence of an empty gripper.
        if allow_retry and reading in ("short", "very_short", "angled_ready") and score < .8:
            matches = cv.matchTemplate(side[120:255, 280:430], self.empty[141:224, 299:411],
                                       cv.TM_CCOEFF_NORMED)
            _, empty_score, _, (x, y) = cv.minMaxLoc(matches)
            if empty_score > .92 and abs(x - 19) <= 5 and abs(y - 21) <= 5:
                return f"{reading}_{end}" if end else reading
        return "unknown"


def new_frames(source, seconds):
    start = stamp = monotonic()
    while monotonic() - start < seconds:
        if source:
            timestamp, frame = source[-1]
            if timestamp > stamp and 0 <= monotonic() - timestamp < .4:
                stamp = timestamp
                yield frame.copy()
        sleep(.02)


class BatchCamera:
    def __init__(self, folder, top, side, *, single=False, evidence=None):
        self.folder = folder
        self.top, self.side = top, side
        self.evidence = evidence if evidence is not None else BatchEvidence(single=single)
        self.seq = 0
        self.release = None
        self.capture = None

    def save(self, name, frame):
        if not cv.imwrite(str(self.folder / name), frame):
            raise OSError(f"영상 기록 실패 · {name}")

    def stopped(self):
        return (self.folder / "stop").exists()

    def fresh(self):
        overhead = getattr(self.evidence,"overhead_only",False) is True
        if not self.top or (not overhead and not self.side):
            return False
        # Camera threads can publish during the filesystem check. Sample time
        # last, so that neither timestamp can be newer than our comparison clock.
        top_time = self.top[-1][0]
        side_time = None if overhead else self.side[-1][0]
        if self.stopped():
            return False
        now = monotonic()
        return 0 <= now - top_time <= .35 and (overhead or 0 <= now - side_time <= .35)

    def check_scene(self, frame, lift=False):
        if self.stopped():
            raise RuntimeError("정지 요청")
        if not self.fresh():
            reason = "카메라 영상 지연"
        elif not self.evidence.cover_in_place(frame, self.side[-1][1] if self.side else None):
            reason = "공급기 덮개 위치 확인 실패"
        else:
            return
        (self.folder / "stop").touch()
        self.save("scene-change.jpg", frame)
        if self.side:
            self.save("scene-change-side.jpg", self.side[-1][1])
        raise RuntimeError(reason)

    def check_lift(self, nonce, tag):
        probe = "-probe-" in nonce
        start = last_top = monotonic()
        count, previous = 0, None
        for side in new_frames(self.side, 1.4):
            if not self.fresh():
                return "unknown"
            stamp, top = self.top[-1]
            if stamp <= last_top:
                continue
            last_top = stamp
            self.check_scene(top, lift=True)
            state = "stable" if probe else self.evidence.lift_result(
                top, side, allow_retry="-extracted-" in nonce)
            count = count + 1 if previous == state else 1
            previous = state
            if count >= (3 if probe else 4) and monotonic() - start >= .14 and state != "unknown":
                self.save(tag + "-top.jpg", top)
                self.save(tag + "-side.jpg", side)
                return state
        return "unknown"

    def inspect(self, nonce):
        if not self.fresh():
            return "unknown"
        tag = f"{self.seq:02d}-{nonce}"
        lift = any(stage in nonce for stage in ("-probe-", "-extracted-", "-picked-clear-"))
        if lift:
            try:
                state = self.check_lift(nonce, tag)
            except RuntimeError:
                if self.top and self.side:
                    self.save(tag + "-top.jpg", self.top[-1][1])
                    self.save(tag + "-side.jpg", self.side[-1][1])
                raise
        else:
            state = inspect_supply(self.top, self.evidence.camera, nonce,
                                   stopped=lambda: not self.fresh(), include_direction=True)
            self.save(tag + "-outlet.jpg", self.top[-1][1])
        self.check_scene(self.top[-1][1], lift)
        print("AUTO_OUTLET", self.seq, nonce, state, flush=True)
        if lift and state == "clear":
            self.capture = Thread(target=self.capture_release, args=(self.seq,), daemon=True)
            self.capture.start()
        return state if self.fresh() else "unknown"

    def capture_release(self, seq):
        start = stamp = monotonic()
        folder = self.folder / f"drop-{seq:02d}"
        folder.mkdir()
        while monotonic() - start < 5.3 and self.fresh():
            if self.top[-1][0] > stamp:
                stamp, frame = self.top[-1]
                elapsed = stamp - start
                if elapsed > 1.7:
                    cv.imwrite(str(folder / f"top-{round(elapsed * 1000):04d}.jpg"),
                               frame[295:720, 286:725], [cv.IMWRITE_JPEG_QUALITY, 96])
            sleep(.005)

    def line(self, line):
        print(line, flush=True)
        if line.startswith("HALLI_RELEASE "):
            self.release = line.split()[-1]

    def preflight(self):
        count = 0
        for top in new_frames(self.top, 1.1):
            self.check_scene(top)
            count += 1
        if count < 6 or self.inspect("A-preflight-1") != "clear":
            raise RuntimeError("공급기 출구와 카메라 확인 실패")
        if self.evidence.single and self.evidence.camera.slots(self.top[-1][1]) != (("empty", 0), ("empty", 0)):
            raise RuntimeError("한 장 배분 전 빈 받침대 확인 실패")
        self.preview()

    def preview(self):
        self.save("preflight-preview.jpg", self.top[-1][1])
        if self.side:
            self.save("preflight-side.jpg", self.side[-1][1])

    def wait_for_start(self):
        if next(new_frames(self.top, 8), None) is None or next(new_frames(self.side, 6), None) is None:
            raise RuntimeError("카메라 두 대의 새 영상이 필요해요.")
        self.preflight()
        print("WORKCELL_READY", self.folder, flush=True)
        preview = self.folder / "preview.request"
        last_request = None
        deadline = monotonic() + 180
        while not (self.folder / "start.go").exists():
            if monotonic() > deadline or not self.fresh():
                raise RuntimeError("시작 대기 종료")
            if preview.exists() and preview.stat().st_mtime_ns != last_request:
                last_request = preview.stat().st_mtime_ns
                self.preview()
            sleep(.08)
        self.preflight()


def record(folder, event, **details):
    line = json.dumps(dict(event=event, **details), ensure_ascii=False)
    with (folder / "results.jsonl").open("a") as out:
        out.write(line + "\n")
    print(line, flush=True)


def run_batch(camera, count):
    """One session, explicit finish only after all requested releases."""
    if count < 1 or not camera.fresh():
        raise RuntimeError("배분 시작 조건 불충족")
    dealer = LimaDealer(camera.inspect, camera.line, continuous=True)
    with dealer._start(*dealer._command("--fast-batch")) as robot:
        try:
            dealer._read_until(robot, "HALLI_READY")
            for seq in range(1, count + 1):
                camera.seq, camera.release = seq, None
                side = "AB"[seq % 2]  # Firmware B is the physical servo-side A lane.
                frame = next(new_frames(camera.top, 3), None)
                if frame is None:
                    raise RuntimeError("배분 전 새 화면 없음")
                camera.check_scene(frame)
                camera.save(f"before-{seq:02d}.jpg", frame)
                record(camera.folder, "START", number=seq, slot=side)
                started = monotonic()
                if not camera.fresh():
                    raise RuntimeError("배분 전 정지 또는 카메라 지연")
                robot.stdin.write(side + "\n")
                robot.stdin.flush()
                dealer._read_until(robot, f"HALLI_PLACED {side}")
                frame = next(new_frames(camera.top, 1), None)
                if camera.release != side or frame is None:
                    raise RuntimeError("해당 칸의 릴리즈 확인 실패")
                camera.check_scene(frame)
                camera.save(f"after-{seq:02d}.jpg", frame)
                camera.save(f"placed-{seq:02d}-side.jpg", camera.side[-1][1])
                record(camera.folder, "RELEASED", number=seq, slot=side,
                       seconds=round(monotonic()-started, 2), cards=camera.evidence.camera.slots(frame))
            if not camera.fresh():
                raise RuntimeError("정지 또는 카메라 지연")
            robot.stdin.write("FINISH\n")
            robot.stdin.flush()
            robot.stdin.close()
            dealer._read_until(robot, "HALLI_PARKED")
            if robot.wait() != 0:
                raise RuntimeError("딜러 종료 실패")
            record(camera.folder, "HOME")
        finally:
            # EOF during an inspection is an unknown result. EOF between
            # cards must never implicitly start the next deal or a HOME move.
            if not robot.stdin.closed:
                robot.stdin.close()
                for line in robot.stdout:
                    print(line.strip(), flush=True)


def main():
    parser = argparse.ArgumentParser(description="고속 배분 카메라 확인 및 배분 대기")
    parser.add_argument("--count", required=True, type=int)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("장수는 양수여야 합니다")
    name, layout = vision.select_camera(vision.load_layouts(PROJECT / "card-layout.json"))
    size, rate, _ = vision.get_layout(layout)
    side = next((s for s in vision.connected_cameras() if "RealSense" in s and "Depth" in s), None)
    if side is None or tuple(size) != (1280, 720):
        raise RuntimeError("두 카메라의 설정 확인 필요")
    folder = Path(tempfile.mkdtemp(prefix="fast-", dir=CAMERA))
    print("BATCH", folder, flush=True)
    with vision.camera_owner(), ExitStack() as stack:
        camera = BatchCamera(folder, stack.enter_context(vision.camera_frames(name, size, rate)),
                             stack.enter_context(vision.camera_frames(side, (640, 480), 30)),
                             single=args.count == 1)
        if camera.evidence.single:
            profile = camera.evidence.manifest
            if (name, side) != (profile["camera"], profile["side"]):
                raise RuntimeError("한 장 배분용 카메라가 변경됐어요.")
            record(folder, "CALIBRATION", profile=ONE_CELL.name, digest=ONE_MANIFEST)
        camera.wait_for_start()
        run_batch(camera, args.count)


if __name__ == "__main__":
    main()
