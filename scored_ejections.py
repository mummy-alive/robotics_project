"""Count only fresh Judge awards with an observed gate cycle. No I/O on import."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import mkdtemp
from threading import Event
from time import monotonic

import cv2 as cv
import card_button as vision
from fast_deal import BatchCamera, CAMERA, new_frames, record
from halli_game import LimaDealer, MatchButtons, PROJECT


EMPTY = (("empty", 0), ("empty", 0))
CALIBRATION = PROJECT / "recordings/gate-check/20261215-1901-calibration"


def start_check(resources, top, size, judge):
    side = next((name for name in vision.connected_cameras()
                 if "RealSense" in name and "Depth" in name), None)
    if side is None or tuple(size) != (1280, 720):
        raise RuntimeError("두산 공급기와 작업대의 카메라 설정을 확인해 주세요.")
    folder = Path(mkdtemp(prefix="scored-", dir=CAMERA))
    record(folder, "PREFLIGHT", game=judge.game_id, folder=str(folder))
    camera = BatchCamera(folder, top, resources.enter_context(vision.camera_frames(side, (640, 480), 30)))
    camera.wait_for_start()
    if camera.evidence.camera.slots(top[-1][1]) != EMPTY:
        raise RuntimeError("두 칸이 비어 있는지 확인할 수 없어요.")
    return camera


class GuardedDealer(LimaDealer):
    """Use the two-camera dealer protocol. Only explicit success requests parking."""
    def __init__(self, camera, judge):
        super().__init__(camera.inspect, camera.line, continuous=True)
        self.camera, self.judge = camera, judge

    def stationary_view(self):
        frame = next(new_frames(self.camera.top, 1), None)
        if frame is None:
            raise RuntimeError("새 작업대 영상이 없어요.")
        self.camera.check_scene(frame)
        return frame

    def guarded_press(self, press):
        def guarded():
            self.stationary_view()
            press()
            self.stationary_view()
        return guarded

    def wait_for_open(self, side, *, retry_staged=False):
        if side not in ("A", "B") or retry_staged:
            raise ValueError("판정 게임은 다음 슬롯에 한 장씩만 배분해요.")
        state = self.judge.call("games/" + self.judge.game_id)
        if state["gate"] is not None or state["review"] is not None:
            raise RuntimeError("이전 판정이 아직 완료되지 않았어요.")
        cam = self.camera
        self.stationary_view()
        if self._process is None:
            self._process = self._start(*self._command("--fast-batch"))
            self._read_until(self._process, "HALLI_READY")
        robot = self._process
        cam.seq += 1
        cam.release = None
        cam.save(f"before-{cam.seq:03d}.jpg", self.stationary_view())
        if not cam.fresh():
            raise RuntimeError("정지 요청 또는 카메라 지연")
        robot.stdin.write(side + "\n")
        robot.stdin.flush()
        self._read_until(robot, "HALLI_PLACED " + side)
        if cam.release != side:
            raise RuntimeError("카드 릴리즈 위치가 맞지 않아요.")
        cam.save(f"after-{cam.seq:03d}.jpg", self.stationary_view())
        record(cam.folder, "RELEASED", deal=cam.seq, slot=side)

    def finish(self):
        self.stationary_view()
        robot = self._process
        robot.stdin.write("FINISH\n")
        robot.stdin.flush()
        robot.stdin.close()
        self._read_until(robot, "HALLI_PARKED")
        if robot.wait() != 0:
            raise RuntimeError("두산 종료 실패")
        record(self.camera.folder, "HOME")

    def close(self):
        robot, self._process = self._process, None
        if robot is not None:
            with robot:
                if not robot.stdin.closed:
                    # The fast-batch guest pauses on EOF, including during inspection.
                    robot.stdin.close()
                    for line in robot.stdout:
                        print(line.strip(), flush=True)


class GateButtons(MatchButtons):
    """Only the game reader consumes serial replies, including angle acknowledgements."""
    def __init__(self, transport, ai_button):
        super().__init__(transport, ai_button)
        self.closed_command = Event()

    def read_line(self):
        while True:
            line = super().read_line()
            if line != "ANGLE 91":
                return line
            self.closed_command.set()

    def close_gate(self):
        self.closed_command.clear()
        self.send("SERVO 91")
        if not self.closed_command.wait(1.5):
            raise RuntimeError("게이트 닫힘 명령 응답이 없어요.")


def blade(frame):
    # Fixed overhead camera. This strip is on the moving wall beyond the cards.
    if frame is None:
        raise ValueError("게이트 기준 영상이 없어요.")
    if frame.shape == (720, 1280, 3):
        frame = frame[293:705, 355:650]
    if frame.shape != (412, 295, 3):
        raise ValueError("게이트 카메라 해상도 불일치")
    return cv.GaussianBlur(cv.cvtColor(frame, cv.COLOR_BGR2GRAY), (5, 5), 0)


class Ejections:
    def __init__(self, target, camera, buttons):
        if type(target) is not int or target < 1:
            raise ValueError("배출 목표는 양수여야 해요.")
        self.target, self.camera, self.buttons = target, camera, buttons
        self.done = []
        self.pending = None
        self.observed = False
        self.closed, self.opened, *self.partial = [
            blade(cv.imread(str(CALIBRATION / name)))
            for name in ("step-05-91-held.png", "02-05-held.png", "start.png",
                         "step-01-84-held.png", "step-02-86-held.png",
                         "step-03-88-held.png", "step-04-90-held.png")]

    def position(self, frame):
        image = blade(frame)
        # Register the fixed bracket for the gate readout only. This does not
        # modify the saved scene, calibration or robot coordinates.
        scores = cv.matchTemplate(image[344:400, 67:238], self.closed[352:392, 75:230],
                                  cv.TM_CCOEFF_NORMED)
        _, score, _, (dx, dy) = cv.minMaxLoc(scores)
        if score < .85:
            return "unknown"
        x, y = dx - 8, dy - 8
        patch = image[110+y:334+y, 184+x:221+x]
        closed, opened = (cv.absdiff(patch, ref[110:334, 184:221]).mean()
                          for ref in (self.closed, self.opened))
        if closed < 10 and opened > 20:
            edge = image[250+y:339+y, 153+x:184+x]
            full, *partial = (cv.absdiff(edge, ref[250:339, 153:184]).mean()
                              for ref in (self.closed, *self.partial))
            if full < 5 and full + .3 < min(partial):
                return "closed"
        if opened < 10 and closed > 20:
            return "open"
        return "unknown"

    def stable(self, position, cards, seconds, name):
        start = monotonic()
        count = 0
        for frame in new_frames(self.camera.top, seconds):
            self.camera.check_scene(frame)
            # Do not infer closure from the serial acknowledgement. Allow travel time.
            if position == "closed" and cards == EMPTY and monotonic() - start < .5:
                continue
            matches = (self.position(frame) == position and
                       (cards is None or self.camera.evidence.camera.slots(frame) == cards))
            count = count + 1 if matches else 0
            if count >= 3:
                self.camera.save(f"gate-{self.pending or 0:03d}-{name}.png", frame)
                return
        raise RuntimeError(f"게이트 또는 카드 상태 확인 실패 · {name}")

    def prepare(self):
        self.camera.check_scene(self.camera.top[-1][1])
        if self.camera.evidence.camera.slots(self.camera.top[-1][1]) != EMPTY:
            raise RuntimeError("시작 전 빈 트레이 두 칸이 확인되지 않았어요.")
        self.buttons.close_gate()
        self.stable("closed", EMPTY, 3, "initial")

    def before(self, cards, sequence):
        if (self.pending is not None or len(self.done) >= self.target or
                type(sequence) is not int or sequence <= (self.done[-1] if self.done else 0)
                or not cards or len(cards) != 2 or tuple(cards) == EMPTY
                or any(shape == "unknown" for shape, _ in cards)):
            raise RuntimeError("새 배출에 맞는 카드 또는 판정 번호가 없어요.")
        self.pending = sequence
        self.stable("closed", tuple(cards), 2, "loaded")

    def observe(self, dump):
        if self.pending is None or self.observed:
            raise RuntimeError("새 득점에 대한 게이트 요청이 없어요.")
        self.camera.check_scene(self.camera.top[-1][1])
        with ThreadPoolExecutor(max_workers=1) as pool:
            opened = pool.submit(self.stable, "open", None, 2, "open")
            start = monotonic()
            dump()  # Waits for the board's DONE with the existing timeout.
            if monotonic() - start < 2.4:
                raise RuntimeError("게이트 완료 신호가 너무 일찍 도착했어요.")
            self.camera.check_scene(self.camera.top[-1][1])
            # The current MCU returns to 91° itself. Verify closure visually below.
            opened.result()
        self.stable("closed", EMPTY, 3, "cleared")
        self.observed = True

    def confirm(self, state):
        if (not self.observed or self.pending is None or state["last_gate"] != self.pending
                or state["gate"] is not None or state["review"] is not None):
            raise RuntimeError("Judge의 배출 완료 기록과 현장 확인이 일치하지 않아요.")
        self.done.append(self.pending)
        self.pending, self.observed = None, False
        record(self.camera.folder, "SCORED_EJECTION", count=len(self.done), target=self.target,
               claim_seq=self.done[-1], scores=state["scores"])
        return len(self.done) == self.target
