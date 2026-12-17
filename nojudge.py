"""Local red-arm play with an ESP32 switch-operated gate. No Judge or scoring."""
from contextlib import contextmanager
from pathlib import Path
import json
import subprocess
from time import monotonic, sleep

import cv2 as cv
import numpy as np

import card_button as vision
from deal_verification import DealCheck, DealVision
from fast_deal import BatchCamera, CAMERA, new_frames, record
from halli_game import LimaDealer
from tray_view import OverheadView
from corner_feedback import lid_gap
from outlet_tilt import matches_upper_corner, measure_edge, select_pose
from lima_deal_one import (FAST_JOINT_SPEEDS, FAST_ROTATION_DEG_S, LEVEL_UPPER,
                           OUTLET_END_SIGN, pose_index, validate_poses)


def button(board, wait=0.0, *, receive=None):
    """Coalesce presses received during one deal. Ignore all other serial data."""
    end = monotonic() + wait
    while board.in_waiting or monotonic() < end:
        line = board.read_until(size=128).strip()
        if line and receive is not None:
            receive(line)
        if line in (b"B1", b"B2"):
            return line.decode("ascii")
        if monotonic() >= end and not board.in_waiting:
            break
    return None


@contextmanager
def switches(port, folder=None):
    import serial
    owners = subprocess.run(["/usr/sbin/lsof", "-t", port, port.replace("/cu.", "/tty.")],
                            capture_output=True, text=True, check=False)
    if owners.stdout.strip():
        raise RuntimeError(f"ESP32 포트 사용 중 · {port} · Arduino IDE 시리얼 모니터 등 연결된 앱을 확인하세요")
    board = serial.Serial(baudrate=115200, timeout=.08, write_timeout=.5, exclusive=True)
    board.port = port
    board.dtr = board.rts = False
    def startup_line(line):
        if folder is not None:
            record(folder,"ESP_START_RX",text=line.decode("ascii",errors="replace"))
    if folder is not None:
        record(folder,"ESP_OPEN",port=port)
    with board:
        sleep(2.6)
        if button(board,receive=startup_line):
            raise RuntimeError("시작 전 버튼 입력 감지")
        board.reset_input_buffer()
        yield board


def blade_change(before, frame):
    # The open blade spans this region, as can cards after ejection.
    roi = (slice(408, 623), slice(539, 576))
    return float(cv.absdiff(before[roi], frame[roi]).mean())


def blade_edge(frame):
    """Fraction of the sloping closed gate rim visible in each tray."""
    gray = cv.cvtColor(frame[415:621,480:556],cv.COLOR_BGR2GRAY).astype("float32")
    rows = np.r_[8:103,149:198]
    x = np.rint(24 + .132*(rows+7)).astype(int)
    band = gray[rows[:,None],x[:,None]+np.arange(-5,9)]
    good = (band[:,:-4].max(axis=1)-np.median(band[:,-4:],axis=1)>14)
    return tuple(float(np.mean(section)) for section in (good[:95],good[95:]))


def actuate(board, wire, camera):
    """Called only when both arms are clear. Never synthesize a button."""
    if wire not in ("B1", "B2"):
        return False
    if not camera.fresh():
        raise RuntimeError("게이트 동작 전 영상 지연 또는 정지 요청")
    key = f"gate-{camera.seq:02d}"
    before = camera.top[-1][1]
    camera.save(key+"-before.jpg", before)
    record(camera.folder, "SWITCH", n=camera.seq, wire=wire)
    board.reset_input_buffer()
    start = monotonic()
    board.write(b"DUMP\n")
    board.flush()
    record(camera.folder,"ESP_TX",n=camera.seq,command="DUMP")
    opened = None
    while monotonic()-start < 4.2:
        line = board.read_until(size=128).strip()
        elapsed = monotonic()-start
        stamp, frame = camera.top[-1]
        if .8 <= stamp - start < 1.9:
            opened = frame
        if line == b"DONE":
            if elapsed < 2.4:
                raise RuntimeError("이른 DONE 응답")
            break
    else:
        raise RuntimeError("게이트 DONE 응답 없음")
    # GPIO32 halligalli_mcu owns the whole 5° -> 91° cycle. DONE is a timer,
    # not position feedback. Never send a second servo command on completion.
    record(camera.folder, "ESP_RX", n=camera.seq, text="DONE", seconds=round(elapsed, 2))
    if opened is None:
        raise RuntimeError("게이트 열림 영상 누락")
    camera.save(key+"-open.jpg", opened)
    change = blade_change(before, opened)
    closed_edge,open_edge = blade_edge(before),blade_edge(opened)
    after = None
    # Allow the wall to settle, returning as soon as the original view is restored.
    for after in new_frames(camera.top, 1.55):
        residual = blade_change(before, after)
        returned_edge = blade_edge(after)
        if min(returned_edge)>.85:
            break
    if after is None:
        raise RuntimeError("게이트 복귀 영상 누락")
    camera.save(key+"-after.jpg", after)
    verified = (change>20 and min(closed_edge)>.85 and max(open_edge)<.1
                and min(returned_edge)>.85)
    record(camera.folder, "GATE_DONE" if verified else "GATE_UNVERIFIED",
           n=camera.seq, wire=wire, seconds=round(elapsed,2),
           change=round(change,2), residual=round(residual,2),
           rim=[closed_edge,open_edge,returned_edge])
    board.reset_input_buffer()
    if not verified:
        raise RuntimeError("게이트 개폐 영상 확인 필요")
    return True


def respond(board, result, tap, camera):
    wire = button(board)
    if not wire and result.get("decision") == "press":
        tap()
        wire = button(board, .5)
        if not wire:
            record(camera.folder, "NO_SWITCH", n=camera.seq)
    return actuate(board, wire, camera)


class RecordingCamera(BatchCamera):
    tilt_poses = ()

    def line(self, line):
        if not line.startswith("HALLI_CORNER_TRACE "):
            return super().line(line)
        try:
            trace = json.loads(line.split(" ",1)[1])
            with (self.folder/"corner-force.jsonl").open("a") as out:
                out.write(json.dumps(dict(n=self.seq,host_received_s=monotonic(),**trace),
                                     allow_nan=False)+"\n")
        except (OSError,ValueError,TypeError) as exc:
            print(f"모서리 힘 기록 실패 · {exc}",flush=True)

    def supply_reading(self, frame, side, *, resume_descent=False):
        camera = self.evidence.camera
        kind,end = camera.pickup_observation(frame)
        state = f"{kind}_{end}" if end else kind
        if state not in OUTLET_END_SIGN:
            if resume_descent:
                return self.evidence.supply(frame,side,allow_tip_occlusion=True)
            reading = self.evidence.supply(frame,side)
            if reading == "unknown" and self.evidence.cover_in_place(frame):
                offset = camera.dispenser_offset(frame)
                if offset is not None and DealVision.slot_strip_evidence(camera, frame, offset)[0] == "very_short":
                    # The basic reader sees a card in the slit. The local
                    # reader requires exposed width before offering a grasp.
                    return "needs_correction"
            return reading
        edge = measure_edge(camera,frame,end)
        index = select_pose(self.tilt_poses, state, edge)
        record(self.folder,"TILT",n=self.seq,state=state,edge=edge,index=index,
               base_y_deg=None if index is None else self.tilt_poses[index]["base_y_deg"])
        if index is not None:
            return f"tilt_{index}"
        if self.tilt_poses:
            # No taught match. Do not press again on a submerged end.
            return "angled_"+end
        # At 28.75 degrees this exact trajectory lifted the lid with the card.
        # Keep automatic leveling tied to the demonstrated starting geometry.
        if not resume_descent and matches_upper_corner(state,edge):
            return LEVEL_UPPER
        return state

    def settled_outlet(self, frame, tag):
        """A single ambiguous frame after the lever is not a new feed request."""
        state = self.supply_reading(frame,None)
        if state != "unknown":
            return frame,state
        self.save(tag+"-ambiguous.png",frame)
        previous = None
        for current in new_frames(self.top,1.):
            self.check_scene(current)
            candidate = self.supply_reading(current,None)
            can_read_empty = tag=="preflight" or "-before-" in tag
            if candidate == previous and candidate!="unknown" and (can_read_empty or candidate!="clear"):
                return current,candidate
            # Two agreeing reads of a barely exposed card can be separated
            # by an unreadable frame. Keep waiting for a readable frame.
            if candidate != "unknown" or previous not in ("short", "very_short", "needs_correction"):
                previous = candidate
        return frame,state

    def check_lift(self, nonce, tag):
        if "-center-picked-clear-" in nonce:
            return self.corner_inspect("held",tag)
        frame = self.frame(lift=True)
        if "-probe-" in nonce:
            self.save(tag+"-top.jpg", frame)
            return "stable"
        state = self.evidence.lift_result(frame, allow_retry=False)
        if state=="unknown":
            self.save(tag+"-ambiguous.png",frame)
            hits = 0
            for current in new_frames(self.top,1.):
                self.check_scene(current,lift=True)
                if self.evidence.lift_result(current,allow_retry=False)=="clear":
                    hits += 1
                    if hits==2:
                        frame,state = current,"clear"
                        break
                else:
                    hits = 0
        self.save(tag+"-top.jpg", frame)
        return state

    def capture_release(self, seq):
        folder = self.folder / f"drop-{seq:02d}"
        folder.mkdir()
        start = monotonic()
        last = start
        while self.seq == seq and self.fresh() and monotonic()-start < 16 and self.release is None:
            stamp,img = self.top[-1]
            if stamp>last and stamp-start>.8:
                last = stamp
                self.save(f"{folder.name}/top-{round((stamp-start)*1000):05d}.jpg",img[300:,290:715])
            sleep(.004)

    def corner_inspect(self, stage, tag):
        # Only frames newer than the waypoint request can advance a pickup.
        start = monotonic()
        for top in new_frames(self.top,1.):
            if not self.fresh():
                continue
            self.check_scene(top,lift=True)
            ok = self.evidence.corner_result(stage,top)
            if ok or monotonic()-start>.65:
                self.save(tag+"-top.jpg",top)
                record(self.folder,"CORNER",n=self.seq,stage=stage,ok=ok,rim_px=lid_gap(top))
                if ok and self.fresh():
                    return "clear" if stage == "held" else "stable"
                break
        return "unknown"

    def inspect(self, nonce):
        if "-corner-" in nonce:
            stage = nonce.split("-corner-",1)[1].rsplit("-",1)[0]
            return self.corner_inspect(stage,f"{self.seq:02d}-{nonce}")
        if any(stage in nonce for stage in ("-probe-", "-picked-clear-", "-extracted-")):
            return super().inspect(nonce)
        resumed = "-resume-descent-" in nonce
        if resumed:
            frame, _ = self.resume_descent_frame()
            result = "grippable"
        else:
            frame,result = self.settled_outlet(self.frame(),f"{self.seq:02d}-{nonce}")
        self.save(f"{self.seq:02d}-{nonce}-outlet.jpg", frame)
        if result==LEVEL_UPPER or result in OUTLET_END_SIGN:
            # JPEG compression can change the peak width by a pixel.
            self.save(f"{self.seq:02d}-{nonce}-edge.png",frame)
        record(self.folder, "OUTLET", n=self.seq, stage=nonce, state=result)
        return result

    def resume_descent_frame(self):
        for frame in new_frames(self.top, 1.3):
            if self.evidence.camera.dispenser_offset(frame) is None:
                continue
            self.check_scene(frame)
            side = self.side[-1][1] if self.side else None
            if self.supply_reading(frame, side, resume_descent=True) == "grippable":
                return frame, side
        raise RuntimeError("하강을 이어갈 공급 카드의 노출 상태를 확인하지 못했어요.")

    def frame(self, lift=False):
        for image in new_frames(self.top, 1):
            if self.evidence.camera.dispenser_offset(image) is not None:
                self.check_scene(image, lift=lift)
                return image
        raise RuntimeError("공급기 위치가 보이는 새 영상 없음")


def run_batch(camera, board, tap, args):
    dealer = LimaDealer(camera.inspect, camera.line, continuous=True)
    cmd = dealer._command("--fast-batch")
    # Connect only to the live isolated M0609 driver.
    idx = cmd.index("-lc") + 1
    cmd[idx] = cmd[idx].replace("exec python3", "export ROS_DOMAIN_ID=76 && exec python3")
    if args.from_open_a:
        cmd.append("--from-open-a")
    if args.reach_10mm:
        cmd.append("--reach-10mm")
    if args.staged:
        cmd.append("--staged")
    if getattr(args,"b_pitch_trial",False):
        if (board is not None or tap is not None or args.count != 1 or args.first != "B"
                or args.next_card != 1 or not args.reach_10mm or args.from_open_a):
            raise ValueError("두산 단독 B칸 한 장만 시험 가능")
        cmd.append("--b-pitch-trial")
    held = getattr(args, "finish_held_b", False)
    resume_held = getattr(args, "resume_held", False)
    resume_descent = getattr(args, "resume_descent", False)
    resume_corner = getattr(args, "resume_corner", False)
    if resume_corner:
        if (held or resume_descent or resume_held or args.staged or args.from_open_a
                or not args.reach_10mm or getattr(args,"tilt_profile",None)):
            raise ValueError("모서리 하강 재개 설정 불일치")
        cmd.append("--resume-corner")
    if getattr(args, "b_pitch_3deg", False):
        if not args.reach_10mm or held or args.from_open_a or getattr(args, "b_pitch_trial", False):
            raise ValueError("B칸 +3°는 Y+10mm 연속 배분에서만 사용 가능합니다")
        cmd.append("--b-pitch-3deg")
    if held:
        cmd.append("--finish-held-b")
    if resume_held:
        if held or resume_descent or args.staged or args.from_open_a or not args.reach_10mm:
            raise ValueError("기존 카드의 재개 순번과 시작 위치를 확인하세요")
        code = "AB"[(args.next_card-1 + int(args.first=="A")) % 2]
        cmd.extend(("--resume-held", code))
    if resume_descent:
        if held or args.staged or args.from_open_a or not args.reach_10mm:
            raise ValueError("기존 카드의 하강 재개 설정을 확인하세요")
        cmd.append("--resume-descent")
    cmd.append("--nojudge")
    if getattr(args,"tilt_profile",None):
        cmd.extend(["--tilt-poses",json.dumps(camera.tilt_poses,allow_nan=False)])
    with dealer._start(*cmd) as proc:
        def send(request):
            if not camera.fresh():
                raise RuntimeError("정지 또는 카메라 지연")
            proc.stdin.write(request+"\n")
            proc.stdin.flush()
        try:
            if args.from_open_a:
                dealer._read_until(proc,"AT_LOWER")
                camera.frame()
                send("RETURN")
            dealer._read_until(proc,"HALLI_READY")
            # Zero is the previous batch's held card, outside the new count.
            for seq in range(0 if held else args.next_card,args.count+1):
                slot = (seq-1 + int(args.first=="A")) % 2
                code = "AB"[slot]
                camera.seq, camera.release = seq, None
                before = camera.frame()
                camera.save(f"before-{seq:02d}.jpg", before)
                # Feed and extraction are verified by the fast-deal protocol.
                check = DealCheck(camera.evidence.camera,before,slot,require_outlet=False)
                record(camera.folder,"BEGIN",n=seq,physical="BA"[slot])
                if (held and seq == 0) or (resume_held and seq == args.next_card):
                    if held and code != "A":
                        raise RuntimeError("기존 카드의 목적지는 B칸이어야 합니다")
                    send("HELD "+code)
                elif resume_descent and seq == args.next_card:
                    send("DESCEND "+code)
                elif resume_corner and seq == args.next_card:
                    send("CORNER "+code)
                else:
                    send("PICK "+code if args.staged and seq == args.next_card else code)
                dealer._read_until(proc, "HALLI_PLACED "+code)
                if camera.release != code:
                    raise RuntimeError("릴리즈 칸 불일치")
                record(camera.folder,"PLACED",n=seq,physical="BA"[slot])
                after = [camera.frame() for _ in range(3)]
                camera.save(f"after-{seq:02d}.jpg", after[-1])
                outcome = check.result(after)
                record(camera.folder,"RELEASE",n=seq,read=camera.evidence.camera.slots(after[-1]),
                       result=outcome)
                if board is not None:
                    respond(board,outcome,tap,camera)
            send("FINISH")
            dealer._read_until(proc,"HALLI_PARKED")
            if proc.wait() != 0:
                raise RuntimeError("딜러 종료 실패")
            record(camera.folder,"HOME")
        finally:
            if not proc.stdin.closed:
                proc.stdin.close()
            for line in proc.stdout:
                print(line.strip(),flush=True)


def play(args):
    import tempfile
    import button_motion as robot
    import paired_button_action as red
    poses = validate_poses(json.loads(args.tilt_profile.read_text())) if args.tilt_profile else ()
    dest = Path(tempfile.mkdtemp(prefix="nojudge-",dir=CAMERA))
    print(dest,flush=True)
    name,layout = vision.select_camera(vision.load_layouts(args.layout))
    size,rate,_ = vision.get_layout(layout)
    evidence = OverheadView()
    if name != evidence.manifest["camera"]:
        raise RuntimeError("카메라 불일치")
    device = robot.find_arm(robot.ARMS["red"])
    profile = red.load()["red"]
    with robot.motion.open_bus(device["port"]) as bus, vision.camera_owner(), \
            vision.camera_frames(name,size,rate) as top, switches(args.port,dest) as board:
        def ready():
            red.check_device(bus,device,robot.ARMS["red"],profile)
            red.check_standby(bus,profile)
            red.check_motors(bus,"red")
        def tap():
            ready()
            if not camera.fresh():
                raise RuntimeError("버튼 누름 전 정지 또는 영상 지연")
            record(dest,"RED_START",n=camera.seq)
            message = red.press(bus,"red",profile,monotonic())
            ready()
            record(dest,"RED_RETURN",n=camera.seq,message=str(message))
        ready()
        camera = RecordingCamera(dest,top,None,single=True,evidence=evidence)
        camera.tilt_poses = poses
        camera.seq = args.next_card
        sleep(1)
        if getattr(args,"resume_corner",False):
            image = camera.frame(lift=True)
            camera.save("preflight-preview.jpg",image)
            if evidence.corner_result("approach",image):
                outlet = LEVEL_UPPER
            elif evidence.corner_result("free",image):
                outlet = "flat"
            else:
                raise RuntimeError("모서리 정렬 재개 전 카드 위치 불일치")
        elif args.resume_descent:
            image, _ = camera.resume_descent_frame()
            camera.save("preflight-preview.jpg", image)
            outlet = "grippable"
        else:
            image = camera.frame()
            camera.preview()
            image,outlet = camera.settled_outlet(image,"preflight")
        record(dest,"VIEW",slots=evidence.camera.slots(image),outlet=outlet)
        if not args.resume_descent and not getattr(args,"resume_corner",False) and not (args.staged and pose_index(outlet) is not None) and outlet not in (
                ("grippable", "short", "very_short", "angled_ready_upper",
                 "angled_ready_lower", LEVEL_UPPER) if args.staged
                else ("clear", "short", "very_short", "needs_correction")):
            raise RuntimeError("공급기 확인 필요")
        if not args.check_only:
            if args.finish_held_b or args.resume_held:
                if (evidence.lift_result(image,allow_retry=False) != "clear"
                        and not (args.resume_held and evidence.centered_lift(image))):
                    raise RuntimeError("기존 카드 집힘 확인 필요")
                if args.resume_held:
                    record(dest,"RESUME_LIFT",n=args.next_card)
                else:
                    record(dest,"RESUME_LIFT",n=0,previous=9)
            if args.close_gate:
                camera.save("gate-start-before.jpg",image)
                vision.close_gate(board,91)
                record(dest,"GATE_ACK",angle=91)
                sleep(.55)
                camera.save("gate-start-after.jpg",camera.frame())
            record(dest,"NOJUDGE_READY",first=args.first,count=args.count,red=device["port"],port=args.port,camera=name,
                   requested_joint_deg_s=FAST_JOINT_SPEEDS, approach_rotation_deg_s=FAST_ROTATION_DEG_S,
                   b_pitch_deg=3 if getattr(args,"b_pitch_3deg",False) else 0, reach_10mm=args.reach_10mm)
            run_batch(camera,board,tap,args)
