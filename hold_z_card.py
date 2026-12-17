"""Run one explicitly supervised upper-corner test using the overhead camera."""
import json
from pathlib import Path
from statistics import median
import sys
import tempfile
from time import sleep

import card_button as camera_io
import cv2 as cv
from corner_feedback import lid_gap
from fast_deal import CAMERA, new_frames, record
from halli_game import LimaDealer
from lima_deal_one import LEVEL_UPPER
from nojudge import RecordingCamera
from outlet_tilt import measure_edge
from tray_view import OverheadView


class HoldZCamera(RecordingCamera):
    initial_gap = None

    def line(self, line):
        if line.startswith("HALLI_HOLDZ_"):
            event, _, details = line.partition(" ")
            record(self.folder,event.removeprefix("HALLI_"),details=details)
        else:
            super().line(line)

    def inspect(self, nonce):
        stage,_ = nonce.removeprefix("A-corner-holdz-").rsplit("-",1)
        frames = []
        expected = 5 if stage in ("start","resume","held") else 3
        if stage in ("resume","held"):
            sample_dir = "holdz-pause-owqcy9ae" if stage=="resume" else "holdz-recheck-4qs6mo30"
            sample = cv.imread(str(CAMERA/sample_dir/"frame-4.png"))
            if sample is None:
                return "unknown"
            patch = sample[483:653,94:238]
        for frame in new_frames(self.top,1.4):
            if not self.fresh():
                break
            gap = lid_gap(frame)
            if gap is None or not self.evidence.cover_in_place(frame):
                continue
            if stage=="start":
                state,end = self.evidence.camera.pickup_observation(frame)
                edge = measure_edge(self.evidence.camera,frame,end)
                if (state,end)!=("angled","upper") or edge is None or not (
                        .99<=edge["slope"]<=1.07 and 30<=edge["peak_row"]<=35
                        and 25<=edge["width_px"]<=28):
                    continue
            elif stage in ("resume","held"):
                score = cv.minMaxLoc(cv.matchTemplate(frame[479:657,90:242],patch,
                                                       cv.TM_CCOEFF_NORMED))[1]
                if score<.97:
                    continue
            frames.append((gap,frame))
            if len(frames)>=expected:
                break
        if len(frames)<expected:
            record(self.folder,"HOLD_Z_VIEW",stage=stage,ok=False,frames=len(frames))
            return "unknown"
        gap = median(g for g,_ in frames)
        if stage in ("start","resume"):
            self.initial_gap = gap
        elif stage=="held":
            # Reference before the card was gripped. Do not reset as the lid moves.
            self.initial_gap = 34.
        # Monitor the lid relative to the rail before every bounded move.
        ok = self.initial_gap is not None and abs(gap-self.initial_gap)<=2
        self.save(nonce+".png",frames[-1][1])
        record(self.folder,"HOLD_Z_VIEW",stage=stage,ok=ok,rim_px=gap,baseline_px=self.initial_gap)
        return "stable" if ok else "unknown"


def staged_upper(edge):
    # Trial only. Bracket the hand demo and the current setup, excluding the
    # much steeper lid-snag case. No conversion from image degrees to joints.
    return bool(edge and .69<=edge["slope"]<=.93 and 15<=edge["peak_row"]<=31
                and 22<=edge["width_px"]<=27 and edge["fit_px"]<=.7
                and 32<=edge["rows"]<=50)


class AdaptiveCamera(RecordingCamera):
    initial_gap = None

    def line(self, line):
        if line.startswith("HALLI_ADAPTIVE_LOAD "):
            record(self.folder,"ADAPTIVE_LOAD",**json.loads(line.split(" ",1)[1]))
        elif line=="HALLI_ADAPTIVE_LEVEL":
            record(self.folder,"ADAPTIVE_LEVEL")
        elif line=="HALLI_ADAPTIVE_UNCONFIRMED":
            record(self.folder,"ADAPTIVE_UNCONFIRMED")
        else:
            super().line(line)

    def inspect(self, nonce):
        stage = nonce.removeprefix("A-corner-adaptive-").rsplit("-",1)[0]
        if stage not in ("start","entry","above","approach","open","closed","press","turn","confirm"):
            return "unknown"
        gaps,level = [],[]
        for frame in new_frames(self.top,1.4):
            if not self.fresh():
                break
            gap = lid_gap(frame)
            edge = None
            ok = gap is not None and self.evidence.cover_in_place(frame)
            if stage=="start":
                edge = measure_edge(self.evidence.camera,frame,"upper")
                ok = ok and self.evidence.supply(frame)=="angled_upper" and staged_upper(edge)
            else:
                ok = ok and self.initial_gap is not None and abs(gap-self.initial_gap)<=2
            if stage=="turn":
                edge = measure_edge(self.evidence.camera,frame,"upper")
                level.append(bool(edge and edge["front_est_deg"] is not None
                                  and abs(edge["front_est_deg"])<=5
                                  and self.evidence.corner_result("free",frame)))
            if not ok:
                if stage=="start":
                    gaps.clear()
                    continue
                self.save(nonce+"-invalid.png",frame)
                record(self.folder,"ADAPTIVE_VIEW",stage=nonce,ok=False,rim_px=gap)
                return "unknown"
            gaps.append(gap)
            if len(gaps)==(5 if stage=="start" else 3):
                if stage=="start":
                    self.initial_gap = median(gaps)
                valid = all(abs(x-self.initial_gap)<=2 for x in gaps)
                flat = stage=="turn" and all(level)
                self.save(nonce+".png",frame)
                record(self.folder,"ADAPTIVE_VIEW",stage=nonce,ok=valid,rim_px=gaps,
                       baseline_px=self.initial_gap,edge=edge,level=flat)
                if not valid or not self.fresh():
                    return "unknown"
                return LEVEL_UPPER if flat else "stable"
        record(self.folder,"ADAPTIVE_VIEW",stage=nonce,ok=False,frames=len(gaps))
        return "unknown"


def run(*, resume_approach=False, resume_grasp=False, adaptive=False):
    if adaptive and (resume_approach or resume_grasp):
        raise ValueError("새 모서리 시험은 HOME에서만 시작")
    folder = Path(tempfile.mkdtemp(prefix="adaptive-trial-" if adaptive else "holdz-trial-",dir=CAMERA))
    print(folder,flush=True)
    evidence = OverheadView()
    name,layout = camera_io.select_camera(camera_io.load_layouts(Path("card-layout.json")))
    if name!=evidence.manifest["camera"]:
        raise RuntimeError("상단 카메라 불일치")
    size,rate,_ = camera_io.get_layout(layout)
    with camera_io.camera_owner(), camera_io.camera_frames(name,size,rate) as top:
        sleep(2.5)
        camera_type = AdaptiveCamera if adaptive else HoldZCamera
        cam = camera_type(folder,top,None,single=True,evidence=evidence)
        cam.seq = 10
        dealer = LimaDealer(cam.inspect,cam.line,continuous=True)
        command = dealer._command("--fast-batch")
        command[command.index("-lc")+1] = command[command.index("-lc")+1].replace(
            "exec python3","export ROS_DOMAIN_ID=76 && exec python3")
        flags = ["--nojudge","--adaptive-card" if adaptive else "--hold-z-trial"]
        if resume_approach:
            flags.append("--hold-z-resume")
        if resume_grasp:
            flags.append("--hold-z-held")
        with dealer._start(*command,*flags) as robot:
            dealer._read_until(robot)


if __name__=="__main__":
    if sys.argv[1:] not in ([],["--resume-approach"],["--resume-grasp"],["--adaptive"]):
        raise SystemExit("usage: hold_z_card.py [--resume-approach | --resume-grasp | --adaptive]")
    run(resume_approach="--resume-approach" in sys.argv, resume_grasp="--resume-grasp" in sys.argv,
        adaptive="--adaptive" in sys.argv)
