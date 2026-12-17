"""Dec 17 front-facing RealSense. No hardware I/O or changes to TCP targets."""
import cv2 as cv
import numpy as np

from fast_deal import BatchEvidence, CAMERA, OneCardVision, reference
from deal_verification import DealVision
from outlet_tilt import flat_outlet


class OutletView(OneCardVision):
    def __init__(self, raised, empty):
        super().__init__(raised)
        self.closed_strip = self.strip(empty, self.dispenser_offset(empty))

    def slot_strip_evidence(self, frame, offset):
        result = super().slot_strip_evidence(frame, offset)
        if result[0] != "unknown":
            return result
        # Lighting changed with the removal of the camera over the slot.
        # Confirm the entire blue seam against the newly exposed empty outlet.
        if DealVision.slot_strip_evidence(self, frame, offset)[0] != "clear":
            return result
        strip = self.strip(frame, offset)
        delta = abs(strip - self.closed_strip)
        if ((strip[:, :, 0] - strip[:, :, 2]).min() > 42 and
                delta.mean() <= 12 and cv.blur(delta, (4, 6)).max() <= 38):
            return "clear", None
        return result


def cover_chroma(top):
    cover = top[395:494, 100:176].astype(np.float32)
    return (cover[:, :, 0] - cover[:, :, 2]) / (1 + cover.max(axis=2))


class TrayView(BatchEvidence):
    """Check fixture alignment, the feeder cover, and card pickup evidence."""

    scene_failure = "공급기 또는 트레이 위치 확인 실패"

    def __init__(self):
        super().__init__(single=True)
        path = CAMERA / "trayA-dj1zhu0q"
        self.table = reference("top.jpg", (720, 1280), path)
        self.camera = OutletView(self.lift, self.table)
        self.cover = cover_chroma(self.table)
        self.front = reference("side.jpg", (480, 640), path)
        lifted = reference("06-B-picked-clear-1-top.jpg", (720, 1280), CAMERA / "supervised-j68lyogg")
        self.silhouette = lifted[536:622, 124:180].copy()
        # Second verified grasp with the other edge higher than the original.
        nine = CAMERA / "nojudge-zga5ya90"
        self.other_edge = reference("09-A-picked-clear-1-top.jpg", (720, 1280), nine)[536:622,124:180].copy()
        self.front_held = reference("09-A-picked-clear-1-side.jpg", (480, 640), nine)[132:206,324:457].copy()

    def cover_in_place(self, top, side):
        if (top is None or side is None or side.shape != self.front.shape
                or self.camera.dispenser_offset(top) is None):
            return False
        # Front face below the slot, away from the moving fingers.
        face = np.s_[375:442, 328:514]
        # Normalized correlation compares the cover pattern across exposures.
        similarity = cv.matchTemplate(side[face], self.front[face], cv.TM_CCOEFF_NORMED)[0, 0]
        return ((abs(cover_chroma(top)-self.cover) > .25).mean() < .06 and
                similarity >= .90)

    def scene_ok(self, top, lift=False):
        return self.aligned(top)

    def held_match(self, top):
        scores = cv.matchTemplate(top[510:650,109:202], self.silhouette, cv.TM_CCOEFF_NORMED)
        _, score, _, (x, y) = cv.minMaxLoc(scores)
        return score, x-15, y-26

    def supply(self, top, side, *, allow_tip_occlusion=False):
        """Read one stationary frame. Resolve a wide taper using the front edge."""
        c = self.camera
        state, end = c.pickup_observation(top)
        if state != "unknown":
            return f"{state}_{end}" if end else state
        offset = c.dispenser_offset(top)
        if offset is None or not self.cover_in_place(top, side):
            return "unknown"
        widths, _, valid = c.slot_strip_profile(top, offset)
        # Both ends are fully exposed even if the top projection tapers.
        # Confirm the top edge across the actual gripper column in front.
        # At a stopped descent the jaw can shade the last blue margin.
        visible_margins = all(valid) or (allow_tip_occlusion and all(valid[:-1]))
        if visible_margins and 14 <= min(widths) <= max(widths) <= 22:
            gray = cv.medianBlur(cv.cvtColor(side[270:316,330:419], cv.COLOR_BGR2GRAY), 5)
            above = np.median(gray[3:9], axis=0)
            below = np.median(gray[27:40], axis=0)
            if np.mean((above > 135) & (below < 120)) > .9:
                return "grippable"
        return "unknown"

    def lift_result(self, top, side, *, allow_retry):
        if not self.cover_in_place(top, side) or self.camera.pickup_observation(top)[0] != "clear":
            return "unknown"
        score, dx, dy = self.held_match(top)
        if score > .84 and max(abs(dx),abs(dy)) <= 8:
            return "clear"
        # Require both projections for this second silhouette. The front
        # camera sees the entire held card, including both bottom corners.
        for image,patch,x0,y0 in ((top[510:650,109:202],self.other_edge,15,26),
                                  (side[117:221,309:472],self.front_held,15,15)):
            _,score,_,(x,y) = cv.minMaxLoc(cv.matchTemplate(image,patch,cv.TM_CCOEFF_NORMED))
            if not (score > .84 and max(abs(x-x0),abs(y-y0)) <= 8):
                return "unknown"
        return "clear"

    def centered_lift(self, top, side):
        """Evidence at X -17, Z 179. Check the clear slit and both card projections."""
        if (not self.cover_in_place(top,side) or
                self.camera.pickup_observation(top)[0] != "clear"):
            return False
        # The card silhouette is between two stretches of white table.
        gray = cv.cvtColor(top,cv.COLOR_BGR2GRAY)
        if not (np.median(gray[580:606,137:152]) < 55 and
                np.median(gray[580:606,103:118]) > 130 and
                np.median(gray[580:606,171:188]) > 130):
            return False
        # Lower edge in front spans both sides of the closed jaws.
        front = cv.medianBlur(cv.cvtColor(side,cv.COLOR_BGR2GRAY),5).astype(np.float32)
        delta = front[172:188,330:452] - front[179:195,330:452]
        y = delta.argmax(axis=0)+175
        good = (delta.max(axis=0)>18) & (y>=179) & (y<=190)
        return bool(good[:42].mean()>.55 and good[-42:].mean()>.55 and
                    np.median(front[115:132,380:400]) < 48)

    def corner_result(self, stage, top, side):
        """Evaluate a specific stopped phase, using the December front camera pose."""
        if not self.cover_in_place(top,side):
            return False
        if stage in ("approach","turn"):
            from corner_record import front_edge
            edge = front_edge(side)
            if stage == "approach":
                return bool(edge and 20 <= edge["angle_deg"] <= 24 and edge["support"]>=65
                            and 337 <= edge["x_range"][0] <= 345
                            and 293 <= edge["intercept"]+380*np.tan(np.radians(edge["angle_deg"])) <= 299)
            return bool(edge and 8 <= edge["angle_deg"] <= 16 and edge["support"]>=45
                        and 299 <= edge["intercept"]+380*np.tan(np.radians(edge["angle_deg"])) <= 310)
        b,_,r = cv.split(cv.medianBlur(side,5).astype(np.float32))
        contrast = b-r
        def band(row,x):
            return float(np.median(contrast[row:row+7,x:x+30]))
        if stage == "raised":
            return (band(230,330)<-15 and band(247,330)>12 and band(247,415)>7
                    and band(254,415)>7)
        # Both exposed ends must cross the expected top edge. While the left
        # corner is pinched the left jaw masks the first few columns.
        if stage not in ("level","free") or not (
                band(254,415)<5 and band(266,415)>9 and band(275,415)>9
                and np.median(contrast[267:279,360:388])>12):
            return False
        if stage == "level":
            return True
        return bool(band(254,330)<-15 and band(266,330)>12 and
                    band(275,330)>12 and flat_outlet(self.camera,top))


class OverheadView(TrayView):
    """Innomaker-only evidence for nojudge, including the unobstructed tray wall."""
    # Exclude cards passing behind the wall. Retain the same rail/anchor tolerances.
    tray_anchor = (388,315,518,410)

    def __init__(self):
        BatchEvidence.__init__(self,single=True,overhead_only=True)
        table = reference("top.jpg",(720,1280),CAMERA/"trayA-dj1zhu0q")
        self.cover = cover_chroma(table)
        self.camera = OutletView(self.lift,table)
        self.silhouette = reference("06-B-picked-clear-1-top.jpg",(720,1280),
                                    CAMERA/"supervised-j68lyogg")[536:622,124:180].copy()
        self.other_edge = reference("09-A-picked-clear-1-top.jpg",(720,1280),
                                    CAMERA/"nojudge-zga5ya90")[536:622,124:180].copy()
        # A brighter face after reloading can reduce grayscale correlation.
        # Match just the card and the fingertips, away from the dispenser.
        self.bright_held = reference("14-A-picked-clear-1-top.jpg",(720,1280),
                                      CAMERA/"nojudge-wo2pzqzx")[581:639,123:196].copy()
        self.phases = {}
        for stage,n in (("approach",6),("turn",18),("level",23),("raised",10),
                        ("out",11),("held",12)):
            folder = "corner-wtyq9rn_" if stage in ("raised","out","held") else "corner-3b_fzcqb"
            top = reference(f"still-{n:03d}-top.png",(720,1280),CAMERA/folder)
            self.phases[stage] = self._slit(top)[4:-4,4:-4].copy()

    def _slit(self,top):
        x,y = self.camera.dispenser_offset(top)
        crop = top[478+y:610+y,125+x:236+x].astype(np.float32)
        return cv.GaussianBlur(crop[:,:,0]-crop[:,:,2],(3,3),.8)

    def cover_in_place(self,top,side=None):
        return bool(top is not None and self.camera.dispenser_offset(top) is not None
                    and (abs(cover_chroma(top)-self.cover)>.25).mean()<.06)

    def supply(self,top,side=None,*,allow_tip_occlusion=False):
        state,end = self.camera.pickup_observation(top)
        if state!="unknown":
            return f"{state}_{end}" if end else state
        if not self.cover_in_place(top):
            return "unknown"
        widths,_,valid = self.camera.slot_strip_profile(top,self.camera.dispenser_offset(top))
        # Both tips and the central band are exposed, even on a tapered card.
        if ((all(valid) or (allow_tip_occlusion and all(valid[:-1])))
                and 14<=min(widths)<=max(widths)<=22 and max(widths)-min(widths)<=7):
            return "grippable"
        return "unknown"

    def corner_result(self,stage,top,side=None):
        if not self.cover_in_place(top):
            return False
        if stage=="free":
            return flat_outlet(self.camera,top)
        if stage not in self.phases:
            return False
        # During occlusion the slit projection confirms the expected stage,
        # not an angle. Measure flatness only after the jaw is out of the way.
        score = cv.minMaxLoc(cv.matchTemplate(self._slit(top),self.phases[stage],
                                             cv.TM_CCOEFF_NORMED))[1]
        if stage=="out":
            widths,_,valid = self.camera.slot_strip_profile(top,self.camera.dispenser_offset(top))
            return score>=.95 and all(valid[:3]) and max(widths[:3])<=3
        if stage=="held":
            return score>=.95 and self.camera.pickup_observation(top)[0]=="clear"
        return score >= (.95 if stage=="approach" else .98)

    def centered_lift(self,top,side=None):
        return self.corner_result("held",top)

    def lift_result(self,top,side=None,*,allow_retry=False):
        if not self.cover_in_place(top) or self.camera.pickup_observation(top)[0]!="clear":
            return "unknown"
        for ref in (self.silhouette,self.other_edge):
            scores = cv.matchTemplate(top[510:650,109:202],ref,cv.TM_CCOEFF_NORMED)
            _,score,_,(x,y) = cv.minMaxLoc(scores)
            if score>.84 and max(abs(x-15),abs(y-26))<=8:
                return "clear"
        region = top[576:644,118:201]
        m = cv.matchTemplate(region,self.bright_held,cv.TM_CCOEFF_NORMED)
        _,score,_,(x,y) = cv.minMaxLoc(m)
        if (score>=.93 and max(abs(x-5),abs(y-5))<=4 and
                np.median(top[586:605,108:123])>130 and np.median(top[586:605,185:212])>130
                and np.median(top[586:605,145:164])<115):
            return "clear"
        return "unknown"


def a_card_edges(side):
    """Projected edge coordinates at the A release pose, in pixels only."""
    if side.shape != (480, 640, 3):
        return None
    gray = cv.medianBlur(cv.cvtColor(side, cv.COLOR_BGR2GRAY), 5)
    edges = []
    for row in (*range(216,223), *range(241,248)):
        mask = gray[row,320:436] < 43
        transitions = np.diff(np.pad(mask.astype(np.int8), 1))
        for x, end in zip(np.flatnonzero(transitions==1), np.flatnonzero(transitions==-1)):
            if 0 < x and end < len(mask) and 66 <= end-x <= 82:
                edges.append((x+320, end+319))
    if len(edges) < 8:
        return None
    left, right = np.median(edges,axis=0)
    return dict(left_px=float(left), right_px=float(right), mid_px=float((left+right)/2))
