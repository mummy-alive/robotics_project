"""Fixed-camera evidence for a single deal. All coordinates belong to the camera profile."""

from collections import Counter
import json
from itertools import permutations
from pathlib import Path
from time import monotonic, sleep

import cv2
import numpy as np

from card_button import shape_of_contour


VISIBLE_OUTLET = ("grippable", "short", "very_short", "angled", "angled_ready")
OUTLET_LABELS = {
    "grippable": "잘 튀어나옴 · 바로 집기",
    "short": "조금 튀어나옴 · 레버 보정",
    "very_short": "매우 조금 튀어나옴 · 레버 보정",
    "angled": "카드가 기울어짐 · 레버 보정",
    "angled_ready": "한쪽 끝이 충분히 튀어나옴 · 기울여 집기",
    "clear": "출구 비어 있음",
}


def crop(frame, box):
    x, y, right, bottom = box
    return frame[y:bottom, x:right]


def distance(a, b):
    return float(cv2.absdiff(a, b).mean())


def red_contrast(image):
    b, g, r = cv2.split(image.astype(np.float32))
    return np.maximum(r - np.maximum(b, g), 0)


class DealVision:
    def __init__(self, profile, size):
        path = Path(profile)
        self.regions = json.loads(path.read_text())
        self.size = tuple(size)

        def reference(name):
            image = cv2.imread(str(path.parent / (name + ".png")))
            if image is None:
                raise ValueError(f"Missing dealer camera reference: {name}")
            return image

        self.anchor = reference("anchor")
        self.anchor_red = red_contrast(self.anchor)
        self.outlet_empty = reference("outlet-empty")
        self.outlet_fed = [reference("feed"), reference("Bfeed")]
        self.empty = [reference("slot-A"), reference("slot-B")]

    def dispenser_offset(self, frame):
        if frame.shape[1::-1] != self.size:
            return None
        x, y, right, bottom = self.regions["anchor"]
        margin = 3
        left, top = max(0, x - margin), max(0, y - margin)
        area = frame[top:bottom + margin, left:right + margin]
        scores = cv2.matchTemplate(area, self.anchor, cv2.TM_CCOEFF_NORMED)
        _, score, _, (dx, dy) = cv2.minMaxLoc(scores)
        h, w = self.anchor.shape[:2]
        if score >= .94 and distance(area[dy:dy+h, dx:dx+w], self.anchor) <= 13:
            return left + dx - x, top + dy - y
        # The rail can be in shadow when the arm is beside the dispenser.
        # Compare the same rail geometry using color contrast in that case.
        color = red_contrast(area)
        scores = cv2.matchTemplate(color, self.anchor_red, cv2.TM_CCORR_NORMED)
        _, score, _, (dx, dy) = cv2.minMaxLoc(scores)
        if score >= .97:
            return left + dx - x, top + dy - y
        return None

    def aligned(self, frame):
        return self.dispenser_offset(frame) is not None

    def outlet_patch(self, frame, offset=None):
        if offset is None:
            offset = self.dispenser_offset(frame)
        if offset is None:
            return None
        dx, dy = offset
        x, y, right, bottom = self.regions["outlet"]
        return frame[y+dy:bottom+dy, x+dx:right+dx]

    def outlet(self, frame):
        offset = self.dispenser_offset(frame)
        if offset is None:
            return "unknown"
        reading = self._outlet_state(self.outlet_patch(frame, offset))
        if reading != "unknown":
            return reading
        reading, _ = self.slot_strip_evidence(frame, offset)
        return "visible" if reading in VISIBLE_OUTLET else reading

    def slot_strip_profile(self, frame, offset):
        """Measure all five bands in order, including the far end of the card."""
        box = self.regions.get("card_strip")
        if box is None:
            return None
        dx, dy = offset
        x, y, right, bottom = box
        margin = 8
        strip = frame[y+dy:bottom+dy, x+dx-margin:right+dx+margin].astype(np.int16)
        if strip.shape[:2] != (bottom-y, right-x+2*margin) or bottom-y < 76 or right-x < 50:
            return None
        widths, slot_contrast, valid = [], [], []
        for row, centre in ((2, 23), (17, 27), (37, 34), (57, 40), (73, 45)):
            band = strip[row-2:row+3].mean(axis=0)
            contrast = band[:, 0] - band[:, 2]
            blue = contrast[margin:-margin]
            # A fully exposed card can reach the edge of the measurement
            # strip. Sample the surrounding cover to confirm the background.
            left = max(np.median(blue[:4]), np.median(contrast[:margin]))
            right = max(np.median(blue[-4:]), np.median(contrast[-margin:]))
            background = min(left, right)
            valid.append(background >= 65)
            edges = np.diff(np.pad((blue < 42).astype(np.int8), 1))
            starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
            widths.append(int((ends - starts).max(initial=0)))
            slot_contrast.append(float(blue[centre-4:centre+5].min() / max(background, 1)))
        return widths, slot_contrast, valid

    def slot_strip_evidence(self, frame, offset):
        profile = self.slot_strip_profile(frame, offset)
        if profile is None:
            return "unknown", None
        widths, slot_contrast, valid = profile
        if not all(valid) or max(widths) > 30:
            return "unknown", None
        # At the edge of the registration window, the short card from
        # deal 18 can look like [4, 4, 5, 8, 8]. Correct it before grasping.
        if 4 <= min(widths) and max(widths) <= 12 and max(widths) - min(widths) <= 4:
            return "short", None
        for end, ordered in (("upper", widths), ("lower", widths[::-1])):
            high, low = min(ordered[:2]), max(ordered[-2:])
            # A wedge can peak in the middle. A missing tip (deal 19)
            # needs correction, even when four bands look wide enough.
            if high >= 4 and ordered[-1] <= 2 and high - ordered[-1] >= 4:
                return "angled", end
            if high >= 4 and high - low >= 4 and low <= .6 * high:
                return ("angled_ready" if high >= 7 else "angled"), end
        if min(widths) >= 10 and max(widths) - min(widths) <= 5 and np.median(widths) >= 13:
            return "grippable", None
        if max(widths) <= 12 and sum(4 <= width <= 12 for width in widths) >= 3:
            return "short", None
        if max(widths) <= 6 and sum(value < .62 for value in slot_contrast) >= 2:
            return "very_short", None
        if max(widths) <= 3 and min(slot_contrast) >= .72:
            return "clear", None
        return "unknown", None

    def _outlet_state(self, patch):
        empty = distance(patch, self.outlet_empty)
        fed = min(distance(patch, ref) for ref in self.outlet_fed)
        if empty <= 12 and fed - empty >= 6:
            return "clear"
        if fed <= 16 and empty - fed >= 8:
            return "visible"
        # A slight lateral shift of the exposed card moves both high-contrast
        # edges. Match the interior without changing the physical pick window.
        if empty - fed >= 8:
            inset = 2
            interior = patch[inset:-inset, inset:-inset]
            ref = self.outlet_fed[0]
            scores = cv2.matchTemplate(ref, interior, cv2.TM_SQDIFF_NORMED)
            x, y = cv2.minMaxLoc(scores)[2]
            h, w = interior.shape[:2]
            if distance(interior, ref[y:y+h, x:x+w]) <= 14:
                return "visible"
        return "unknown"

    def pickup_evidence(self, frame):
        """Check whether a visible card is far enough out for a pick."""
        return self.pickup_observation(frame)[0]

    def pickup_observation(self, frame):
        """Return the existing pickup state and the protruding end when visible."""
        offset = self.dispenser_offset(frame)
        if offset is None:
            return "unknown", None
        if "card_strip" in self.regions:
            return self.slot_strip_evidence(frame, offset)
        return self.tip_evidence(self.outlet_patch(frame, offset)), None

    def tip_evidence(self, patch):
        outlet = self._outlet_state(patch)
        mask = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY) < 65
        # Fixed outlet coordinates in the current Innomaker calibration.
        # The background and dispenser rail remain visible above row 16.
        tip = mask[16:48, :36]
        rows, cols = np.where(tip)
        if outlet == "clear" and np.count_nonzero(tip[7:]) <= 3:
            return "clear"
        if len(rows) < 30:
            return "unknown"
        deep = cv2.cvtColor(self.outlet_fed[0], cv2.COLOR_BGR2GRAY)[16:48, :36] < 65
        # Require one contiguous, tapering tip, with similar tip position, width
        # and silhouette to the confirmed pick. A short protrusion is ambiguous.
        binary = cv2.morphologyEx(tip.astype("uint8"), cv2.MORPH_CLOSE, np.ones((3,3), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(binary)
        parts = [r for r in stats[1:n] if r[cv2.CC_STAT_AREA] >= 8]
        if len(parts) != 1:
            return "unknown"
        overlap = (tip & deep).sum() / max(1, (tip | deep).sum())
        last = rows.max()
        end_x = np.median(cols[rows >= last - 2])
        widths = tip.sum(axis=1)
        if (outlet == "visible" and overlap >= .60 and 20 <= last <= 27 and 18 <= end_x <= 29
                and 10 <= widths[7] <= 21 and 3 <= widths[17] <= 12):
            return "grippable"
        # A single taper under the outlet, matching the reference card but
        # outside its pick window. Multiple edges or a blocked view abstain.
        near_card = min(distance(patch, ref) for ref in self.outlet_fed)
        if (near_card <= 27 and distance(patch, self.outlet_empty) > near_card + 6
                and 8 <= last <= 28 and 15 <= end_x <= 32
                and 5 <= widths[2] <= 25 and widths[2] >= widths[last-2] + 4
                and widths[last-2] <= 8 and np.all(widths[2:last-1] > 0)
                and np.max(np.diff(widths[2:last-1])) <= 4):
            return "angled"
        return "unknown"

    def slots(self, frame):
        if not self.aligned(frame):
            return (("unknown", 0), ("unknown", 0))
        return tuple(self.read_slot_at(frame, box, ref)
                     for box, ref in zip(self.regions["slots"], self.empty, strict=True))

    def read_slot_at(self, frame, box, empty):
        patch = crop(frame, box)
        reading = self.read_slot(patch, empty)
        if reading[0] != "unknown":
            return reading
        # The tray can shift a few pixels relative to the fixed camera anchor.
        # Only recover an empty reading when the complete empty tray matches.
        x, y, right, bottom = box
        margin = 4
        area = frame[max(0, y-margin):bottom+margin, max(0, x-margin):right+margin]
        scores = cv2.matchTemplate(area, empty, cv2.TM_CCOEFF_NORMED)
        _, score, _, (dx, dy) = cv2.minMaxLoc(scores)
        if score >= .90:
            h, w = empty.shape[:2]
            candidate = area[dy:dy+h, dx:dx+w]
            if self.read_slot(candidate, empty) == ("empty", 0):
                return ("empty", 0)
        return reading

    @staticmethod
    def clipped_fifth(patch, objects, shapes, colors):
        # The five-circle card uses a pentagonal layout. Recover a fifth
        # *observed* ink fragment only when the four other centres predict it.
        if len(objects) != 4 or shapes.count("circle") < 2:
            return None
        if not all(103 <= h <= 125 for h in colors):
            return None
        boxes = [cv2.boundingRect(c) for c in objects]
        if any(not .68 <= w / h <= 1.5 for _, _, w, h in boxes):
            return None
        centres = np.array([(x+(w-1)/2, y+(h-1)/2) for x,y,w,h in boxes])
        angles = np.arange(5)*2*np.pi/5
        template = np.column_stack((np.cos(angles), np.sin(angles), np.ones(5)))
        inv = np.linalg.pinv(template[:4])
        dark = np.uint8(patch.max(axis=2) < 108)*255
        contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        fragments = []
        for c in contours:
            x,y,w,h = cv2.boundingRect(c)
            if not (5 <= cv2.contourArea(c) <= 48 and 2 <= w <= 9 and 6 <= h <= 17):
                continue
            centre = np.array([x+(w-1)/2,y+(h-1)/2])
            if np.linalg.norm(centres-centre, axis=1).min() > 10:
                fragments.append(centre)
        for order in permutations(range(4)):
            points = centres[list(order)]
            transform = inv @ points
            if np.linalg.norm(template[:4] @ transform - points, axis=1).max() > 2.3:
                continue
            radii = np.linalg.svd(transform[:2], compute_uv=False)
            if not (12 <= min(radii) <= max(radii) <= 32 and max(radii)/min(radii) <= 1.8):
                continue
            predicted = template[4] @ transform
            near = [f for f in fragments if np.linalg.norm(f-predicted) <= 7]
            if len(near) == 1:
                return ("circle", 5)
            # A missing fifth at the rail cannot be distinguished from occlusion.
            if predicted[0] >= patch.shape[1] - 18:
                return ("unknown", 0)
        return None

    @staticmethod
    def read_slot(patch, empty):
        # The fixed white tray tracks small global exposure/white-balance shifts.
        offset = np.median(patch.astype(np.int16) - empty, axis=(0,1))
        adjusted = np.clip(empty.astype(np.int16) + np.clip(offset, -13, 13), 0, 255).astype(np.uint8)
        delta = cv2.absdiff(patch, adjusted).max(axis=2)
        if delta.mean() < 8 and (delta > 24).mean() < .04:
            return ("empty", 0)
        hue, saturation, value = cv2.split(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV))
        if (value < 95).mean() > .30:
            return ("unknown", 0)
        mask = np.uint8((saturation > 50) & (value < 190)) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        objects = [c for c in contours if cv2.contourArea(c) >= 12]
        if not 1 <= len(objects) <= 5:
            return ("unknown", 0)
        def partial(c):
            w,h = cv2.boundingRect(c)[2:]
            return cv2.contourArea(c) < 22 or (len(objects) == 5 and w <= 8 and h <= 16
                                               and cv2.contourArea(c) < 42)

        fragments = [c for c in objects if partial(c)]
        if fragments and (len(fragments) != 1 or len(objects) != 5):
            return ("unknown", 0)
        objects = [c for c in objects if not partial(c)]
        shapes = []
        colors = []
        for contour in objects:
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)
            if (not 22 <= area <= 320 or min(x, y) == 0
                    or x + w >= patch.shape[1] or y + h >= patch.shape[0]):
                return ("unknown", 0)
            shape = shape_of_contour(contour)
            short, long = sorted(cv2.minAreaRect(contour)[1])
            if short >= 1 and long / short > 4 and area / (short * long) > .52:
                shape = "bar"
            shapes.append(shape)
            stencil = cv2.drawContours(np.zeros_like(hue), [contour], -1, 255, -1)
            colors.append(int(np.median(hue[stencil > 0])))
        # A clipped symbol may have uncertain geometry. Only count it with a
        # strict majority of recognizable peers and matching ink throughout.
        recovered = DealVision.clipped_fifth(patch, objects, shapes, colors)
        if recovered is not None:
            return recovered
        if fragments:
            return ("unknown", 0)
        votes = Counter(s for s in shapes if s != "unknown")
        if len(votes) != 1 or max(votes.values()) <= len(objects) / 2:
            return ("unknown", 0)
        if any(min(abs(h - colors[0]), 180 - abs(h - colors[0])) > 10 for h in colors):
            return ("unknown", 0)
        return (next(iter(votes)), len(objects))


class DealCheck:
    def __init__(self, camera, before, side, require_outlet=True, allow_staged_card=False):
        self.camera = camera
        self.side = side
        self.before = before.copy()
        self.feed_frames = 0
        self.feed_seen = False
        self.require_outlet = require_outlet
        if not camera.aligned(before) or (require_outlet and camera.outlet(before) != "clear"
                and not (allow_staged_card and camera.pickup_evidence(before) in VISIBLE_OUTLET)):
            raise ValueError("배분 전 기준 화면 또는 빈 공급기 출구를 확인할 수 없어요.")

    def see_feed(self, frame):
        self.feed_frames = self.feed_frames + 1 if self.camera.outlet(frame) == "visible" else 0
        self.feed_seen |= self.feed_frames >= 2

    def result(self, frames):
        result = {"feed_visible": self.feed_seen, "slot": "AB"[self.side], "decision": "review"}
        if self.require_outlet and not self.feed_seen:
            return dict(result, reason="공급기에서 카드가 나온 연속 프레임 부족")
        if len(frames) < 3 or any(not self.camera.aligned(f) for f in frames):
            return dict(result, reason="카메라 정렬 또는 후속 프레임 부족")
        if self.require_outlet and any(self.camera.outlet(f) != "clear" for f in frames):
            return dict(result, reason="공급기 출구가 비었는지 불확실")
        box = self.camera.regions["slots"][self.side]
        before = crop(self.before, box)
        for frame in frames:
            delta = cv2.absdiff(before, crop(frame, box)).max(axis=2)
            if (delta > 22).mean() < .045:
                return dict(result, reason="대상 슬롯에 새 카드가 놓인 변화 부족")
        pairs = [self.camera.slots(frame) for frame in frames]
        if any(pair != pairs[0] for pair in pairs):
            return dict(result, reason="연속 프레임 판독 불일치", frame_reads=pairs)
        pair = pairs[0]
        result["cards"] = pair
        if any(shape == "unknown" for shape, _ in pair) or pair[self.side][0] == "empty":
            return dict(result, reason="카드 앞면 또는 기호 수 판독 불가")
        other = 1 - self.side
        if self.camera.slots(self.before)[other] != pair[other]:
            return dict(result, reason="상대 슬롯도 변했거나 이전 상태 불명")
        totals = Counter()
        for shape, count in pair:
            if shape != "empty":
                totals[shape] += count
        return dict(result, placed=True, totals=dict(totals),
                    decision="press" if 5 in totals.values() else "hold")


def inspect_supply(latest, verifier, nonce, stopped=lambda: False, report=print, *, include_direction=False):
    """Classify fresh post-arrival frames; never reuse an earlier attempt."""
    start = last = monotonic()
    previous, run = None, 0
    while monotonic() - start < 3.5 and not stopped():
        sleep(.025)
        if not latest:
            continue
        stamp, frame = latest[-1]
        if stamp <= last or not 0 <= monotonic() - stamp <= .35:
            continue
        observation = verifier.pickup_observation(frame)
        reading, end = observation
        run = run + 1 if observation == previous and stamp-last <= .4 else 1
        previous, last = observation, stamp
        if run >= (4 if reading == "very_short" else 3) and reading != "unknown":
            if reading == "clear" and "-after-" in nonce and stamp-start < 1.25:
                continue
            direction = {"upper": " · 화면 위쪽 돌출", "lower": " · 화면 아래쪽 돌출"}.get(end, "")
            label = OUTLET_LABELS[reading]
            if "-staged-" in nonce or "-extracted-" in nonce:
                label = label.split(" · ", 1)[0]
            if reading == "short" and "-corrected-" in nonce:
                label = "보정 후에도 짧음 · 직접 집기"
            offset = verifier.dispenser_offset(frame)
            profile = verifier.slot_strip_profile(frame, offset) if offset is not None else None
            detail = f" · 폭 {profile[0]}px · 오프셋 {offset}" if profile else ""
            report(f"공급기 {nonce} · {label}{direction}{detail}")
            if include_direction and end is not None:
                return f"{reading}_{end}"
            return reading
    report(f"공급기 {nonce} · 위치 불확실 또는 종료 요청")
    return "unknown"
