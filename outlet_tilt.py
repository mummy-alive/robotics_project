"""Single overhead frame -> projected card edge. No device or robot access."""
import math

import cv2 as cv
import numpy as np


def measure_edge(camera, top, end=None):
    """Estimate the upper edge slope in the registered feeder crop.

    The oblique view projects height onto both image axes. The left boundary
    includes a short side AND the long edge. Split them at the widest row.
    """
    if top is None or top.shape != (720, 1280, 3):
        return None
    offset = camera.dispenser_offset(top)
    if offset is None:
        return None
    box = camera.regions.get("card_strip")
    if tuple(box or ()) != (172, 491, 225, 567):
        return None
    x, y = box[0]+offset[0], box[1]+offset[1]
    crop = top[y-16:y+80, x-14:x+65].astype(np.float32)
    if crop.shape != (96,79,3):
        return None
    contrast = cv.GaussianBlur(crop[:,:,0]-crop[:,:,2], (3,3), .8)
    count, labels, stats, _ = cv.connectedComponentsWithStats((contrast < 42).astype(np.uint8))
    if count < 2:
        return None
    mask = labels == (1 + stats[1:,cv.CC_STAT_AREA].argmax())
    rows = np.flatnonzero(mask.sum(axis=1) >= 4)
    if len(rows)<35 or np.any(np.diff(rows)!=1):
        return None
    left = mask[rows].argmax(axis=1) - 14
    right = 64 - mask[rows,::-1].argmax(axis=1)
    width = right-left+1
    if np.any(width != mask[rows].sum(axis=1)):
        return None
    rows = rows-16
    # The right edge lies on the fixed outlet. Its observed slope is ~0.30.
    rail_error = right - (.30*rows+21.5)
    if np.median(np.abs(rail_error)) > 2:
        return None
    peak = int(width.argmax())
    use = rows < rows[peak]-1 if end == "lower" else rows > rows[peak]+1
    if use.sum() < 24:
        return None
    m,b = np.polyfit(rows[use],left[use],1)
    residual = float(np.std(left[use]-m*rows[use]-b))
    if residual > 1 or not math.isfinite(m):
        return None
    # Oblique projection m=(a+b*t)/(1-c*t), t=tan(front image angle).
    # Fixed Dec 17 view. Never send the front-image estimate as a base rotation.
    angle = None
    if end != "lower" and .335 <= m <= 1.068:
        angle = round(math.degrees(math.atan((m-.33934)/(.22181+.97744*m))),2)
    return dict(slope=round(float(m),5), front_est_deg=angle, peak_row=int(rows[peak]),
                width_px=int(width[peak]), fit_px=round(residual,3), rows=int(use.sum()))


def select_pose(poses, state, edge):
    """Match only previously taught combinations. No extrapolation or nearest fallback."""
    if not edge:
        return None
    matches = [i for i,p in enumerate(poses) if p["state"] == state and all(
        p[k][0] <= edge[k] <= p[k][1] for k in ("slope","peak_row","width_px"))]
    return matches[0] if len(matches)==1 else None


def matches_upper_corner(state, edge):
    """Narrow match to the Dec 18 shape. No mirroring or angle extrapolation."""
    return bool(state == "angled_upper" and edge
                and .69 <= edge["slope"] <= .745 and 15 <= edge["peak_row"] <= 21
                and 22 <= edge["width_px"] <= 24 and edge["fit_px"] <= .7
                and 38 <= edge["rows"] <= 50)


def exposed_widths(camera, top):
    """Width profile along the slit when the jaws are clear."""
    offset = camera.dispenser_offset(top)
    if offset is None:
        return None
    dx,dy = offset
    crop = top[490+dy:570+dy,140+dx:230+dx].astype(np.float32)
    if crop.shape != (80,90,3):
        return None
    card = cv.GaussianBlur(crop[:,:,0]-crop[:,:,2],(3,3),.8) < 42
    # Count the dark run from just inside the sloping blue rail toward the edge.
    widths = []
    for row in range(14,71):
        x = round(50.5+.30*row)
        widths.append(np.argmax(~card[row,x::-1]))
    return np.asarray(widths)


def flat_outlet(camera, top):
    """Look along the slit after the jaws clear the top of a straightened card."""
    widths = exposed_widths(camera,top)
    if widths is None:
        return False
    return bool(np.mean((widths>=22)&(widths<=32))>.70 and
                abs(np.median(widths[:15])-np.median(widths[-15:]))<=4)


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path
    from tray_view import TrayView
    from lima_deal_one import validate_poses

    parser = argparse.ArgumentParser(description="저장된 상단 사진만으로 집기 자세 선택 재생")
    parser.add_argument("images", nargs="+", type=Path)
    parser.add_argument("--tilt-profile",type=Path)
    args = parser.parse_args()
    poses = validate_poses(json.loads(args.tilt_profile.read_text())) if args.tilt_profile else ()
    camera = TrayView().camera
    for path in args.images:
        image = cv.imread(str(path))
        if image is None:
            parser.error(f"사진을 읽을 수 없어요 · {path}")
        kind,end = camera.pickup_observation(image)
        state = f"{kind}_{end}" if end else kind
        edge = measure_edge(camera,image,end)
        index = select_pose(poses,state,edge)
        print(json.dumps(dict(image=path.name,state=state,edge=edge,index=index,
                              base_y_deg=None if index is None else poses[index]["base_y_deg"])))
