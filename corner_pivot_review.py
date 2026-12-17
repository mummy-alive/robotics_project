"""Read-only review of the two Dec 18 trials. No robot or camera connection."""
import csv
import json
from math import cos, dist, hypot, isfinite, radians, remainder, sin
from pathlib import Path
from statistics import median

from corner_cycles import Window, closed_jaw, review_sequence
from lima_deal_one import TIP_MIN_Z
from wrist_replay import projected_outward

ROOT = Path(__file__).resolve().parent / "recordings" / "dealer-camera"


def displacement(a, b):
    turn = remainder(projected_outward(b[3:]) - projected_outward(a[3:]), 360)
    return dict(dx_mm=b[0]-a[0], dz_mm=b[2]-a[2], outward_deg=turn)


def implied_center(a, b):
    """Invert the rigid planar transform for two *observed* poses.

    For an outward turn, the rotation in the XZ plane is positive. Invert
    (I - R) (center - a) = b - a. No estimate for a pure translation.
    """
    delta = displacement(a, b)
    angle = radians(delta["outward_deg"])
    h, s = 1 - cos(angle), sin(angle)
    if h < 1e-12:
        raise ValueError("rotation is indeterminate")
    x, z = delta["dx_mm"], delta["dz_mm"]
    return (a[0] + (h*x - s*z)/(2*h), a[2] + (s*x + h*z)/(2*h))


def arc_error(a, b, center):
    angle = radians(displacement(a, b)["outward_deg"])
    x, z = a[0] - center[0], a[2] - center[1]
    return dist((x*cos(angle)-z*sin(angle), x*sin(angle)+z*cos(angle)),
                (b[0]-center[0], b[2]-center[1]))


def guide_check(start, measured, center, degrees):
    """Height and radius diagnostics only, never an executable trajectory.

    A rigid grasp about a fixed, non-slipping center would preserve radius.
    The two fitted centers are model variants, not bounds on the true center.
    """
    if (len(start) != 6 or len(measured) != 6 or len(center) != 2
            or not all(map(isfinite, (*start, *measured, *center, degrees)))):
        raise ValueError("invalid planar geometry")
    x, z = measured[0] - center[0], measured[2] - center[1]
    previous_radius = hypot(start[0]-center[0], start[2]-center[1])
    angle = radians(degrees)
    dz = x*sin(angle) + z*(cos(angle)-1)
    return dict(radius_change_mm=hypot(x,z)-previous_radius,
                height_change_mm=dz, margin_to_existing_floor_mm=measured[2]+dz-TIP_MIN_Z)


def window(folder, file, key):
    rows = json.loads((folder / (file + ".json")).read_text())
    return Window.from_trace([row for row in rows if row[0] == key][-7:])


def jaw(path, index=-1):
    replies = [json.loads(line.split("GRIPPER STATUS ")[1])
               for line in path.read_text().splitlines() if "GRIPPER STATUS " in line]
    return closed_jaw([bytes.fromhex(s["raw"]) for s in replies[index][-2:]])


def review(root=ROOT):
    old = root / "corner-3b_fzcqb"
    trial = root / "corner-sensors-eil8RmaQ"
    last = root / "corner-sensors-next-LUQ9pyEv"
    with (old / "trial-samples.csv").open() as stream:
        keys = ("x_mm", "y_mm", "z_mm", "a_deg", "b_deg", "c_deg")
        samples = {row["frame"]: row for row in csv.DictReader(stream) if row["source"] == old.name}
    a, b, c, d = [tuple(float(samples[f"still-{i:03}"][k]) for k in keys)
                  for i in (10, 11, 12, 15)]
    center = implied_center(a, b)
    # Check the intervening motion as well as the recorded endpoint.
    t0, t1 = (float(samples[key]["host_tcp_s"]) for key in ("still-010", "still-012"))
    errors = []
    with (old / "tcp.jsonl").open() as stream:
        for row in map(json.loads, stream):
            if t0 <= row["t"] <= t1 and hypot(*row["speed"]) > .1:
                errors.append(arc_error(a, row["tcp_mm_zyz_deg"], center))
    start = window(trial, "jaw", "closed")
    prior = window(trial, "continued-turns", "turn_7_start")
    loaded = window(last, "next8", "loaded")
    empty = jaw(trial / "empty-jaw.txt", 1)
    held = jaw(trial / "jaw.log")
    presses = [(window(last, file, f"press8_{i}_rest"),
                window(last, file, f"press8_{i}_late"), jaw(last / (file + ".log"), 0))
               for i, file in enumerate(("recheck8", "rest8"), 1)]
    final = presses[-1][1]
    check = json.loads((last / "pre-pivot-check.json").read_text())
    if check["controller_s"] <= final.end or hypot(*check["speed"]) >= .1:
        raise ValueError("expected a later stationary check")
    earlier = root / "holdz-trial-e6wj4t5f" / "corner-force.jsonl"
    rows = list(map(json.loads, earlier.read_text().splitlines()))
    dips = [row["samples"][-1][1] for row in rows
            if row["stage"] == "CORNER_HOLDZ_DIP_SLIDE" and row["arrived"]]
    grip = next(row["samples"][-1][1] for row in rows if row["stage"] == "CORNER_HOLDZ_GRASP")
    return dict(
        description="Retrospective TCP geometry only. No physical pivot was measured.",
        comparison_trial=dict(residual_at_8_deg_mm=arc_error(grip,dips[1],center),
                              final_stage=rows[-1]["stage"], arrived=rows[-1]["arrived"]),
        guide_hypothesis=dict(contact_location="unknown", measured_z_mm=check["pose"][2],
                              floor_mm=TIP_MIN_Z,
                              scenarios={str(deg): [guide_check(start.pose,check["pose"],pt,deg)
                                                     for pt in (center,implied_center(a,c))]
                                         for deg in (1,2.5)}),
        previous=dict(to_11=displacement(a, b), to_12=displacement(a, c),
                      center_10_11_xz_mm=center, center_10_12_xz_mm=implied_center(a,c),
                      residual_12_mm=arc_error(a,c,center), residual_15_mm=arc_error(a,d,center),
                      moving_samples=len(errors), median_error_mm=median(errors),
                      max_error_mm=max(errors)),
        current=dict(to_turn7=displacement(start.pose, loaded.pose),
                     to_end=displacement(start.pose, final.pose),
                     residual_end_mm=arc_error(start.pose, final.pose, center),
                     empty_obj_pos=empty, held_obj_pos=held,
                     stationary=[dict(z_mm=w.pose[2], fz_N=median(f[2] for f in w.forces),
                                      my_Nm=median(f[4] for f in w.forces))
                                 for w in (prior, loaded, presses[0][1], final)],
                     review=list(review_sequence(prior, loaded, presses,
                                                 empty=empty, held=held, travel_mm=1.))))


if __name__ == "__main__":
    print(json.dumps(review(), indent=2, allow_nan=False))
