"""Read-only analysis of the recorded upper-corner wrist motion.

Only compares recorded increments. There is no robot interface, controller
target, timer, or trajectory export. A scaled increment cannot predict the
force on the next frame of a different trajectory.
"""
import csv
import json
import math
from itertools import groupby

import numpy as np

from corner_feedback import ROOT, replay


def projected_outward(zyz):
    """Angle of tool Z in the base XZ plane. Increasing means rotation about -Y."""
    a,b,_ = map(math.radians,zyz)
    return math.degrees(math.atan2(math.cos(a)*math.sin(b),-math.cos(b)))


def shadow_weights(ref, row, my):
    """Dimensionless comparison for the recorded -Y turn only.

    When downward resistance dominates, attenuate lift more than rotation.
    Never amplify rotation. Unknown, anomalous and out-of-range data give
    no usable increment. An assisting moment is not evidence of clearance.
    """
    if row["reason"]!="within_reference":
        return row["reason"],0.,0.
    if not all(x is not None and math.isfinite(x) for x in
               (my,row["force_N"],row["down_N"],row["relative_rise"])):
        return "missing",0.,0.
    if not 0<=row["relative_rise"]<=1:
        return "invalid_score",0.,0.
    if my<=0:
        return "unconfirmed_direction",0.,0.
    values=np.array([row["force_N"],my])
    low,high=ref.nominal[[0,2]],ref.peak[[0,2]]
    if not np.isfinite([low,high]).all() or np.any(high<=low):
        return "invalid_reference",0.,0.
    turn=float(np.clip(1-np.max((values-low)/(high-low)),0,1))
    lift=min(turn,row["relative_rise"])
    return ("less_lift" if lift<turn else "coupled"),turn,lift


def compare_wrist(root=ROOT):
    ref,frames=replay(root)
    for source,segment in groupby(frames,key=lambda r:r["source"]):
        robot=[json.loads(line) for line in (root/source/"tcp.jsonl").read_text().splitlines()]
        times=np.asarray([s["t"] for s in robot])
        last=None
        for row in segment:
            i=int(np.searchsorted(times,row["host_s"],side="right")-1)
            if i<4 or row["reason"]=="missing":
                last=None
                continue
            tcp=robot[i]["tcp_mm_zyz_deg"]
            out=projected_outward(tcp[3:])
            my=float(np.median([r["external_tcp_force"][4] for r in robot[i-4:i+1]]))
            state,turn,lift=shadow_weights(ref,row,my)
            # This is an independent comparison at each pair of measured poses.
            # Do not integrate these values as a simulated path.
            if last is not None:
                k,prior_angle,z=last
                delta=math.remainder(out-prior_angle,360)
                # Exclude encoder jitter while parked using the recorded
                # angular velocity and the dealer's stationary tolerance.
                moving=any(math.hypot(*s["speed"][3:])>=.1 for s in robot[k:i+1])
                if moving and i>k and delta>0 and np.max(np.diff(times[k:i+1]))<=.1:
                    yield dict(source=source,frame=row["frame"],host_s=row["host_s"],
                               moment_y_Nm=my,down_N=row["down_N"],gap_change_px=row["change_px"],
                               measured_turn_deg=delta,measured_rise_mm=max(0.,tcp[2]-z),
                               turn_weight=turn,lift_weight=lift,shadow=state)
            last=i,out,tcp[2]


if __name__=="__main__":
    import sys
    rows=list(compare_wrist())
    writer=csv.DictWriter(sys.stdout,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
