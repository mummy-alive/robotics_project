"""Offline corner feedback experiment. No command, servo or live camera interface.

The three windows are from two card attempts. One was recorded in two files.
Clock alignment uses host receipt times, not synchronized exposures.
"""
from dataclasses import dataclass
from pathlib import Path
import csv
import json
import math

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parent / "recordings" / "dealer-camera"
TRIALS = (
    ("corner-3b_fzcqb", "still-010", "still-023"),
    ("corner-uwkrqxeg", "still-006", "still-008"),
    ("corner-o9hbe989", "before", "still-003"),
)


def lid_gap(top):
    """Image distance from lower blue rim to fixed red guide on the right."""
    if top is None or top.shape != (720,1280,3):
        return None
    blue = top[535:640,228:249].astype(np.int16)
    red = top[510:582,257:285].astype(np.int16)
    mask = blue[:,:,0]-blue[:,:,2] > 42
    rail = red[:,:,2]-red[:,:,0] > 45
    # Require both markers, enough colour support and the end in the ROI.
    if (not np.all(mask.sum(axis=0)>=8) or mask[-1].any()
            or rail.any(axis=1).sum()<8 or rail[-1].any()):
        return None
    rim_y = 639 - np.argmax(mask[::-1],axis=0)
    rail_y = 581 - np.argmax(rail[::-1].any(axis=1))
    return float(np.median(rim_y)-rail_y)


def wrench_features(w):
    """Base-frame resultant, downward load and moment about the taught axis."""
    if len(w)!=6 or not np.isfinite(w).all():
        raise ValueError("Invalid wrench")
    x,y,z,_,my,_ = w
    return np.array([math.hypot(x,y,z),max(0.,-z),abs(my)])


@dataclass(frozen=True)
class Reference:
    nominal: np.ndarray
    peak: np.ndarray
    excursion: float

    @classmethod
    def fit(cls, forces, gaps):
        # Exploratory scale only. One successful trial is insufficient to
        # calibrate a physical force or torque limit.
        if (not len(forces) or not len(gaps) or any(x is None for x in forces)
                or None in gaps or not np.isfinite(forces).all() or not np.isfinite(gaps).all()):
            raise ValueError("Incomplete reference")
        return cls(np.median(forces,axis=0),np.max(forces,axis=0),max(gaps)-gaps[0])

    def evaluate(self,features,delta_px):
        """Dimensionless replay scores. A zero never requests a larger rotation."""
        if (delta_px is None or not math.isfinite(delta_px) or features is None
                or not np.isfinite(features).all() or np.any(self.peak<=self.nominal)):
            return "missing",0.
        if delta_px>self.excursion:
            return "lid",0.
        ratio = (features-self.nominal)/(self.peak-self.nominal)
        if ratio.max()>=1:
            return ("force","downward","moment")[int(ratio.argmax())],0.
        return "within_reference",float(1-np.clip(ratio.max(),0,1))


def read_trial(folder,begin,end):
    meta=json.loads((folder/"observation.json").read_text())
    points=meta["observations"]
    start,finish=points[begin]["t"],points[end]["t"]
    samples=list(map(json.loads,(folder/"tcp.jsonl").read_text().splitlines()))
    t=np.array([s["t"] for s in samples])
    controller=np.array([s["controller_s"] for s in samples])
    wrench=np.array([s["external_tcp_force"] for s in samples])
    frames=[f for f in map(json.loads,(folder/"frames.jsonl").read_text().splitlines())
            if f["camera"]=="top"]
    stamps=np.array([f["t"] for f in frames])
    if (wrench.shape!=(len(t),6) or not np.isfinite(wrench).all() or
            any(not np.isfinite(a).all() or (np.diff(a)<=0).any() for a in (t,controller,stamps))
            or any(f["frame"]!=i for i,f in enumerate(frames))
            or not max(t[0],stamps[0])<=start<finish<=min(t[-1],stamps[-1])):
        raise ValueError("Invalid trial timestamps or wrench")
    # Causal median. Never look forward to a future robot sample.
    smooth=np.median(np.lib.stride_tricks.sliding_window_view(wrench,5,axis=0),axis=-1)
    features=np.array([wrench_features(w) for w in smooth])
    cap=cv.VideoCapture(str(folder/"top.mp4"))
    data=[]
    # Use the same codec and image grid on both sides of the measurement.
    # Luma/chroma resampling makes still PNG vs MP4 offsets unreliable.
    baseline=[]
    try:
        for k,stamp in enumerate(stamps):
            if stamp>finish:
                break
            if not cap.grab():
                raise ValueError("Missing video frame")
            if stamp<start-.5:
                continue
            ok,img=cap.retrieve()
            if not ok:
                raise ValueError("Failed to decode frame")
            if stamp<start:
                baseline.append(lid_gap(img))
                continue
            i=int(np.searchsorted(t,stamp,side="right")-1)
            fresh=i>=4 and stamp-t[i]<=.1 and np.max(np.diff(t[i-4:i+1]))<=.1
            data.append((k,float(stamp),lid_gap(img),features[i-4] if fresh else None))
    finally:
        cap.release()
    if not data or len(baseline)<3 or None in baseline:
        raise ValueError("No starting rim or frames")
    base=float(np.median(baseline))
    return bool(meta["complete"]),base,data


def replay(root=ROOT):
    rows=[]
    for trial,(name,begin,end) in enumerate(TRIALS):
        complete,base,data=read_trial(root/name,begin,end)
        if trial==0:
            if not complete:
                raise ValueError("Incomplete reference recording")
            ref=Reference.fit([w for _,_,_,w in data],[base]+[g for _,_,g,_ in data])
        for index,stamp,gap,w in data:
            delta=gap-base if gap is not None else None
            reason,score=ref.evaluate(w,delta)
            force,down,my=(map(float,w) if w is not None else (None,None,None))
            rows.append(dict(source=name,complete=complete,frame=index,host_s=float(stamp),
                             rim_px=gap,change_px=delta,force_N=force,down_N=down,
                             abs_my_Nm=my,reason=reason,relative_rise=score))
    return ref,rows


def compare(rows):
    """Compare warning times within the same recorded pull, excluding earlier pauses."""
    result=[]
    for source,_,_ in TRIALS:
        trace=[r for r in rows if r["source"]==source]
        event=next((i for i,r in enumerate(trace) if r["reason"]=="lid"),None)
        onset=None
        if event is not None:
            j=event
            while j>0 and trace[j-1]["reason"] in ("force","downward","moment"):
                j-=1
            if j<event:
                onset=trace[j]["host_s"]
        lid=None if event is None else trace[event]["host_s"]
        result.append(dict(source=source,complete=trace[0]["complete"],frames=len(trace),
                           missing=sum(r["reason"]=="missing" for r in trace),
                           zero_score=sum(r["relative_rise"]==0 for r in trace),
                           force_onset_s=onset,lid_threshold_s=lid,
                           difference_s=None if onset is None else lid-onset))
    return result


if __name__=="__main__":
    import sys
    ref,rows=replay()
    print(ref,file=sys.stderr)
    print(json.dumps(compare(rows),indent=2),file=sys.stderr)
    writer=csv.DictWriter(sys.stdout,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
