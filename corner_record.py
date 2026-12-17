"""Record a supervised card-corner trial. No command or playback interface.

Times are host receipt times, not synchronized hardware exposure timestamps.
Keep the original controller timestamps as well. The two videos use nominal
frame rates. Use frames.jsonl to align the samples if frames were dropped.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import shlex
import subprocess
import tempfile
from threading import Event, Thread
import time

import cv2 as cv
import numpy as np

import card_button as vision
from outlet_tilt import measure_edge
from tray_view import CAMERA, TrayView


def front_edge(side):
    """Measure the visible top edge on the Dec 17 front view in image degrees."""
    if side is None or side.shape != (480, 640, 3):
        return None
    gray = cv.medianBlur(cv.cvtColor(side, cv.COLOR_BGR2GRAY), 5)
    patch = gray[274:316, 321:427]
    y, x = np.where((patch[:-6] > 145) & (patch[6:] < 112))
    x, indices = np.unique(x, return_index=True)
    # At the crop boundary, the start of the transition can be clipped.
    y = y[indices]
    x, y = x[y > 0], y[y > 0] + 4
    best = np.zeros(len(x), bool)
    for i in range(0, len(x), 4):
        for j in range(i+1, len(x), 4):
            if x[j] - x[i] < 32:
                continue
            m = (y[j]-y[i]) / (x[j]-x[i])
            selected = abs(y - y[i] - m*(x-x[i])) < 2
            if selected.sum() > best.sum():
                best = selected
    if best.sum() < 40:
        return None
    x, y = x[best]+321, y[best]+274
    m, b = np.polyfit(x, y, 1)
    return dict(angle_deg=round(math.degrees(math.atan(m)), 2),
                support=len(x), x_range=[int(x[0]), int(x[-1])],
                intercept=round(float(b), 2))


def observation(view, top, side):
    kind, end = view.camera.pickup_observation(top)
    return dict(overhead_state=f"{kind}_{end}" if end else kind,
                overhead_edge=measure_edge(view.camera, top, end) if end else None,
                front_edge=front_edge(side))


def check_samples(meta, samples):
    """Older writers could finish recording stationary RT data after indexing."""
    count = meta["tcp_samples"]
    if count < 2 or len(samples) < count:
        raise ValueError("Missing robot samples")
    if any(not all(math.isfinite(s[key]) for s in samples)
           or np.min(np.diff([s[key] for s in samples])) <= 0
           for key in ("t", "controller_s")):
        raise ValueError("Unordered or invalid robot samples")
    if len(samples) > count:
        if (not meta.get("complete") or samples[count-1]["t"] != meta.get("last_tcp_s")
                or samples[count-1]["t"] < meta["elapsed"]):
            raise ValueError("Unexpected robot samples inside recording")
    return len(samples) - count


def summarize(directory):
    """Reopen both streams, measure unobstructed first/last seconds, audit logs."""
    meta = json.loads((directory/"observation.json").read_text())
    frames = [json.loads(line) for line in (directory/"frames.jsonl").read_text().splitlines()]
    samples = [json.loads(line) for line in (directory/"tcp.jsonl").read_text().splitlines()]
    tail = check_samples(meta, samples)
    camera = TrayView().camera
    times = [s["t"] for s in samples]
    result = dict(valid_for_motion_replay=False, recording_complete=meta.get("complete"),
                  reason=meta.get("reason"), tcp_samples=len(samples),
                  tcp_after_index=tail,
                  tcp_within_video=sum(t <= meta["elapsed"] for t in times),
                  tcp_span_s=[times[0], times[-1]], max_sample_gap_s=max(np.diff(times)),
                  tcp_xyz_range_mm=np.ptp([s["tcp_mm_zyz_deg"][:3] for s in samples], axis=0).tolist(),
                  controller_states=sorted(set(s["state"] for s in samples)))
    for name in ("top", "front"):
        rows = [f for f in frames if f["camera"] == name]
        if (len(rows) != meta["frames"][name] or not rows or
                any(f["frame"] != i for i, f in enumerate(rows)) or
                any(b["t"] <= a["t"] for a, b in zip(rows, rows[1:]))):
            raise ValueError("Frame index mismatch "+name)
        cap = cv.VideoCapture(str(directory/(name+".mp4")))
        windows = {"start": [], "end": []}
        try:
            for f in rows:
                ok, im = cap.read()
                if not ok:
                    raise ValueError("Missing decoded frame "+name)
                if f["t"] <= rows[0]["t"]+1:
                    window = windows["start"]
                elif f["t"] >= rows[-1]["t"]-1:
                    window = windows["end"]
                else:
                    continue
                if name == "front":
                    edge = front_edge(im)
                    window.append(edge["angle_deg"] if edge else None)
                else:
                    offset = camera.dispenser_offset(im)
                    bands = camera.slot_strip_profile(im, offset) if offset is not None else None
                    kind, end = camera.pickup_observation(im)
                    window.append((f"{kind}_{end}" if end else kind,
                                   bands[0] if bands and all(bands[2]) else None))
            if cap.read()[0]:
                raise ValueError("Unindexed video frame "+name)
        finally:
            cap.release()
        result[name] = dict(frames=len(rows), span_s=[rows[0]["t"], rows[-1]["t"]])
        for key, window in windows.items():
            if name == "front":
                angles = [a for a in window if a is not None]
                stats = dict(valid=len(angles), median_deg=float(np.median(angles)) if angles else None,
                             range_deg=[min(angles),max(angles)] if angles else None)
            else:
                widths = [w for _,w in window if w is not None]
                stats = dict(states=dict(Counter(k for k,_ in window)), valid=len(widths),
                             median_widths_px=np.median(widths, axis=0).tolist() if widths else None)
            result[name][key] = dict(total=len(window), **stats)
    return result


READ_ONLY = """
import json, time, rclpy
from dsr_msgs2.srv import ReadDataRt
from dealer_common import RobotIO
rclpy.init()
io = RobotIO("corner_observer")
try:
    end = time.monotonic() + DURATION
    last = None
    while time.monotonic() < end:
        reply = io.srv(ReadDataRt, '/realtime/read_data_rt', ReadDataRt.Request(), timeout=2.)
        if not getattr(reply, "success", True):
            raise RuntimeError("No telemetry")
        d = reply.data
        if last is None or d.time_stamp > last:
            last = d.time_stamp
            print(json.dumps(dict(controller_s=last, tcp_mm_zyz_deg=list(d.actual_tcp_position),
                  joints_deg=list(d.actual_joint_position), speed=list(d.actual_tcp_velocity),
                  external_tcp_force=list(d.external_tcp_force), state=int(d.robot_state),
                  rt_robot_mode=int(d.robot_mode), target_tcp=list(d.target_tcp_position)),
                  allow_nan=False), flush=True)
        time.sleep(.025)
finally:
    io.destroy_node()
    rclpy.try_shutdown()
"""


def collect(pipe, dest, start, stamps, finished=None):
    with (dest/"tcp.jsonl").open("x", buffering=1) as f:
        for line in pipe:
            if finished is not None and finished.is_set():
                break
            if line.startswith("{"):
                now = time.monotonic() - start
                row = json.loads(line)
                f.write(json.dumps(dict(t=now, **row))+"\n")
                stamps.append(now)


def save_index(dest, frames, stamps, elapsed, results, error):
    summary = dict(valid_for_motion_replay=False, frames=frames, tcp_samples=len(stamps),
                   elapsed=elapsed, observations=results, complete=error is None,
                   reason=error, last_tcp_s=stamps[-1] if stamps else None)
    (dest/"observation.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(summary, flush=True)


def record(duration):
    view = TrayView()
    name, layout = vision.select_camera(vision.load_layouts(Path("card-layout.json")))
    size, fps, _ = vision.get_layout(layout)
    side = next(s for s in vision.connected_cameras() if "RealSense" in s and "Depth" in s)
    dest = Path(tempfile.mkdtemp(prefix="corner-", dir=CAMERA))
    print(dest, flush=True)
    with vision.camera_owner(), vision.camera_frames(name, size, fps) as top, \
            vision.camera_frames(side, (640,480), 30) as front, \
            (dest/"frames.jsonl").open("x", buffering=1) as index:
        time.sleep(3)
        start = time.monotonic()
        command = ("cd ~/halli-demo/halli_galli_dealer && source ./env.sh && "
                   "export ROS_DOMAIN_ID=76 && exec python3 -B -u -c " +
                   shlex.quote(READ_ONLY.replace("DURATION", str(duration+2))))
        proc = subprocess.Popen(["limactl", "shell", "halli-doosan", "bash", "-lc", command],
                                stdout=subprocess.PIPE, text=True)
        stamps = []
        finished = Event()
        observer = Thread(target=collect, args=(proc.stdout, dest, start, stamps, finished), daemon=True)
        observer.start()
        channels = {"top": (top, size, fps), "front": (front, (640,480), 30)}
        last, writers, results = {}, {}, {}
        elapsed = 0.
        error = None
        stale_at = None
        frames = {key: 0 for key in channels}
        try:
            for key, (_, resolution, rate) in channels.items():
                writers[key] = cv.VideoWriter(str(dest/(key+".mp4")),
                                              cv.VideoWriter_fourcc(*"mp4v"), rate, resolution)
                if not writers[key].isOpened():
                    raise RuntimeError("Video writer unavailable")
            while True:
                elapsed = time.monotonic() - start
                if elapsed >= duration or (dest/"finish").exists():
                    break
                for key, (buf, _, _) in channels.items():
                    if not buf or time.monotonic()-buf[-1][0] > .5:
                        raise RuntimeError("Stale video "+key)
                    stamp, frame = buf[-1]
                    if stamp != last.get(key):
                        writers[key].write(frame)
                        index.write(json.dumps(dict(t=stamp-start, camera=key, frame=frames[key]))+"\n")
                        last[key] = stamp
                        frames[key] += 1
                if elapsed > 4 and (not stamps or elapsed - stamps[-1] > 1):
                    if stale_at is None:
                        stale_at = elapsed
                        error = "Stale robot samples"
                        (dest/"interrupted.json").write_text(json.dumps(
                            dict(t=elapsed, last_tcp_s=stamps[-1] if stamps else None,
                                 reason=error))+"\n")
                        print(error, "Saving up to 6 s of video after interruption", flush=True)
                # This process is passive. Keep the cameras running briefly to
                # document the gap even when the telemetry service stops.
                if stale_at is not None and elapsed-stale_at >= 6:
                    break
                for label in ["before", "snapshot"]:
                    trigger = dest/"snapshot"
                    if label == "before" and (results or len(stamps) < 3):
                        continue
                    if label == "snapshot" and not trigger.exists():
                        continue
                    if label == "snapshot":
                        trigger.unlink()
                        label = "still-%03d" % len(results)
                    pair = top[-1][1], front[-1][1]
                    for key, frame in zip(channels, pair):
                        if not cv.imwrite(str(dest/f"{label}-{key}.png"), frame):
                            raise IOError(key)
                    results[label] = dict(t=elapsed, **observation(view, *pair))
                    print(label, results[label], flush=True)
                time.sleep(.003)
            if not results or not stamps or elapsed - stamps[-1] > 1:
                error = error or "Missing or stale telemetry"
            pair = top[-1][1], front[-1][1]
            for key, frame in zip(channels, pair):
                if not cv.imwrite(str(dest/f"end-{key}.png"), frame):
                    raise IOError(key)
            results["end"] = dict(t=elapsed, **observation(view, *pair))
            if error:
                raise RuntimeError(error)
        except BaseException as exc:
            error = error or f"{type(exc).__name__}: {exc}"
            raise
        finally:
            finished.set()
            for writer in writers.values():
                writer.release()
            if proc.poll() is None and elapsed < duration:
                proc.terminate()
            try:
                observer.join(4)
                if observer.is_alive():
                    raise RuntimeError("Telemetry writer did not stop before indexing")
                proc.wait(timeout=5)
            except Exception as exc:
                error = error or f"Telemetry shutdown: {exc}"
                raise
            finally:
                save_index(dest, frames, stamps, elapsed, results, error)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--seconds", type=int, choices=range(3, 601), metavar="3..600")
    action.add_argument("--summarize", type=Path)
    args = parser.parse_args()
    if args.summarize:
        print(json.dumps(summarize(args.summarize), indent=2, allow_nan=False))
    else:
        record(args.seconds)
