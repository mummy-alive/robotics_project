"""Offline checks for the camera and telemetry recorder."""
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch, Mock
from contextlib import nullcontext

import numpy as np

import corner_record as recorder
from corner_record import collect, front_edge, summarize


class CornerRecordingTest(unittest.TestCase):
    def test_index_trailing_samples_must_be_outside_recording(self):
        rows = [dict(t=i, controller_s=i+10) for i in range(5)]
        meta = dict(complete=True, elapsed=2.5, last_tcp_s=3, tcp_samples=4)
        self.assertEqual(recorder.check_samples(meta, rows), 1)
        self.assertEqual(recorder.check_samples(meta, rows[:4]), 0)
        for changes in (dict(elapsed=3.5), dict(complete=False),
                        dict(tcp_samples=6), dict(last_tcp_s=2)):
            with self.assertRaises(ValueError):
                recorder.check_samples(dict(meta, **changes), rows)
        for value in (13, float("nan")):
            with self.assertRaises(ValueError):
                recorder.check_samples(meta, rows[:4]+[dict(t=4,controller_s=value)])

    def test_no_writes_after_finish(self):
        finished = recorder.Event()
        def records():
            yield '{"controller_s": 42}'
            finished.set()
            yield '{"controller_s": 43}'
        with TemporaryDirectory() as tmp:
            stamps = []
            collect(records(), Path(tmp), time.monotonic(), stamps, finished)
            self.assertEqual(len(stamps), 1)
            self.assertEqual(json.loads((Path(tmp)/"tcp.jsonl").read_text())["controller_s"], 42)

    def test_projected_angles(self):
        for angle in (0, 29, -12):
            y, x = np.indices((480, 640))
            level = np.where(y < 292 + math.tan(math.radians(angle)) * (x-375), 200, 70)
            image = np.repeat(level.astype(np.uint8)[:, :, None], 3, axis=2)
            with self.subTest(angle=angle):
                self.assertAlmostEqual(front_edge(image)["angle_deg"], angle, delta=.35)

    def test_no_line(self):
        self.assertIsNone(front_edge(None))
        self.assertIsNone(front_edge(np.zeros((480,640,3), dtype=np.uint8)))
        self.assertIsNone(front_edge(np.zeros((720,1280,3), dtype=np.uint8)))

    def test_lost_telemetry_preserves_video_index(self):
        class Clock:
            now = 0.

            def sleep(self, seconds):
                self.now += .25

            def monotonic(self):
                return self.now

        clock = Clock()

        class Camera:
            def __getitem__(self, key):
                return clock.now, np.zeros((32, 32, 3), np.uint8)

        process = Mock(stdout=io.StringIO(""), returncode=1)
        with TemporaryDirectory() as tmp, \
                patch.object(recorder, "CAMERA", Path(tmp)), \
                patch.object(recorder, "time", clock), \
                patch.object(recorder, "vision") as vision, \
                patch.object(recorder, "TrayView"), \
                patch.object(recorder, "observation", return_value={}), \
                patch.object(recorder.subprocess, "Popen", return_value=process), \
                patch.object(recorder.cv, "VideoWriter") as writer:
            vision.select_camera.return_value = ("top", {})
            vision.get_layout.return_value = ((32,32), 10, [])
            vision.connected_cameras.return_value = ["RealSense Depth"]
            vision.camera_owner.return_value = nullcontext()
            vision.camera_frames.side_effect = lambda *args: nullcontext(Camera())
            with self.assertRaisesRegex(RuntimeError, "Stale robot samples"):
                recorder.record(60)
            dest = next(Path(tmp).glob("corner-*"))
            result = json.loads((dest/"observation.json").read_text())
            failure = json.loads((dest/"interrupted.json").read_text())
            self.assertFalse(result["complete"])
            self.assertFalse(result["valid_for_motion_replay"])
            self.assertIsNone(result["last_tcp_s"])
            self.assertGreaterEqual(result["elapsed"]-failure["t"], 6)
            self.assertEqual(writer.return_value.release.call_count, 2)

    def test_telemetry_preserves_time_and_rejects_stale_log(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            stamps = []
            source = io.StringIO('dealer env\n{"controller_s":2.0}\n{"controller_s":2.0}\n')
            collect(source, root, time.monotonic(), stamps)
            rows = [json.loads(line) for line in (root/"tcp.jsonl").read_text().splitlines()]
            self.assertEqual([row["t"] for row in rows], stamps)
            self.assertEqual([row["controller_s"] for row in rows], [2., 2.])
            (root/"observation.json").write_text('{"tcp_samples":2}')
            (root/"frames.jsonl").write_text("")
            with self.assertRaisesRegex(ValueError, "Unordered"):
                summarize(root)
