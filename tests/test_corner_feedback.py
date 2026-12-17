"""Offline only. No robot, serial, front camera or playback commands."""
import unittest
from station_replay import station_replay
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import cv2 as cv
import corner_feedback as fb


class CornerFeedback(unittest.TestCase):
    def test_passive_trace_is_separate_from_motion_handshake(self):
        from nojudge import RecordingCamera
        from lima_deal_one import corner_trace_line
        from unittest.mock import Mock
        with TemporaryDirectory() as directory:
            dest=Path(directory)
            camera=RecordingCamera(dest,[],None,evidence=Mock())
            camera.seq=7
            samples=[[2.5,[1,2,3,4,5,6],[2.1,-1,-2,.5,.3,-.2]]]
            camera.line(corner_trace_line("CORNER_RISE_1",samples,False))
            data=json.loads((dest/"corner-force.jsonl").read_text())
            self.assertEqual(data["n"],7)
            self.assertFalse(data["arrived"])
            self.assertEqual(data["samples"],samples)
            camera.line("HALLI_RELEASE B")
            self.assertEqual(camera.release,"B")

    def test_force_cannot_increase_rise_score(self):
        ref=fb.Reference.fit([[1,.2,.1],[2,.4,.2],[3,.6,.3]],[30,32])
        for axis in range(3):
            scores=[]
            for proportion in (0,.25,.5,1,2):
                values=ref.nominal.copy()
                values[axis]+=proportion*(ref.peak[axis]-ref.nominal[axis])
                scores.append(ref.evaluate(values,0)[1])
            np.testing.assert_allclose(scores,[1,.75,.5,0,0])
        self.assertEqual(ref.evaluate(ref.nominal,3),("lid",0.))
        for f,d in ((None,1),(ref.nominal,None),([np.nan,1,2],1)):
            self.assertEqual(ref.evaluate(f,d),("missing",0.))
        with self.assertRaises(ValueError):
            fb.wrench_features([1,2,float("nan"),4,5,6])
        with self.assertRaises(ValueError):
            fb.Reference.fit([ref.nominal,None],[1,2])

    @station_replay
    def test_local_markers_seventh_and_tenth(self):
        def gap(file):
            return fb.lid_gap(cv.imread(str(fb.ROOT/file)))
        self.assertIsNone(fb.lid_gap(np.zeros((720,1280,3),np.uint8)))
        self.assertIsNone(fb.lid_gap(None))
        self.assertEqual([gap("nojudge-rlcbzeff/"+p) for p in
                          ("before-07.jpg","07-B-corner-turn-1-top.jpg","scene-change.jpg")],
                         [34,37,59])
        self.assertEqual([gap(f"angle10-harnokv7/frame-{i}.png") for i in range(5)],[33]*5)

    @station_replay
    def test_replay_keeps_incomplete_sessions_and_gaps_explicit(self):
        ref,rows=fb.replay()
        stats=fb.compare(rows)
        self.assertEqual([s["complete"] for s in stats],[True,False,False])
        self.assertTrue(all(0<=r["relative_rise"]<=1 for r in rows))
        self.assertIsNone(stats[0]["lid_threshold_s"])
        self.assertGreater(stats[0]["zero_score"],0)
        self.assertGreater(stats[2]["missing"],0)
        for s in stats[1:]:
            self.assertGreater(s["difference_s"],0)
        self.assertGreater(ref.peak[1],0)
