"""Replay real frames only. No robot or camera connection."""
from pathlib import Path
import unittest
from station_replay import station_replay
from unittest.mock import patch

import cv2 as cv

from fast_deal import BatchEvidence, PROJECT


@station_replay
class OneCardCalibration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.e = BatchEvidence(single=True)
        cls.session = PROJECT / "recordings/integration/20261216-1345"
        cls.checks = cls.session / "visual-baseline-1438"

    def test_fixed_references_required(self):
        with patch("fast_deal.ONE_MANIFEST", "unexpected"), self.assertRaises(ValueError):
            BatchEvidence(single=True)

    def test_real_holdout(self):
        frames = sorted((self.checks / "verify-1501").glob("top-*.png"))
        self.assertEqual(len(frames), 40)
        for path in frames:
            im = cv.imread(str(path))
            self.assertTrue(self.e.scene_ok(im), path)
            self.assertEqual(self.e.camera.pickup_evidence(im), "clear", path)
            self.assertEqual(self.e.camera.slots(im), (("empty", 0), ("empty", 0)))

    def test_wrong_pose_hand_and_lid(self):
        hand = cv.imread(str(self.session / "camera-fix-1429/after-clearing/preflight-preview.jpg"))
        self.assertIsNotNone(hand)
        for lift in (False, True):
            self.assertFalse(self.e.scene_ok(hand, lift))
        self.assertFalse(self.e.scene_ok(self.e.lever, True))
        self.assertFalse(self.e.scene_ok(self.e.lift))
        fixture = Path(__file__).parent / "fixtures"
        lid = cv.imread(str(fixture / "dealer-cover-19-side.jpg"))
        self.assertFalse(self.e.cover_in_place(self.e.lever, lid))
        for name, reading in (("short-18", "short"), ("angled-19", "angled"),
                              ("straight-18", "grippable"), ("cover-19-top", "unknown"),
                              ("lifted-18-top", "clear"), ("miss-18-top", "short")):
            im = cv.imread(str(fixture / f"dealer-{name}.jpg"))
            self.assertEqual(self.e.camera.pickup_evidence(im), reading, name)
            self.assertFalse(self.e.scene_ok(im), name)

    def test_outlet_changed_between_bands(self):
        im = self.e.lever.copy()
        dx, dy = self.e.camera.dispenser_offset(im)
        x, y, _, _ = self.e.camera.regions["card_strip"]
        im[y+dy+8:y+dy+11, x+dx+20:x+dx+25] = 0
        self.assertEqual(self.e.camera.pickup_evidence(im), "unknown")
