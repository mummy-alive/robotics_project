"""Exercise the serial/ROS decision boundary with recorded overhead frames only."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from functools import cached_property
from station_replay import station_replay
from unittest.mock import Mock, patch

import cv2 as cv
import numpy as np

import lima_deal_one as arm
from nojudge import RecordingCamera
from tray_view import CAMERA, OverheadView


class NoJudgeOverhead(unittest.TestCase):
    @cached_property
    def view(self):
        return OverheadView()

    def read(self, relative):
        top = cv.imread(str(CAMERA/relative))
        self.assertIsNotNone(top, relative)
        return top

    @station_replay
    def test_top_only_freshness_and_explicit_stop(self):
        with TemporaryDirectory() as directory:
            top = self.read("nojudge-u70hzu9t/before-12.jpg")
            c = RecordingCamera(Path(directory),[(1.,top)],None,evidence=self.view)
            with patch("fast_deal.monotonic",return_value=1.1):
                self.assertTrue(c.fresh())
                c.check_scene(top)
                c.preview()
                self.assertFalse((Path(directory)/"preflight-side.jpg").exists())
                (Path(directory)/"stop").touch()
                self.assertFalse(c.fresh())
                with self.assertRaisesRegex(RuntimeError,"정지 요청"):
                    c.check_scene(top)
            stale = RecordingCamera(Path(directory)/"other",[(1.,top)],None,evidence=self.view)
            with patch("fast_deal.monotonic",return_value=1.5):
                self.assertFalse(stale.fresh())

    @station_replay
    def test_no_extra_lever_on_first_wedge(self):
        c = RecordingCamera(None,[],None,evidence=self.view)
        for filename in ("nojudge-smpvhn1a/09-A-corrected-3-1-outlet.jpg",
                         "corner-3b_fzcqb/before-top.png"):
            with self.subTest(filename=filename),patch("nojudge.record"):
                token = c.supply_reading(self.read(filename),None)
                self.assertEqual(token,arm.LEVEL_UPPER)
                robot = Mock(level_upper=True)
                robot.inspect.side_effect = ["clear",token]
                self.assertTrue(arm.dispense_verified(robot,fast=True))
                robot.approach_lever.assert_called_once()
                self.assertEqual(robot.pickup_state,arm.LEVEL_UPPER)

    @station_replay
    def test_live_deal_ignores_changes_outside_feeder(self):
        frame = self.read("nojudge-6bk0fxpa/scene-change.jpg").copy()
        frame[315:410, 388:518] = 0
        self.assertFalse(self.view.aligned(frame))
        self.assertTrue(self.view.cover_in_place(frame))
        with TemporaryDirectory() as directory:
            camera = RecordingCamera(Path(directory), [(1., frame)], None, evidence=self.view)
            with patch("fast_deal.monotonic", return_value=1.1):
                camera.check_scene(frame)
            self.assertFalse(camera.stopped())

    @station_replay
    def test_twelfth_live_edge_before_lossy_jpeg_encoding(self):
        import json
        from outlet_tilt import matches_upper_corner
        events = (CAMERA/"nojudge-u70hzu9t"/"results.jsonl").read_text().splitlines()
        edges = [x["edge"] for x in map(json.loads,events)
                 if x["event"]=="TILT" and x["n"]==12]
        self.assertEqual([matches_upper_corner("angled_upper",edge) for edge in edges],
                         [False,False,False,True])

    def test_uncertain_feed_waits_for_matching_frames_and_never_represses(self):
        camera = RecordingCamera(None,[],None,evidence=Mock())
        camera.save = Mock()
        camera.check_scene = Mock()
        for states,expected in ((["unknown","grippable","grippable"],"grippable"),
                                (["unknown","clear","clear"],"unknown"),
                                (["unknown","grippable","short"],"unknown")):
            with patch.object(camera,"supply_reading",side_effect=states), \
                    patch("nojudge.new_frames",return_value=iter([1,2])):
                frame,decision = camera.settled_outlet(0,"outlet")
                self.assertEqual(decision,expected)
                self.assertEqual(frame,2 if expected=="grippable" else 0)

    def test_short_feed_can_survive_one_unreadable_frame(self):
        camera = RecordingCamera(None, [], None, evidence=Mock())
        camera.save = Mock()
        camera.check_scene = Mock()
        with patch.object(camera, "supply_reading",
                          side_effect=["unknown", "needs_correction", "unknown", "needs_correction"]), \
                patch("nojudge.new_frames", return_value=iter([1, 2, 3])):
            self.assertEqual(camera.settled_outlet(0, "preflight"), (3, "needs_correction"))

    def test_card_inside_slit_gets_correction_but_never_a_direct_grasp(self):
        robot = Mock(level_upper=True)
        robot.inspect.side_effect = ["needs_correction", "grippable"]
        self.assertTrue(arm.dispense_verified(robot, fast=True))
        robot.approach_lever.assert_called_once()
        self.assertEqual(robot.pickup_state, "grippable")
        stuck = Mock(level_upper=True)
        stuck.inspect.return_value = "needs_correction"
        self.assertFalse(arm.dispense_verified(stuck, fast=True))
        self.assertEqual(stuck.approach_lever.call_count, arm.MAX_CORRECTION_ATTEMPTS)
        self.assertIsNone(stuck.pickup_state)

    def test_unknown_shape_does_not_trigger_blind_press_or_grasp(self):
        for token in ("angled_upper","angled_lower"):
            robot = Mock(level_upper=True)
            robot.inspect.return_value = token
            self.assertFalse(arm.dispense_verified(robot,fast=True))
            robot.approach_lever.assert_not_called()
            robot.gripper.close.assert_not_called()

    @station_replay
    def test_partial_next_card_not_clear_even_when_gripped(self):
        for i in range(5):
            top = self.read(f"overhead14-cktauuyp/frame-{i}.png")
            self.assertEqual(self.view.lift_result(top),"unknown")

    @station_replay
    def test_lift_recovers_on_two_new_matching_frames(self):
        c = RecordingCamera(None,[],None,evidence=self.view)
        c.save = Mock()
        c.check_scene = Mock()
        good = self.read("nojudge-bcatg03w/13-B-picked-clear-1-top.jpg")
        missed = self.read("nojudge-wo2pzqzx/14-A-picked-clear-1-top.jpg")
        c.frame = Mock(return_value=missed)
        for frames,result in (([good,missed,good],"unknown"),([missed,good,good],"clear")):
            with patch("nojudge.new_frames",return_value=iter(frames)):
                self.assertEqual(c.check_lift("A-picked-clear-1","test"),result)

    @station_replay
    def test_twelfth_stages_with_no_front_stream(self):
        for stage in ("approach","turn","level","free","raised","held"):
            folder = "nojudge-6bk0fxpa" if stage in ("raised","held") else "nojudge-ettp__66"
            name = "center-picked-clear" if stage=="held" else f"corner-{stage}"
            top = self.read(f"{folder}/12-A-{name}-1-top.jpg")
            with self.subTest(stage=stage):
                self.assertTrue(self.view.corner_result(stage,top))
                self.assertFalse(self.view.corner_result(stage,np.zeros_like(top)))
                if stage!="free":
                    self.assertFalse(self.view.corner_result("free",top))

    @station_replay
    def test_last_vertical_acceleration_requires_clearance(self):
        before = self.read("corner-wtyq9rn_/still-010-top.png")
        out = self.read("corner-wtyq9rn_/still-011-top.png")
        self.assertFalse(self.view.corner_result("out",before))
        self.assertTrue(self.view.corner_result("out",out))
        robot = Mock(at="CORNER_RECENTER",level_upper=True)
        robot.get_tcp.return_value,robot.get_joints.return_value = arm.CORNER_STOPS[robot.at]
        robot.inspect.side_effect = ["stable","stable","unknown"]
        with self.assertRaises(arm.ShortPickMissed):
            arm.level_then_pick(robot,from_corner=True)
        robot.pick_line.assert_not_called()
        robot.place_and_return.assert_not_called()

    @station_replay
    def test_lid_lift_cannot_repeat_on_the_steep_tip(self):
        c = RecordingCamera(None,[],None,evidence=self.view)
        for name in ("nojudge-78exaxh2/10-A-after-1-edge.png",
                     "nojudge-ibvz3yc1/07-B-after-1-outlet.jpg",
                     "nojudge-u70hzu9t/12-A-after-1-outlet.jpg",
                     "nojudge-smpvhn1a/09-A-after-1-outlet.jpg"):
            with patch("nojudge.record"):
                token = c.supply_reading(self.read(name),None)
            self.assertEqual(token,"angled_upper")
            robot = Mock(level_upper=True)
            robot.inspect.side_effect = ["clear",token]
            self.assertFalse(arm.dispense_verified(robot,fast=True))
            robot.approach_lever.assert_called_once()
            robot.pick.assert_not_called()
        self.assertNotIn("CORNER_TIP",arm.CORNER_STOPS)
        self.assertFalse(self.view.cover_in_place(self.read("nojudge-rlcbzeff/scene-change.jpg")))

    @station_replay
    def test_fixture_and_cover(self):
        frame = self.read("nojudge-6bk0fxpa/scene-change.jpg")
        self.assertTrue(self.view.aligned(frame))
        changed = frame.copy()
        changed[315:410,388:518] = 0
        self.assertFalse(self.view.aligned(changed))
        fixture = Path(__file__).parent/"fixtures"/"dealer-cover-19-top.jpg"
        self.assertFalse(self.view.cover_in_place(cv.imread(str(fixture))))

    @station_replay
    def test_one_time_recovery_is_not_reusable(self):
        for name in ("CENTER_PROBE","CORNER_LEVEL","CORNER_CLEARED"):
            self.assertNotIn(name,arm.CORNER_STOPS)
        for phase in ("confirmed","recovered"):
            self.assertFalse(self.view.corner_result(phase,self.read("free7-78pm8jhc/frame-4.png")))

    @station_replay
    def test_taper_and_held(self):
        for i,code in ((9,"B"),(10,"A"),(11,"B")):
            key = f"nojudge-u70hzu9t/{i:02d}-{code}"
            top = self.read(key+"-after-1-outlet.jpg")
            self.assertEqual(self.view.supply(top),"grippable")
            self.assertEqual(self.view.lift_result(top),"unknown")
            self.assertEqual(self.view.lift_result(self.read(key+"-picked-clear-1-top.jpg")),"clear")
