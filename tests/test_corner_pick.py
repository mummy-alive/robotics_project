"""Offline replay of the two Dec 18 recordings and dealer handshake."""
import unittest
from functools import cached_property
from station_replay import station_replay
from unittest.mock import Mock, patch, call

import cv2 as cv

import lima_deal_one as robot
import nojudge
from outlet_tilt import measure_edge, matches_upper_corner
from tray_view import CAMERA, TrayView


class CornerPick(unittest.TestCase):
    @cached_property
    def view(self):
        return TrayView()

    def images(self, n, center=False):
        folder = CAMERA / ("corner-wtyq9rn_" if center else "corner-3b_fzcqb")
        key = f"still-{n:03d}" if n else "before"
        images = [cv.imread(str(folder/f"{key}-{s}.png")) for s in ("top","front")]
        self.assertTrue(all(x is not None for x in images))
        return images

    @station_replay
    def test_same_shape_from_overhead(self):
        camera = Mock(evidence=self.view,tilt_poses=())
        for i in (0,1,2,3,4):
            top,_ = self.images(i)
            with patch.object(nojudge,"record"):
                state = nojudge.RecordingCamera.supply_reading(camera,top,None)
            self.assertEqual(state,robot.LEVEL_UPPER)
        edge = measure_edge(self.view.camera,top,"upper")
        self.assertFalse(matches_upper_corner("angled_lower",edge))
        for change in (dict(peak_row=34),dict(width_px=28),dict(slope=1.04),dict(rows=5)):
            self.assertFalse(matches_upper_corner("angled_upper",dict(edge,**change)))
        for stage in ("before","staged","after","corrected-2"):
            self.assertEqual(robot.inspection_reply(f"A-{stage}-1",state),state)
        for stage in ("corner-free","extracted","picked-clear","resume-descent"):
            self.assertEqual(robot.inspection_reply(f"A-{stage}-1",state),"unknown")

    @station_replay
    def test_camera_sequence(self):
        self.assertTrue(self.view.corner_result("approach",*self.images(6)))
        self.assertFalse(self.view.corner_result("approach",*self.images(18)))
        for stage,i,negative in (("turn",18,10),("level",23,21),("free",25,23)):
            self.assertTrue(self.view.corner_result(stage,*self.images(i)))
            self.assertFalse(self.view.corner_result(stage,*self.images(negative)))
        self.assertTrue(self.view.corner_result("raised",*self.images(10,True)))
        self.assertFalse(self.view.corner_result("raised",*self.images(9,True)))
        top,front = self.images(12,True)
        self.assertTrue(self.view.centered_lift(top,front))
        busy,empty = self.images(0)
        self.assertFalse(self.view.centered_lift(busy,front))
        self.assertFalse(self.view.centered_lift(top,empty))

    def test_path_and_grip_sequence(self):
        arm = Mock(level_upper=True,narrow_at_lever=True)
        arm.inspect.side_effect = ["clear",robot.LEVEL_UPPER]+["stable"]*5+["clear"]
        self.assertTrue(robot.dispense_verified(arm,fast=True))
        robot.pick_verified(arm,fast=True)
        arm.approach_lever.assert_called_once()
        self.assertEqual(arm.gripper.method_calls,[call.close(),call.half_open(),call.close()])
        poses = [c.args[0] for c in arm.method_calls if c[0] in ("corner_line","pick_line")]
        for a,b in zip(poses,poses[1:]):
            self.assertTrue(robot.corner_path_matches(a,b,a))
            self.assertTrue(robot.corner_path_matches(a,b,b))
            self.assertFalse(robot.corner_path_matches(a,b,[b[0],b[1]+1,*b[2:]]))
        self.assertIn(robot.corner_pose(-44.4,76.8,-10),poses)
        self.assertIn(robot.corner_pose(-17.,79.,0),poses)
        self.assertEqual(poses[-2:], [robot.CENTER_LIFT,robot.FAST_PICK_LIFT])

    def test_no_regrasp_on_unconfirmed_release(self):
        arm = Mock(level_upper=True,narrow_at_lever=True)
        arm.inspect.side_effect=[robot.LEVEL_UPPER,"stable","stable","unknown"]
        self.assertTrue(robot.dispense_verified(arm,retry_staged=True,fast=True))
        with self.assertRaises(robot.ShortPickMissed):
            robot.pick_verified(arm,fast=True)
        arm.approach_lever.assert_not_called()
        arm.gripper.close.assert_called_once()
        arm.gripper.half_open.assert_called_once()
        self.assertEqual(arm.corner_line.call_args.args[0][:3],(-48.,522.5,132.))

    def test_resume_eighth_without_feed(self):
        arm = Mock(at="CENTER_LIFT")
        arm.inspect.return_value = "clear"
        arm.locate.return_value = ("HOME",[])
        self.assertTrue(robot.run_continuous(arm,["HELD A","FINISH"],fast=True,held_side="A"))
        arm.inspect.assert_called_once_with("center-picked-clear",1)
        arm.pick.assert_not_called()
        arm.press_until_card.assert_not_called()
        arm.place_and_return.assert_called_once_with("A")

    def test_interrupted_corner_no_second_feed(self):
        arm = Mock(at="CORNER_DESCENT",level_upper=True)
        arm.get_tcp.return_value = robot.corner_pose(-39.,122.22,0.)
        arm.get_joints.return_value = [95.064,23.761,80.976,-2.312,74.632,-171.736]
        arm.inspect.side_effect = ["stable"]*6+["clear"]
        arm.locate.return_value = ("HOME",[])
        self.assertTrue(robot.run_continuous(arm,["CORNER A","FINISH"],fast=True,resume_corner=True))
        arm.press_until_card.assert_not_called()
        arm.pick_line.assert_called_once_with(robot.CENTER_LIFT,36.,"CENTER_LIFT",guarded=True)
        arm.inspect.assert_any_call("corner-approach",1)
        self.assertEqual(arm.corner_line.call_args_list[0].args[:2],(robot.corner_pose(-39.,94.,0.),8.))
        arm.place_and_return.assert_called_once_with("A")
        for tcp in (None, robot.FAST_SLOT_ABOVE,robot.corner_pose(-39.,94.,0.)):
            self.assertIsNone(robot.corner_stop(tcp,arm.get_joints.return_value))

    def test_flat_card_resume_only_grasps_center(self):
        arm = Mock(at="CORNER_RECENTER",level_upper=True)
        tcp,q = robot.CORNER_STOPS[arm.at]
        arm.get_tcp.return_value,arm.get_joints.return_value = tcp,q
        arm.inspect.side_effect = ["stable","stable","stable","clear"]
        arm.locate.return_value = ("HOME",[])
        self.assertTrue(robot.run_continuous(arm,["CORNER A","FINISH"],fast=True,resume_corner=True))
        self.assertEqual(arm.gripper.method_calls,[call.close()])
        self.assertEqual(arm.inspect.call_args_list[0],call("corner-free",1))
        self.assertEqual(arm.corner_line.call_args_list[0].args[:3],(robot.corner_pose(-42,132,-19),6.,4.))
        arm.press_until_card.assert_not_called()
        arm.place_and_return.assert_called_once_with("A")
        self.assertIsNone(robot.corner_stop(tcp,robot.CORNER_STOPS["CORNER_DESCENT"][1]))

    def test_incorrect_corner_resume_cannot_move(self):
        arm = Mock(at="CORNER_DESCENT",level_upper=True)
        arm.get_tcp.return_value = robot.corner_pose(-39.,122.22,0.)
        arm.get_joints.return_value = [95.064,23.761,80.976,-2.312,74.632,-171.736]
        arm.inspect.return_value = "unknown"
        for request in ("A", "PICK A", "CORNER A"):
            with self.assertRaises((RuntimeError,robot.ShortPickMissed)):
                robot.run_continuous(arm,[request],fast=True,resume_corner=True)
        arm.corner_line.assert_not_called()
        arm.gripper.close.assert_not_called()
