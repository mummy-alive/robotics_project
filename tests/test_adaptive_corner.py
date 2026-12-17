"""Exercise the supervised lowering and rotation sequence without a robot."""
import contextlib
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from station_replay import station_replay
from unittest.mock import Mock, call, patch

import cv2 as cv
import hold_z_card as host
import lima_deal_one as robot
from tray_view import CAMERA, OverheadView


def samples(z=2., moment=.6):
    offsets = (-.02,-.01,0.,.01,.02,0.,0.)
    return [(1.,0.,z+noise,0.,moment+noise,0.) for noise in offsets]


class AdaptiveTrial(unittest.TestCase):
    def make(self, *windows):
        arm = Mock(at="HOME")
        arm.inspect.return_value = "stable"
        # First open and closed, then four stationary readings after pressing.
        arm.quiet_corner_wrench.side_effect = [samples()]*6 + list(windows)
        arm.get_tcp.side_effect = lambda: (
            arm.corner_line.call_args.args[0] if arm.corner_line.called
            else robot.corner_pose(-39.,220.,0.))
        return arm

    def run_trial(self, arm):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            robot.adaptive_trial(arm)
        return output.getvalue()

    def moves(self, arm):
        return [c for c in arm.corner_line.call_args_list
                if c.args[3].startswith(("CORNER_ADAPTIVE_PRESS_","CORNER_ADAPTIVE_TURN_"))]

    def test_lower_first_then_rotate_at_fixed_height_and_hold(self):
        arm=self.make(samples(),samples())
        arm.inspect.side_effect=lambda stage,n: (
            robot.LEVEL_UPPER if stage=="corner-adaptive-turn" and n==2 else "stable")
        log=self.run_trial(arm)
        self.assertIn("HALLI_ADAPTIVE_LEVEL",log)
        moves=self.moves(arm)
        self.assertEqual(len(moves),6)
        prior=robot.corner_pose(-39.,82.,0.)
        for n,move in enumerate(moves):
            pose=move.args[0]
            self.assertEqual(pose[:2],prior[:2])
            if n<4:
                self.assertAlmostEqual(prior[2]-pose[2],.5)
                self.assertEqual(pose[3:],prior[3:])
                self.assertEqual(move.args[1],.25)
            else:
                self.assertEqual(pose[:3],prior[:3])
                self.assertEqual(pose[3:],robot.rotate_about_base_y(prior[3:],-1.))
                self.assertTrue(move.kwargs["fixed_tcp"])
            prior=pose
        self.assertEqual(arm.gripper.method_calls,[call.half_open(),call.close()])
        arm.press_until_card.assert_not_called()
        arm.place_and_return.assert_not_called()

    def test_confirmed_turn_resistance_gets_one_vertical_relief(self):
        arm=self.make(samples(moment=1.),samples(moment=1.),samples(),samples())
        arm.inspect.side_effect=lambda stage,n: (
            robot.LEVEL_UPPER if stage=="corner-adaptive-turn" and n==2 else "stable")
        self.assertIn("HALLI_ADAPTIVE_LEVEL",self.run_trial(arm))
        turn,relief,second=self.moves(arm)[-3:]
        self.assertEqual([c.args[3] for c in (turn,relief,second)],
                         ["CORNER_ADAPTIVE_TURN_1","CORNER_ADAPTIVE_PRESS_5",
                          "CORNER_ADAPTIVE_TURN_2"])
        self.assertEqual(turn.args[0][:2]+turn.args[0][3:],
                         relief.args[0][:2]+relief.args[0][3:])
        self.assertEqual(relief.args[0][2],turn.args[0][2]-.5)
        self.assertEqual(second.args[0][:3],relief.args[0][:3])

    def test_one_noisy_window_does_not_trigger_relief(self):
        arm=self.make(samples(moment=1.),samples(),samples())
        arm.inspect.side_effect=lambda stage,n: (
            robot.LEVEL_UPPER if stage=="corner-adaptive-turn" and n==2 else "stable")
        self.run_trial(arm)
        self.assertEqual([x.args[3] for x in self.moves(arm)[-2:]],
                         ["CORNER_ADAPTIVE_TURN_1","CORNER_ADAPTIVE_TURN_2"])

    def test_still_loaded_or_more_compressed_after_relief_holds_pose(self):
        for after in (samples(moment=1.),samples(z=3.)):
            arm=self.make(samples(moment=1.),samples(moment=1.),after)
            with self.assertRaisesRegex(RuntimeError,"저항 해소"):
                self.run_trial(arm)
            self.assertEqual(self.moves(arm)[-1].args[3],"CORNER_ADAPTIVE_PRESS_5")
            self.assertEqual(arm.gripper.method_calls,[call.half_open(),call.close()])

    @station_replay
    def test_logged_outward_press_raises_upward_reaction(self):
        record=CAMERA/"outward-third-mm-press-5niveg1m/trace.json"
        data=json.loads(record.read_text())
        before=[r[3] for r in data if r[0]=="baseline"]
        after=[r[3] for r in data if r[0]=="after2"]
        self.assertTrue(robot.load_increased(before,after,2))
        self.assertFalse(robot.load_increased(before,before,2))

    def test_initial_compression_ends_before_any_rotation(self):
        arm=self.make()
        arm.quiet_corner_wrench.side_effect=[samples()]*2+[samples(2.5),samples(3.)]
        with self.assertRaisesRegex(RuntimeError,"연속 증가"):
            self.run_trial(arm)
        self.assertEqual(len(self.moves(arm)),2)

    def test_no_relief_after_lid_or_motion_fault(self):
        arm=self.make(samples(moment=1.))
        arm.inspect.side_effect=lambda stage,n: (
            "unknown" if stage=="corner-adaptive-turn" else "stable")
        with self.assertRaisesRegex(RuntimeError,"상단 영상"):
            self.run_trial(arm)
        self.assertEqual(self.moves(arm)[-1].args[3],"CORNER_ADAPTIVE_TURN_1")
        arm=self.make()
        arm.corner_line.side_effect=lambda *a,**k: (
            self.raise_motion_fault() if a[3]=="CORNER_ADAPTIVE_TURN_1" else None)
        with self.assertRaisesRegex(RuntimeError,"모션"):
            self.run_trial(arm)
        self.assertEqual(self.moves(arm)[-1].args[3],"CORNER_ADAPTIVE_TURN_1")

    @staticmethod
    def raise_motion_fault():
        raise RuntimeError("모션 정지 응답")

    def test_turn_budget_without_visible_flatness_keeps_grip(self):
        arm=self.make(*([samples()]*8))
        self.assertIn("HALLI_ADAPTIVE_UNCONFIRMED",self.run_trial(arm))
        self.assertEqual(self.moves(arm)[-1].args[3],"CORNER_ADAPTIVE_TURN_8")
        self.assertEqual(arm.gripper.method_calls,[call.half_open(),call.close()])

    def test_press_target_uses_measured_pose_and_preserves_floor(self):
        expected=robot.corner_pose(-39.,82.,0.)
        origin=(-38.997,522.476,81.959,20.456,177.624,113.223)
        target=robot.press_target(origin,expected)
        self.assertEqual(target,(*origin[:2],81.459,*origin[3:]))
        low=robot.corner_pose(-39.,77.29,0.)
        for bad,ref in ((None,expected),(origin[:5],expected),(low,low),
                        (robot.corner_pose(-39.,82.,-3.),expected),
                        (robot.corner_pose(-40.,82.,0.),expected)):
            with self.assertRaises(RuntimeError):
                robot.press_target(bad,ref)

    @station_replay
    def test_recorded_lid_and_flatness_evidence(self):
        with TemporaryDirectory() as td, patch.object(host,"new_frames") as live, \
                contextlib.redirect_stdout(io.StringIO()):
            cam=host.AdaptiveCamera(Path(td),[],None,single=True,evidence=OverheadView())
            cam.fresh=Mock(return_value=True)

            def review(stage,path):
                frame=cv.imread(str(CAMERA/path))
                self.assertIsNotNone(frame)
                live.return_value=iter([frame]*5)
                nonce=f"A-corner-adaptive-{stage}-1"
                return robot.inspection_reply(nonce,cam.inspect(nonce))

            self.assertEqual(review("start","angle10-harnokv7/frame-4.png"),"unknown")
            demo="hand10-ei0oj1im/"
            self.assertEqual(review("start",demo+"before-top.png"),"stable")
            self.assertEqual(review("start","adaptive-view-ghjd4i97/frame-4.png"),"stable")
            held="outward-third-mm-press-5niveg1m/after-4.png"
            self.assertEqual(review("turn",held),"stable")
            self.assertEqual(review("turn","nojudge-rlcbzeff/scene-change.jpg"),"unknown")
            self.assertEqual(review("turn",demo+"end-top.png"),robot.LEVEL_UPPER)
            cam.fresh.return_value=False
            self.assertEqual(review("turn",demo+"end-top.png"),"unknown")
            cam.line("HALLI_ADAPTIVE_UNCONFIRMED")
            result=json.loads((Path(td)/"results.jsonl").read_text().splitlines()[-1])
            self.assertEqual(result["event"],"ADAPTIVE_UNCONFIRMED")
