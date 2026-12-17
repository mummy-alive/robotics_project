"""Offline top-frame replay and command tests. All taught poses here are synthetic."""
import unittest
from station_replay import station_replay
from unittest.mock import Mock,patch
from types import SimpleNamespace

import cv2 as cv
import numpy as np

import lima_deal_one as robot
import nojudge
from outlet_tilt import measure_edge,select_pose
from tray_view import CAMERA,TrayView


@station_replay
class TiltReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.e = TrayView()
        folder = CAMERA / "nojudge-smpvhn1a"
        cls.photos = [cv.imread(str(f)) for f in sorted(folder.glob("09-A-[ac]*-1-outlet.jpg"))]
        cls.empty = cv.imread(str(folder / "09-A-before-1-outlet.jpg"))
        cls.poses = robot.validate_poses([
            dict(state="angled_upper",slope=[.66,.70],peak_row=[13,15],width_px=[20,22],
                 base_y_deg=-4.,dx_mm=-6.,z_mm=73.,lift_dx_mm=-1.,verified=True),
            dict(state="angled_upper",slope=[1.05,1.08],peak_row=[33,35],width_px=[25,27],
                 base_y_deg=-6.,dx_mm=-12.,z_mm=74.,lift_dx_mm=-2.,verified=True)])
    def read(self, t, poses):
        cam = SimpleNamespace(evidence=self.e,tilt_poses=poses,folder=None,seq=9)
        with patch.object(nojudge,"record"), patch.object(self.e,"supply",side_effect=AssertionError):
            return nojudge.RecordingCamera.supply_reading(cam,t,None)

    def test_top_only(self):
        self.assertEqual(len(self.photos),6)
        estimates = [measure_edge(self.e.camera,t,"upper")["front_est_deg"] for t in self.photos]
        self.assertTrue(all(a>b for a,b in zip(estimates,estimates[1:])))
        np.testing.assert_allclose(estimates,[29.82,25.71,23.47,22.40,22.05,21.35],atol=.8)
        self.assertIsNone(measure_edge(self.e.camera,self.empty))
        self.assertIsNone(measure_edge(self.e.camera,np.zeros_like(self.empty)))
        self.assertEqual(self.read(self.photos[-1],()),"angled_upper")
        self.assertEqual(self.read(self.photos[-1],self.poses*2),"angled_upper")
        self.assertEqual(self.read(self.photos[2],self.poses),"angled_upper")

    def test_lower_edge(self):
        t = self.empty.copy()
        dx,dy = self.e.camera.dispenser_offset(t)
        region=t[475+dy:571+dy,158+dx:237+dx]
        region[:]=[155,40,10]
        for row in range(10,78):
            right=round(21.5+.30*row)+14
            width=round(.33*(row-10)) if row<=66 else 19-(row-66)
            region[16+row,right-width+1:right+1]=[15,15,15]
        edge = measure_edge(self.e.camera,t,"lower")
        self.assertIsNone(edge["front_est_deg"])
        self.assertLess(edge["slope"],.1)
        self.assertIsNone(select_pose(self.poses,"angled_lower",edge))

    def test_mocked_pick_and_lift(self):
        for image,index in ((self.photos[0],1),(self.photos[-1],0)):
            plan=self.poses[index]
            token=self.read(image,self.poses)
            self.assertEqual(robot.inspection_reply("A-staged-1",token),f"tilt_{index}")
            self.assertEqual(robot.inspection_reply("A-extracted-1",token),"unknown")
            arm=Mock(tilt_poses=self.poses,narrow_at_lever=False)
            arm.inspect.side_effect=[token,"stable","clear"]
            arm.get_tcp.side_effect=lambda:arm.pick_line.call_args.args[0]
            self.assertTrue(robot.dispense_verified(arm,fast=True,retry_staged=True))
            robot.pick_verified(arm,fast=True)
            arm.approach_lever.assert_not_called()
            arm.gripper.close.assert_called_once()
            moves={c.args[2]:c.args[0] for c in arm.pick_line.call_args_list}
            grasp=moves["SLOT_SHALLOW"]
            self.assertEqual(grasp[0],robot.FAST_SLOT_ABOVE[0]+plan["dx_mm"])
            self.assertEqual(grasp[2],plan["z_mm"])
            self.assertEqual(grasp[3:],robot.rotate_about_base_y(robot.SLOT_DOWN[3:],plan["base_y_deg"]))
            self.assertEqual(moves["SLOT_PROBE"][0],grasp[0]+plan["lift_dx_mm"]/4)
            self.assertEqual(moves["SLOT_LIFT_1"][0],grasp[0]+plan["lift_dx_mm"])
            self.assertEqual(moves["PICK_LIFT"],robot.FAST_PICK_LIFT)

    def test_correction_rechecks_and_invalid(self):
        arm=Mock(tilt_poses=self.poses)
        arm.inspect.side_effect=["clear","angled_upper","tilt_0"]
        self.assertTrue(robot.dispense_verified(arm,fast=True))
        self.assertEqual(arm.approach_lever.call_count,2)
        self.assertEqual(arm.taught_pick,self.poses[0])
        arm.inspect.side_effect=["tilt_2"]
        self.assertFalse(robot.dispense_verified(arm,fast=True,retry_staged=True))
        self.assertIsNone(arm.taught_pick)
        for bad in (dict(verified=False),dict(dx_mm=12),dict(base_y_deg=float("nan")),
                    dict(slope=[1,0]),dict(state="clear"),dict(z_mm=-1)):
            with self.assertRaises(ValueError):
                robot.validate_poses([{**self.poses[0],**bad}])
