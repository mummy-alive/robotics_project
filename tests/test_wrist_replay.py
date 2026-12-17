import unittest
from station_replay import station_replay
from unittest.mock import Mock

import corner_feedback as fb
import wrist_replay as wr
from lima_deal_one import corner_pose, fixed_wrist_matches, hold_z_trial, rotate_about_base_y


class WristReplay(unittest.TestCase):
    def test_fixed_wrist_rejects_any_commanded_translation(self):
        origin = corner_pose(-44.4,76.8,-10.)
        target = (*origin[:3],*rotate_about_base_y(origin[3:],-1.))
        self.assertTrue(fixed_wrist_matches(origin,target,target))
        self.assertFalse(fixed_wrist_matches(origin,(*target[:2],76.9,*target[3:]),origin))
        self.assertTrue(fixed_wrist_matches(origin,target,(*origin[:2],77.03,*target[3:])))
        self.assertFalse(fixed_wrist_matches(origin,target,(*origin[:2],77.13,*target[3:])))
        self.assertFalse(fixed_wrist_matches(origin,corner_pose(-44.4,76.8,-12.),origin))

    def test_trial_stays_at_same_height_if_load_gets_worse(self):
        arm = Mock(at="PRESS_AWAY")
        current = corner_pose(-44.4,76.8,-10.)
        arm.inspect.return_value = "stable"
        arm.get_tcp.return_value = current
        arm.quiet_corner_wrench.side_effect = [[(0.,0.,z,0.,0.,0.)]*7 for z in (.2,-1.,-1.4)]
        hold_z_trial(arm)
        turns=[c for c in arm.corner_line.call_args_list if c.kwargs.get("fixed_tcp")]
        self.assertEqual(len(turns),1)
        self.assertEqual(turns[0].args[0][:3],current[:3])
        self.assertFalse(any(c.args[-1]=="CORNER_HOLDZ_LIFT" for c in arm.corner_line.call_args_list))

    def test_trial_checks_force_before_vertical_probe(self):
        arm = Mock(at="PRESS_AWAY")
        current = corner_pose(-44.4,76.8,-10.)
        turned = corner_pose(-44.4,76.8,-11.)
        arm.get_tcp.side_effect = [current,turned]
        arm.inspect.return_value = "stable"
        arm.quiet_corner_wrench.side_effect = [[(0.,0.,z,0.,0.,0.) for z in window]
                                            for window in [(.1,.4),(-1.2,-1.0),(.2,.3)]]
        hold_z_trial(arm)
        rotate,lift = arm.corner_line.call_args_list[-2:]
        self.assertTrue(rotate.kwargs["fixed_tcp"])
        self.assertEqual(rotate.args[0][:3],current[:3])
        self.assertEqual(lift.args[-1],"CORNER_HOLDZ_LIFT")
        self.assertAlmostEqual(lift.args[0][2]-turned[2],.75)
        self.assertEqual(lift.args[0][3:],turned[3:])

    def test_resume_grasp_reuses_closed_jaws_and_does_not_lift_on_same_load(self):
        arm = Mock(at="HOLDZ_GRASP")
        current = corner_pose(-44.4,76.8,-10.18)
        arm.inspect.return_value = "stable"
        arm.get_tcp.return_value = current
        arm.quiet_corner_wrench.return_value = [(0.,0.,.4,0.,0.,0.)]*7
        hold_z_trial(arm,resume_grasp=True)
        arm.gripper.close.assert_not_called()
        arm.gripper.half_open.assert_not_called()
        arm.pick_line.assert_not_called()
        self.assertEqual(arm.inspect.call_args_list[0].args,("corner-holdz-held",1))
        for call in arm.corner_line.call_args_list:
            self.assertEqual(call.args[0][:3],current[:3])
            self.assertTrue(call.kwargs["fixed_tcp"])

    def test_outward_is_minus_base_y_on_recorded_path(self):
        start=wr.projected_outward(corner_pose(-39.,82.,0.)[3:])
        for angle in (-4.,-12.,-24.,4.):
            end=wr.projected_outward(corner_pose(-39.,82.,angle)[3:])
            self.assertAlmostEqual(end-start,-angle)

    def test_opposing_moment_and_missing_data(self):
        ref=fb.Reference.fit([[1,.2,.1],[2,.4,.2],[3,.6,.3]],[30,32])
        row=dict(reason="within_reference",force_N=2.,down_N=.5,relative_rise=.5)
        self.assertEqual(wr.shadow_weights(ref,row,.2),("less_lift",1.,.5))
        self.assertAlmostEqual(wr.shadow_weights(ref,row,.275)[1],.25)
        for my in (-.2,.3,None,float("nan")):
            self.assertEqual(wr.shadow_weights(ref,row,my)[1:],(0.,0.))
        for reason in ("missing","lid","force","moment","downward"):
            self.assertEqual(wr.shadow_weights(ref,dict(row,reason=reason),.2)[1:],(0.,0.))

    @station_replay
    def test_recorded_turns_are_never_amplified(self):
        rows=list(wr.compare_wrist())
        self.assertEqual({r["source"] for r in rows},{name for name,_,_ in fb.TRIALS})
        self.assertTrue(all(0<=r["lift_weight"]<=r["turn_weight"]<=1 for r in rows))
        self.assertTrue(any(r["shadow"]=="less_lift" for r in rows))
        self.assertTrue(any(r["shadow"]=="lid" and r["turn_weight"]==0 for r in rows))
