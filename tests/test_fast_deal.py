"""No camera devices, ROS services or Lima processes are opened by these tests."""
from contextlib import ExitStack, redirect_stdout
import io
from pathlib import Path
import tempfile
import unittest
from station_replay import station_replay
from unittest.mock import MagicMock, Mock, patch

import cv2
import numpy as np

from deal_verification import DealVision
from fast_deal import BatchCamera, BatchEvidence, new_frames, run_batch
from halli_game import PROJECT
import lima_deal_one as robot


def photo(name):
    frame = cv2.imread(str(Path(__file__).parent / "fixtures" / f"dealer-{name}.jpg"))
    assert frame is not None
    return frame


def simulate(states):
    """Drive the real continuous decision and trajectory code with I/O spies."""
    arm = Mock(at="PRESS_AWAY", narrow_at_lever=True)
    arm.inspect.side_effect = states
    arm.locate.return_value = ("HOME", [])
    arm.get_tcp.side_effect = lambda: arm.pick_line.call_args.args[0]
    arm.press_until_card.side_effect = lambda **kw: robot.dispense_verified(arm, fast=True, **kw)
    arm.pick.side_effect = lambda: robot.pick_verified(arm, fast=True, continuous=True)
    return arm


class FastCycle(unittest.TestCase):
    def setUp(self):
        self.log = io.StringIO()
        self.enterContext(redirect_stdout(self.log))

    def deal(self, states, *, staged=False):
        arm = simulate(states)
        self.assertTrue(robot.run_continuous(arm, ["PICK B" if staged else "B", "FINISH"], fast=True))
        arm.place_and_return.assert_called_once_with("B")
        return arm

    def presses(self, arm):
        return sum(c.args[0] == "PRESS_DOWN" for c in arm.movej.call_args_list)

    def test_fast_pick_linear_rates_and_guards(self):
        self.assertAlmostEqual(robot.FAST_APPROACH_MM_S, 125.0)
        self.assertEqual(robot.FAST_JOINT_SPEEDS, (150., 150., 180., 220., 220., 220.))
        self.assertEqual((robot.FAST_TRAVEL_ACC, robot.FAST_PRESS_ACC, robot.FAST_RETURN_ACC),
                         (220., 48., 240.))
        arm = self.deal(["grippable", "clear"])
        self.assertEqual([c.args for c in arm.pick_rise.call_args_list],
                         [(15.0, 36.0, "SLOT_CLEAR"), (85.0, 228.0, "PICK_LIFT")])
        self.assertTrue(arm.pick_rise.call_args_list[0].kwargs["guarded"])
        for state in ["short", "very_short", *robot.ANGLED_READY]:
            arm = self.deal([state, "stable", "clear"], staged=True)
            moves = arm.pick_line.call_args_list
            np.testing.assert_allclose([c.args[1] for c in moves], [79.2, 33, 13.2, 7, 28, 28, 28, 28, 60])
            self.assertTrue(all(c.kwargs["guarded"] for c in moves[1:-1]))
        arm = Mock(pickup_state="grippable")
        arm.inspect.return_value = "clear"
        robot.pick_verified(arm, continuous=True)
        self.assertEqual([c.args[1] for c in arm.pick_rise.call_args_list], [15, 95])

    def test_linear_rotation_changes_only_before_gripping(self):
        for name, speed, rotation, acc, rot_acc in (
                ("SLOT_HOVER", 125., 220., 250., 96.),
                ("SLOT_DOWN", 125., 220., 110., 125.),
                ("SLOT_HOVER", 79.2, 220., 158.4, 79.2),
                ("SLOT_DOWN", 33., 220., 66., 33.),
                ("SLOT_SHALLOW", 13.2, 220., 26.4, 13.2),
                ("SLOT_PROBE", 7., 3.5, 14., 7.),
                ("SLOT_LIFT_1", 28., 14., 56., 28.),
                ("PICK_LIFT", 60., 30., 120., 60.),
                ("SLOT_CLEAR", 36., 18., 72., 36.),
                ("PICK_LIFT", 228., 114., 456., 228.)):
            with self.subTest(name=name, speed=speed):
                self.assertEqual(robot.line_rates(name, speed, fast=True, nojudge=True),
                                 ([speed, rotation], [acc, rot_acc]))
        self.assertEqual(robot.line_rates("SLOT_HOVER", 30., fast=False, nojudge=False),
                         ([30., 30.], [60., 60.]))

    def test_joint_limits_and_jaw_order(self):
        target = [0., 0., 90., 0., 90., 0.]
        limits = Mock(MAX_VEL_J=225., MAX_ACC_J=300.)
        speed, _ = robot.dealer_joint_rates(robot.FAST_JOINT_SPEEDS, 240., limits)
        for invalid in ([220.]*6, [150.]*5, [1.]*5+[float("nan")], [1.]*5+[226.]):
            with self.assertRaises(ValueError):
                robot.dealer_joint_rates(invalid, 220., limits)
        jaw = "tool_serial_write([1])\nwait(1)\n"
        for first, wait in ((False, .35), (True, .25)):
            script = robot.joint_program(target, speed, 240., jaw_command=jaw, release_first=first)
            motion = f"amovej({target}, vel={[150.,150.,180.,220.,220.,220.]}, acc=240.0)\n"
            serial = f"tool_serial_write([1])\nwait({wait})\n"
            self.assertEqual(script, (serial+motion if first else motion+serial)+"mwait(0)\n")

    def test_installed_limits_apply_to_joint_and_combined_commands(self):
        limits = Mock(MAX_VEL_J=120., MAX_ACC_J=240.)
        for acc in (48., 220., 240., 300.):
            limits.check_speed.reset_mock()
            speed, applied = robot.dealer_joint_rates(robot.FAST_JOINT_SPEEDS, acc, limits)
            self.assertEqual(speed, (120.,)*6)
            self.assertEqual(applied, min(acc, 240.))
            self.assertEqual([c.args for c in limits.check_speed.call_args_list], [(120., applied)]*6)
            for jaw in (None, "tool_serial_write([1])\nwait(1)\n"):
                script = robot.joint_program([0.]*6, speed, applied, jaw_command=jaw)
                self.assertIn(f"vel={[120.]*6}, acc={applied}", script)
        limits.check_speed.side_effect = ValueError("dealer rejected")
        with self.assertRaisesRegex(ValueError, "dealer rejected"):
            robot.dealer_joint_rates(robot.FAST_JOINT_SPEEDS, 220., limits)
        limits.MAX_VEL_J = float("nan")
        with self.assertRaises(ValueError):
            robot.dealer_joint_rates(robot.FAST_JOINT_SPEEDS, 220., limits)

    @patch("lima_deal_one.sleep", return_value=None)
    def test_fast_descent_uses_pick_line_without_extra_wait_or_pose_gate(self, sleep):
        arm = Mock()
        hover = robot.FAST_SLOT_ABOVE
        goal = (*hover[:2], 73.0, *hover[3:])
        robot.fast_slot_approach(arm)
        arm.get_tcp.assert_not_called()
        sleep.assert_not_called()
        self.assertEqual([c.args for c in arm.pick_line.call_args_list],
                         [(hover, 125.0, "SLOT_HOVER"), (goal, 125.0, "SLOT_DOWN")])
        self.assertTrue(arm.pick_line.call_args.kwargs["guarded"])
        arm.pick_line.side_effect = RuntimeError("motion stopped")
        with self.assertRaisesRegex(RuntimeError, "motion stopped"):
            robot.fast_slot_approach(arm)
        arm.gripper.close.assert_not_called()

    def test_release_targets_and_pose_feedback(self):
        upper = [-92.862045, 723.571045, 132.623550, 80.481529, 176.953186, -8.368428]
        lower = [24.23, 724, 136.64, 80, 177, -8]
        for side, x, expected in [("A", -77.83, upper), ("B", 21.23, lower)]:
            taught = [x, 724, 116.64, 80, 177, -8]
            target = robot.release_target(side, taught)
            np.testing.assert_allclose(target, expected, atol=1e-6, rtol=0)
            self.assertEqual(taught, [x, 724, 116.64, 80, 177, -8])
            self.assertTrue(robot.release_matches([*target[:5], target[5]+360], target))
            for bad in [None, [], [float("nan")] * 6, [x, *target[1:]],
                        [*target[:5], -7.4], [target[0]+.4, 724.4, *target[2:]]]:
                self.assertFalse(robot.release_matches(bad, target))

    def test_upper_release_never_adds_old_offsets(self):
        measured = [-92.862045, 723.571045, 132.623550, 80.481529, 176.953186, -8.368428]
        self.assertEqual(robot.release_target("A", measured), measured)
        with self.assertRaises(ValueError):
            robot.release_target("A", [float("nan")] * 6)
        with self.assertRaises(ValueError):
            robot.release_target("?", measured)

    def test_correction_then_pick_short_without_extra_feed(self):
        arm = self.deal(["clear", "short", "short", "stable", "clear"])
        self.assertEqual(self.presses(arm), 2)
        self.assertEqual([c.args[0] for c in arm.inspect.call_args_list],
                         ["before", "after", "corrected-1", "probe", "extracted"])
        self.assertEqual(arm.pickup_state, "short")
        arm.approach_slot.assert_not_called()
        self.assertEqual(arm.pick_line.call_args_list[2].args[0][2], robot.FAST_GRASP_Z["short"])
        arm = self.deal(["short", "grippable", "clear"])
        self.assertEqual(self.presses(arm), 1)
        arm.approach_slot.assert_called_once()
        self.assertIn("picked-clear", arm.inspect.call_args.args)

    def test_fast_ready_end_is_tilted_and_pulled_in_the_same_direction(self):
        for end, sign in [("upper", -1), ("lower", 1)]:
            ready = f"angled_ready_{end}"
            for states, presses in [([ready], 0), (["clear", "angled_" + end, ready], 2),
                                    (["short", ready], 1), (["very_short", ready], 1),
                                    (["angled", ready], 0)]:
                with self.subTest(states=states):
                    arm = self.deal(states + ["stable", "clear"])
                    self.assertEqual(self.presses(arm), presses)
                    arm.approach_slot.assert_not_called()
                    path = {c.args[2]: c.args[0] for c in arm.pick_line.call_args_list}
                    grasp = path["SLOT_SHALLOW"]
                    self.assertAlmostEqual(grasp[0], robot.FAST_SLOT_ABOVE[0] + sign*12)
                    self.assertEqual(grasp[1], robot.FAST_SLOT_ABOVE[1])
                    np.testing.assert_allclose(grasp[3:], robot.rotate_about_base_y(robot.SLOT_DOWN[3:], sign*7))
                    self.assertAlmostEqual(path["SLOT_PROBE"][0]-grasp[0], sign*5*np.tan(np.deg2rad(7)))
                    self.assertAlmostEqual(path["SLOT_LIFT_1"][0]-grasp[0], sign*20*np.tan(np.deg2rad(7)))
                    self.assertEqual(path["SLOT_LIFT_1"][:2], path["SLOT_LIFT_4"][:2])
                    self.assertEqual(path["PICK_LIFT"], robot.FAST_PICK_LIFT)
                    for call in arm.pick_line.call_args_list[1:-1]:
                        self.assertTrue(call.kwargs["guarded"])
                    self.assertIn(f"{sign*7:+.1f}°", self.log.getvalue())

    def test_reinspection_uses_new_direction_and_staged_does_not_repress(self):
        arm = self.deal(["angled_upper", "angled_ready_lower", "stable", "clear"])
        self.assertEqual(arm.pickup_state, "angled_ready_lower")
        self.assertGreater(arm.pick_line.call_args_list[0].args[0][0], robot.FAST_SLOT_ABOVE[0])
        arm = self.deal(["angled_ready_lower", "stable", "clear"], staged=True)
        self.assertEqual(self.presses(arm), 0)
        self.assertEqual(arm.inspect.call_args_list[0].args[0], "staged")

    def test_incorrect_gripper_tilt_blocks_descent_or_closing(self):
        for check_index in (0, 1):
            arm = simulate(["angled_ready_lower"])
            expected = robot.short_pick_targets("angled_ready_lower", fast=True)[0]
            arm.get_tcp.side_effect = [expected] * check_index + [robot.FAST_SLOT_DOWN]
            with self.assertRaisesRegex(RuntimeError, "기울기"):
                robot.run_continuous(arm, ["A"], fast=True)
            self.assertEqual(arm.pick_line.call_args.args[2], ("SLOT_HOVER", "SLOT_SHALLOW")[check_index])
            arm.gripper.close.assert_not_called()
            arm.place_and_return.assert_not_called()

    def test_very_short_is_rechecked_after_each_correction(self):
        arm = self.deal(["very_short"] * 6 + ["stable", "clear"])
        self.assertEqual(self.presses(arm), 5)
        self.assertEqual(arm.pickup_state, "very_short")
        self.assertEqual(arm.pick_line.call_args_list[2].args[0][2], robot.FAST_GRASP_Z["very_short"])
        self.assertEqual(arm.inspect.call_args_list[5].args[0], "corrected-5")

    def test_blocked_or_ambiguous_never_picks_or_returns_home_in_fast_batch(self):
        for states in [["unknown"], ["short", "clear"], ["angled_upper"] * 6,
                       ["clear", "angled_lower", "unknown"], ["angled"] * 7,
                       ["clear", "clear"] * robot.MAX_FEED_ATTEMPTS]:
            with self.subTest(states=states):
                arm = simulate(states)
                self.assertFalse(robot.run_continuous(arm, ["B", "A"], fast=True))
                arm.pick.assert_not_called()
                arm.home.assert_not_called()
                arm.place_and_return.assert_not_called()

    def test_unverified_lift_cannot_carry_or_continue_to_next_deal(self):
        for states in [["grippable", "unknown"], ["short", "short", "unknown"],
                       ["angled_ready_upper", "stable", "angled_ready_lower"],
                       ["angled_ready_lower", "stable", "unknown"]]:
            with self.subTest(states=states):
                arm = simulate(states)
                with self.assertRaises(robot.ShortPickMissed):
                    robot.run_continuous(arm, ["B", "A"], fast=True)
                self.assertEqual(arm.gripper.close.call_count, 1)
                self.assertEqual(arm.press_until_card.call_count, 1)
                arm.place_and_return.assert_not_called()
                arm.home.assert_not_called()
                if "short" in states:
                    self.assertEqual(arm.pick_line.call_args.args[2], "SLOT_PROBE")

    def test_retry_same_end_does_not_refeed(self):
        arm = self.deal(["angled_ready_upper", "stable", "angled_ready_upper", "stable", "clear"])
        self.assertEqual(self.presses(arm), 0)
        self.assertEqual(arm.gripper.close.call_count, 2)
        self.assertEqual(arm.inspect.call_args.args, ("extracted", 2))

    def test_twenty_mixed_deals_and_eof(self):
        states = ["clear", "grippable", "clear",
                  "short", "short", "stable", "clear",
                  "angled_upper", "angled_ready_upper", "stable", "clear",
                  "angled_ready_lower", "stable", "clear"]
        arm = simulate(states * 5)
        sides = ["B", "A"] * 10
        self.assertTrue(robot.run_continuous(arm, sides + ["FINISH"], fast=True))
        self.assertEqual([c.args[0] for c in arm.place_and_return.call_args_list], sides)
        self.assertEqual(self.presses(arm), 15)
        self.assertEqual(arm.approach_slot.call_count, 5)
        self.assertEqual(arm.gripper.close.call_count, 20)
        self.assertEqual(self.log.getvalue().count("HALLI_PLACED"), 20)
        arm.home.assert_called_once()
        for commands in [[], ["PAUSE", "B"]]:
            paused = simulate([])
            self.assertIsNone(robot.run_continuous(paused, commands, fast=True))
            paused.home.assert_not_called()
            paused.pick.assert_not_called()

    @station_replay
    def test_batch_uses_actual_project_guest_and_preserves_both_ready_states(self):
        for end in ("upper", "lower"):
            with self.subTest(end=end), tempfile.TemporaryDirectory() as hold:
                stream = MagicMock()
                stream.__enter__.return_value = stream
                stream.wait.return_value = 0
                stream.stdin.closed = False
                stream.stdout = iter(["HALLI_READY", "HALLI_INSPECT B-before-1", "HALLI_INSPECT B-after-1",
                                      "HALLI_INSPECT B-corrected-1-1", "HALLI_INSPECT B-probe-1",
                                      "HALLI_INSPECT B-extracted-1", "HALLI_RELEASE B",
                                      "HALLI_PLACED B", "HALLI_PARKED"])
                camera = BatchCamera(Path(hold), [], [(0, photo("lifted-18-side"))])
                camera.fresh = lambda: True
                camera.inspect = Mock(side_effect=["clear", f"angled_{end}", f"angled_ready_{end}",
                                                   "stable", "clear"])
                frame = photo("straight-18")
                with patch("halli_game.subprocess.Popen", return_value=stream) as start, \
                        patch("fast_deal.new_frames", side_effect=lambda *a: iter([frame])):
                    run_batch(camera, 1)
                self.assertEqual(start.call_args.args[0][-2:], ((PROJECT/"lima_deal_one.py").read_text(), "--fast-batch"))
                self.assertEqual([c.args[0].strip() for c in stream.stdin.write.call_args_list],
                                 ["B", "B-before-1 clear", f"B-after-1 angled_{end}",
                                  f"B-corrected-1-1 angled_ready_{end}", "B-probe-1 stable",
                                  "B-extracted-1 clear", "FINISH"])

    def test_stage_specific_replies_are_closed_to_unknown_results(self):
        self.assertEqual(robot.inspection_reply("B-probe-1", "clear"), "unknown")
        self.assertEqual(robot.inspection_reply("B-after-1", "stable"), "unknown")
        self.assertEqual(robot.inspection_reply("B-picked-clear-1", "grippable"), "unknown")
        self.assertEqual(robot.inspection_reply("A-after-1", "angled_ready"), "unknown")
        self.assertEqual(robot.inspection_reply("A-after-1", "angled_ready_left"), "unknown")

class CameraTiming(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.cam = BatchCamera(self.folder, [(9.99, None)], [(9.98, None)], evidence=Mock())

    def test_frame_during_stop_check_is_not_from_the_future(self):
        clock = [10.0]
        def arrival():
            self.cam.side[-1] = (10.001, None)
            clock[0] = 10.002
            return False
        with patch.object(self.cam, "stopped", side_effect=arrival), \
                patch("fast_deal.monotonic", side_effect=lambda: clock[0]):
            self.assertTrue(self.cam.fresh())

    def test_slow_stop_check_does_not_extend_frame_life(self):
        clock = [10.0]
        def slow_check():
            clock[0] += .36
            return False
        with patch.object(self.cam, "stopped", side_effect=slow_check), \
                patch("fast_deal.monotonic", side_effect=lambda: clock[0]):
            self.assertFalse(self.cam.fresh())

    @patch("fast_deal.monotonic", return_value=10.)
    def test_both_streams_and_stop_are_required(self, _clock):
        for stream in (self.cam.top, self.cam.side):
            for stamp in (9.649, 10.001, float("nan")):
                stream[-1] = (stamp, None)
                self.assertFalse(self.cam.fresh())
            stream.clear()
            self.assertFalse(self.cam.fresh())
            stream.append((9.651, None))
            self.assertTrue(self.cam.fresh())
        (self.folder / "stop").touch()
        self.assertFalse(self.cam.fresh())

    def test_future_frame_is_not_yielded(self):
        with patch("fast_deal.monotonic", side_effect=[10., 10.1, 10.1, 11.]), \
                patch("fast_deal.sleep"):
            self.assertIsNone(next(new_frames([(10.2, np.zeros(1))], .5), None))


@station_replay
class FastPhotos(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.evidence = BatchEvidence()

    def test_reader_registration_is_separate_from_scene_check(self):
        reader = self.evidence.camera
        self.assertEqual(self.evidence.reference_camera.regions["anchor"], [232, 407, 276, 469])
        self.assertEqual(reader.regions["anchor"], [235, 408, 279, 470])
        self.assertEqual(reader.regions["outlet"], [185, 548, 225, 601])
        self.assertEqual(reader.regions["card_strip"], [172, 491, 225, 567])
        boxes = [[439, 410, 516, 522], [452, 543, 526, 631]]
        self.assertEqual(reader.regions["slots"], boxes)
        frame = np.zeros((720, 1280, 3), np.uint8)
        frame[408:470, 235:279] = reader.anchor
        for (x, y, right, bottom), empty in zip(boxes, reader.empty, strict=True):
            frame[y:bottom, x:right] = empty
        self.assertEqual(reader.slots(frame), (("empty", 0), ("empty", 0)))
        self.assertFalse(self.evidence.scene_ok(frame))
        self.assertFalse(self.evidence.scene_ok(frame, lift=True))

    def test_full_strip_uncertainty_cannot_be_overruled_by_tip(self):
        camera = DealVision(PROJECT / "recordings/dealer-camera/profile.json", (1280, 720))
        frame = np.zeros((720,1280,3), np.uint8)
        for key, patch in [("anchor", camera.anchor), ("outlet", camera.outlet_fed[0])]:
            x, y, right, bottom = camera.regions[key]
            frame[y:bottom, x:right] = patch
        self.assertEqual(camera.tip_evidence(camera.outlet_fed[0]), "grippable")
        self.assertEqual(camera.pickup_evidence(frame), "unknown")

    def test_actual_18_19_across_registration_offsets(self):
        camera = self.evidence.camera
        for name, expected in [("short-18", ("short", None)), ("straight-18", ("grippable", None)),
                               ("angled-19", ("angled", "upper"))]:
            frame = photo(name)
            self.assertEqual(camera.pickup_observation(frame), expected)
            dx, dy = camera.dispenser_offset(frame)
            for x in range(-3, 4):
                for y in range(-3, 4):
                    with self.subTest(name=name, x=x, y=y):
                        self.assertEqual(camera.slot_strip_evidence(frame, (dx+x, dy+y)), expected)

    def test_photo_to_fast_pick_and_release_with_simulated_time(self):
        # Replay the actual initial outlets. We have no photo of 19 after a
        # correction, so only the corrected profile is supplied synthetically.
        for initial, widths, expected in [
                ("short-18", None, "grippable"),
                ("angled-19", [12, 13, 11, 5, 4], "angled_ready_upper"),
                ("angled-19", [4, 5, 11, 13, 12], "angled_ready_lower")]:
            with self.subTest(expected=expected), ExitStack() as stack:
                folder = Path(stack.enter_context(tempfile.TemporaryDirectory()))
                cam = BatchCamera(folder, [], [])
                cam.save = Mock()
                clock = [100.]
                stack.enter_context(redirect_stdout(io.StringIO()))
                stack.enter_context(patch("fast_deal.Thread"))
                for module in ("fast_deal", "deal_verification"):
                    stack.enter_context(patch(module + ".monotonic", side_effect=lambda: clock[0]))
                    stack.enter_context(patch(module + ".sleep", side_effect=lambda _: tick()))
                def tick():
                    clock[0] += .1
                    cam.top[:] = [(clock[0], top)]
                    cam.side[:] = [(clock[0], side)]

                top, side = cam.evidence.lever, cam.evidence.held
                replies = []
                def inspect(stage, attempt):
                    nonlocal top, side
                    nonce = f"B-{stage}-{attempt}"
                    if stage == "after":
                        top = photo(initial)
                    elif stage == "corrected-1":
                        top = photo("straight-18")
                    elif stage in ("probe", "extracted", "picked-clear"):
                        top, side = photo("lifted-18-top"), photo("lifted-18-side")
                    tick()
                    with ExitStack() as observation:
                        if stage == "corrected-1" and widths:
                            observation.enter_context(patch.object(cam.evidence.camera, "slot_strip_profile",
                                                      return_value=(widths, [0.]*5, [True]*5)))
                        result = robot.inspection_reply(nonce, cam.inspect(nonce))
                    replies.append((stage, result))
                    return result

                arm = simulate(inspect)
                self.assertTrue(robot.run_continuous(arm, ["B", "FINISH"], fast=True))
                self.assertEqual(replies[:3], [("before", "clear"),
                    ("after", "angled_upper" if widths else "short"), ("corrected-1", expected)])
                self.assertEqual(replies[3:], [("probe", "stable"), ("extracted", "clear")] if widths
                                 else [("picked-clear", "clear")])
                self.assertEqual(arm.pickup_state, expected)
                arm.place_and_return.assert_called_once_with("B")

    def test_card_alone_vs_lifted_lid_vs_empty_grasp(self):
        e = self.evidence
        top, side = photo("lifted-18-top"), photo("lifted-18-side")
        self.assertTrue(e.cover_in_place(top, side))
        self.assertEqual(e.lift_result(top, side, allow_retry=False), "clear")
        self.assertFalse(e.cover_in_place(photo("cover-19-top"), photo("cover-19-side")))
        for pair in [(photo("cover-19-top"), side), (top, photo("cover-19-side")),
                     (photo("cover-19-top"), photo("cover-19-side")), (top, e.empty)]:
            self.assertEqual(e.lift_result(*pair, allow_retry=True), "unknown")
        self.assertEqual(e.lift_result(photo("miss-18-top"), e.empty, allow_retry=True), "short")
        self.assertEqual(e.lift_result(photo("miss-18-top"), e.empty, allow_retry=False), "unknown")

    def test_frozen_scene_or_stale_frames_cannot_authorize_a_pick(self):
        with tempfile.TemporaryDirectory() as folder:
            camera = BatchCamera(Path(folder), [(0, photo("straight-18"))], [(0, self.evidence.held)])
            self.assertEqual(camera.inspect("A-after-1"), "unknown")
            camera.fresh = lambda: True
            with self.assertRaises(RuntimeError):
                camera.check_scene(np.zeros_like(self.evidence.lever))
            self.assertTrue(camera.stopped())
