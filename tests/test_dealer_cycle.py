from copy import deepcopy
from functools import cached_property
import unittest
from unittest.mock import MagicMock, Mock, call, patch

import cv2
import numpy as np

from console.doosan_feedback import command_stream_sample
from deal_verification import DealCheck, DealVision
from halli_game import CameraTable, LimaDealer, PROJECT
from lima_deal_one import (
    MAX_FEED_ATTEMPTS, SHALLOW_PICK_COLUMN, SLOT_DOWN, dispense_verified, run_continuous, short_pick_lift,
    short_pick_targets,
)


class DealerCycleTests(unittest.TestCase):
    @cached_property
    def camera(self):
        profile = PROJECT / 'recordings/dealer-camera/profile.json'
        if not profile.is_file():
            self.skipTest('Requires the local dealer camera fixtures')
        return DealVision(profile, (1280, 720))

    def test_occluded_fifth_needs_an_ink_fragment(self):
        camera = self.camera
        sample = PROJECT / 'recordings/card-samples/innomaker-rail-five-circles.png'
        if not sample.is_file():
            self.skipTest('Requires the local five-circle card fixture')
        patch = cv2.imread(str(sample))
        self.assertEqual(camera.read_slot(patch, camera.empty[0]), ('circle', 5))
        no_fragment = patch.copy()
        no_fragment[39:54, 60:70] = patch[55:70, 60:70]
        self.assertNotEqual(camera.read_slot(no_fragment, camera.empty[0]), ('circle', 5))

    def test_four_circles_in_square(self):
        patch = self.camera.empty[0].copy()
        for pt in [(15, 35), (39, 35), (15, 60), (39, 60)]:
            cv2.circle(patch, pt, 6, (130, 63, 36), -1)
        self.assertEqual(self.camera.read_slot(patch, self.camera.empty[0]), ('circle', 4))

    def test_three_pixel_tray_shift_keeps_slots_readable(self):
        camera = self.camera
        frame = np.zeros((720, 1280, 3), np.uint8)
        x, y, right, bottom = camera.regions["anchor"]
        frame[y:bottom, x:right] = camera.anchor
        for box, ref in zip(camera.regions["slots"], camera.empty):
            x, y, right, bottom = box
            frame[y:bottom, x-3:right-3] = ref
        self.assertEqual(camera.slots(frame), (("empty", 0), ("empty", 0)))
        frame[y+20:y+60, x+10:x+50] = 0
        self.assertEqual(camera.slots(frame)[1], ("unknown", 0))

    @patch("lima_deal_one.sleep")
    def test_strokes_follow_verified_feeder_state(self, dwell):
        for sequence, attempts, expected in [
            (['grippable'], 0, True),
            (['clear','grippable'], 1, True),
            (['clear','clear','clear','grippable'], 2, True),
            (['clear','clear'] * MAX_FEED_ATTEMPTS, MAX_FEED_ATTEMPTS, False),
            (['clear','clear'] * 6 + ['clear','grippable'], 7, True),
            (['clear','unknown'], 1, False),
            (['unknown'], 0, False),
            (['clear','angled','angled','grippable'], 2, True),
            (['clear','angled','grippable'], 1, True),
            (['clear','angled','unknown'], 1, False),
            (['clear','angled','angled','angled','grippable'], 3, True),
            (['clear','angled','angled','unknown'], 2, False),
            (['clear','angled','angled','clear'], 2, False),
            (['clear','angled','angled'] + ['angled'] * 4 + ['grippable'], 6, True),
            (['clear','angled','angled'] + ['angled'] * 5 + ['grippable'], 6, False),
            (['angled'] * 7 + ['grippable'], 5, False),
            (['angled','angled','grippable'], 1, True),
            (['clear','clear'] * 7 + ['clear','angled','angled','grippable'], 9, True),
            (['clear','clear','grippable'], 1, True),
            (['short', 'short'], 1, True),
            (['short', 'grippable'], 1, True),
            (['short', 'clear'], 1, False),
            (['short', 'unknown'], 1, False),
            (['clear', 'short', 'short'], 2, True),
            (['clear', 'short', 'grippable'], 2, True),
            (['angled_ready_upper'], 0, True),
            (['very_short', 'angled_ready_lower'], 1, True),
            (['angled', 'short', 'short'], 1, True),
            (['angled_upper'] * 6, 5, False),
            (['angled_lower', 'angled_ready_upper'], 1, True),
            (['very_short', 'short'], 1, True),
            (['very_short'] * 5 + ['short'], 5, True),
            (['very_short'] * 6, 5, True),
            (['very_short'] * 5 + ['unknown'], 5, False),
            (['clear', 'very_short', 'short'], 2, True),
        ]:
            with self.subTest(sequence=sequence):
                arm = Mock()
                arm.inspect.side_effect = sequence
                self.assertEqual(dispense_verified(arm), expected)
                self.assertEqual(sum(c.args[0]=='PRESS_DOWN' for c in arm.movej.call_args_list), attempts)

    def test_staged_card_can_be_picked_without_another_lever_stroke(self):
        for state, expected in [("short", True), ("very_short", True), ("angled", False),
                                ("angled_lower", False), ("angled_upper", False),
                                ("angled_ready_upper", True), ("angled_ready_lower", True),
                                ("grippable", True), ("unknown", False), ("clear", False)]:
            with self.subTest(state=state):
                arm = Mock()
                arm.inspect.return_value = state
                self.assertEqual(dispense_verified(arm, retry_staged=True), expected)
                self.assertEqual(arm.movej.call_args_list, [call("PRESS_ABOVE"), call("PRESS_AWAY")])
                if expected:
                    self.assertEqual(arm.pickup_state, state)

    def test_outlet_geometry_distinguishes_retry_from_unknown(self):
        camera = deepcopy(self.camera)
        camera.regions.pop("card_strip")  # Legacy tip-only camera.
        frame = np.zeros((720,1280,3), np.uint8)
        def insert(key, patch):
            x,y,X,Y = camera.regions[key]
            frame[y:Y,x:X] = patch
        insert("anchor", camera.anchor)
        for patch,expected in [(camera.outlet_empty,"clear"),(camera.outlet_fed[0],"grippable"),
                               (camera.outlet_fed[1],"angled"),(np.zeros_like(camera.outlet_empty),"unknown")]:
            insert("outlet",patch)
            self.assertEqual(camera.pickup_evidence(frame), expected)
        ref = camera.outlet_fed[0]
        shifted = cv2.warpAffine(ref, np.float32([[1,0,-2],[0,1,-1]]),
                                 ref.shape[1::-1], borderMode=cv2.BORDER_REPLICATE)
        insert("outlet", shifted)
        self.assertEqual(camera.pickup_evidence(frame), "grippable")
        check = DealCheck(camera, frame, 0, allow_staged_card=True)
        check.see_feed(frame)
        check.see_feed(frame)
        self.assertTrue(check.feed_seen)

    def test_successive_placements_return_to_lever_then_park_once(self):
        arm = Mock()
        arm.locate.return_value = ("HOME", [])
        inspected_slots = []

        def feed_card():
            inspected_slots.append(arm.deal_side)
            return True

        arm.press_until_card.side_effect = feed_card
        self.assertTrue(run_continuous(arm, ["A\n", "B\n"]))
        self.assertEqual(inspected_slots, ["A", "B"])
        self.assertEqual(arm.mock_calls, [
            call.press_until_card(), call.pick(), call.place("A"), call.return_to_lever(),
            call.press_until_card(), call.pick(), call.place("B"), call.return_to_lever(),
            call.home(), call.locate(),
        ])

    def test_no_card_parks_without_grasp_or_placement(self):
        arm = Mock()
        arm.press_until_card.return_value = False
        self.assertFalse(run_continuous(arm, ["A\n", "B\n"]))
        self.assertEqual(arm.mock_calls, [call.press_until_card(), call.home()])

    def test_continuous_host_reuses_guest_and_checks_park(self):
        guest = MagicMock()
        guest.__enter__.return_value = guest
        guest.poll.return_value = None
        guest.wait.return_value = 0
        guest.stdin.closed = False
        guest.stdout = iter(["HALLI_READY\n", "HALLI_INSPECT A-before-1\n",
                             "HALLI_PLACED A\n", "HALLI_PLACED B\n", "HALLI_PARKED\n"])
        inspect = Mock(return_value="angled_lower")
        with patch("halli_game.subprocess.Popen", return_value=guest) as start:
            with LimaDealer(inspect, continuous=True) as dealer:
                dealer.wait_for_open("A")
                self.assertTrue(dealer.ready_at_lever)
                dealer.wait_for_open("B", retry_staged=True)
            self.assertFalse(dealer.ready_at_lever)
        start.assert_called_once()
        inspect.assert_called_once_with("A-before-1")
        self.assertEqual(guest.stdin.write.call_args_list,
                         [call("A\n"), call("A-before-1 angled_lower\n"), call("PICK B\n")])
        guest.stdin.close.assert_called_once()

    def test_three_protrusion_levels_at_calibrated_slot(self):
        camera = self.camera
        frame = np.zeros((720, 1280, 3), np.uint8)
        x, y, right, bottom = camera.regions["anchor"]
        frame[y:bottom, x:right] = camera.anchor
        x, y, right, bottom = camera.regions["card_strip"]
        for width, color, expected in [
            (0, (18, 9, 8), "clear"),
            (2, (50, 10, 10), "very_short"),
            (7, (18, 9, 8), "short"),
            (16, (18, 9, 8), "grippable"),
        ]:
            with self.subTest(width=width):
                frame[y:bottom, x:right] = (132, 38, 12)
                for row in range(y, bottom):
                    edge = x + round(22 + .31 * (row - y))
                    frame[row, edge-width:edge] = color
                self.assertEqual(camera.pickup_evidence(frame), expected)

    def test_skewed_card_reports_which_end_is_exposed(self):
        camera = self.camera
        frame = np.zeros((720, 1280, 3), np.uint8)
        x, y, right, bottom = camera.regions["anchor"]
        frame[y:bottom, x:right] = camera.anchor
        x, y, right, bottom = camera.regions["card_strip"]
        for widths, state, end in [((12, 18, 19, 0, 0), "angled", "upper"),
                                   ((0, 0, 19, 18, 12), "angled", "lower"),
                                   ((8, 7, 5, 2, 1), "angled", "upper"),
                                   ((1, 2, 5, 7, 8), "angled", "lower"),
                                   ((12, 13, 11, 5, 4), "angled_ready", "upper"),
                                   ((4, 5, 11, 13, 12), "angled_ready", "lower"),
                                   ((10, 17, 25, 10, 0), "angled", "upper"),
                                   ((0, 10, 25, 17, 10), "angled", "lower"),
                                   ((4, 4, 1, 0, 0), "angled", "upper"),
                                   ((0, 0, 1, 4, 4), "angled", "lower")]:
            with self.subTest(widths=widths, end=end):
                frame[y:bottom, x:right] = (132, 38, 12)
                for row, centre, width in zip((2, 17, 37, 57, 73), (23, 27, 34, 40, 45), widths):
                    edge = x + centre + 3
                    frame[y+row-2:y+row+3, edge-width:edge] = (18, 9, 8)
                self.assertEqual(camera.pickup_observation(frame), (state, end))
                self.assertEqual(camera.outlet(frame), "visible")

    def test_pick_targets_follow_exposed_end_along_same_vertical_slot(self):
        center_x, slit_y = SHALLOW_PICK_COLUMN
        self.assertLess(short_pick_targets("angled_upper")[0][0], center_x)
        self.assertGreater(short_pick_targets("angled_lower")[0][0], center_x)
        for state in ("short", "very_short"):
            with self.subTest(state=state):
                for target in short_pick_targets(state):
                    self.assertEqual(target[1], slit_y)
                    self.assertEqual(target[3:], SLOT_DOWN[3:])
        for state, direction in [("angled_ready_upper", -1), ("angled_ready_lower", 1)]:
            with self.subTest(state=state):
                grasp = short_pick_targets(state)[0]
                self.assertGreater(direction * (grasp[0] - center_x), 0)
                self.assertEqual(grasp[1], slit_y)
                self.assertNotEqual(grasp[3:], SLOT_DOWN[3:])
                probe = short_pick_lift(grasp, state, grasp[2] + 5.0)
                self.assertGreater(direction * (probe[0] - grasp[0]), 0)
                self.assertEqual(probe[1], slit_y)
                self.assertEqual(probe[3:], grasp[3:])
                self.assertEqual(short_pick_lift(grasp, state, grasp[2] + 20.0)[:2],
                                 short_pick_lift(grasp, state, grasp[2] + 40.0)[:2])

    def test_dispenser_uses_its_fixed_anchor_for_small_image_shifts(self):
        camera = deepcopy(self.camera)
        camera.regions.pop("card_strip")
        for dx, dy, expected in [(2, -1, "grippable"), (12, 0, "unknown")]:
            with self.subTest(dx=dx, dy=dy):
                frame = np.zeros((720, 1280, 3), np.uint8)
                for key, patch in [("anchor", camera.anchor), ("outlet", camera.outlet_fed[0])]:
                    x, y, right, bottom = camera.regions[key]
                    frame[y+dy:bottom+dy, x+dx:right+dx] = patch
                self.assertEqual(camera.pickup_evidence(frame), expected)

    def test_only_bytes_consumed_by_the_driver_count_as_command_feedback(self):
        def socket_info(queued, received, process="ros2_control_no"):
            return (f'{queued} 0 192.168.137.51:37764 192.168.137.100:12345 '
                    f'users:(("{process}",pid=1502,fd=18))\n'
                    f' cubic rto:204 bytes_received:{received} cwnd:7\n')

        # ss omits lastrcv when the last packet arrived within this millisecond.
        initial = command_stream_sample(socket_info(0, 88187))
        self.assertIsNotNone(initial)
        self.assertEqual(command_stream_sample(socket_info(93440, 181627)), initial)
        self.assertGreater(command_stream_sample(socket_info(0, 181627))[1], initial[1])
        self.assertIsNone(command_stream_sample(socket_info(0, 181627, "read_joint_sample")))
        self.assertIsNone(command_stream_sample(""))

    def test_previous_round_five_is_not_scored_again(self):
        table = CameraTable([], [])
        table.check = Mock()
        table.collected = [('circle',5), ('bar',2)]
        table.await_verified_card = lambda: (
            {'decision':'press','cards':(('triangle',2),('bar',2))}, np.zeros((1,1),np.uint8))
        table.classify_card(0)
        self.assertEqual(table.verified_cards, (('triangle',2), ('empty',0)))
        # The next round may also reveal the same printed value as an old card.
        table.await_verified_card = lambda: (
            {'decision':'hold','cards':(('triangle',2),('bar',2))}, np.zeros((1,1),np.uint8))
        table.classify_card(1)
        self.assertEqual(table.verified_cards,(('triangle',2), ('bar',2)))
