import unittest
from station_replay import station_replay
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, call, patch
import cv2
import numpy as np
import nojudge as n


class Switches(unittest.TestCase):
    def test_startup_receipt_does_not_open_gate(self):
        board, receive = Mock(), Mock()
        board.in_waiting=2
        board.read_until.side_effect=[b"rst:0x1 (POWERON_RESET)\r\n",b"B1\n"]
        self.assertEqual(n.button(board, receive=receive), "B1")
        self.assertEqual(receive.call_args_list,[call(b"rst:0x1 (POWERON_RESET)"),call(b"B1")])
        board.write.assert_not_called()

    def test_press_only_on_signal(self):
        for wire in ("B1","B2"):
            board, tap, camera = Mock(), Mock(), Mock()
            board.in_waiting = 3
            board.read_until.return_value = wire.encode()+b"\r\n"
            with patch.object(n, "actuate") as gate:
                n.respond(board, {"decision":"review"}, tap, camera)
                gate.assert_called_once_with(board, wire, camera)
            tap.assert_not_called()

    def test_five_needs_switch(self):
        board, tap, camera = Mock(), Mock(), Mock()
        with patch.object(n, "button", side_effect=[None,None]), patch.object(n,"record"):
            self.assertFalse(n.respond(board,{"decision":"press"},tap,camera))
            tap.assert_called_once()
            board.write.assert_not_called()

    def test_five_and_switch(self):
        board, tap, camera = Mock(), Mock(), Mock()
        with patch.object(n,"button",side_effect=[None,"B2"]), patch.object(n,"actuate") as gate:
            n.respond(board,{"decision":"press"},tap,camera)
            tap.assert_called_once()
            gate.assert_called_once_with(board,"B2",camera)

    def test_garbage(self):
        board=Mock()
        board.in_waiting=0
        self.assertIsNone(n.button(board))
        for word in ["DONE","B3","",None]:
            self.assertFalse(n.actuate(board,word,Mock()))
        board.write.assert_not_called()


@station_replay
class GateReplay(unittest.TestCase):
    """Replay the IDE cycle and the failed second deal, without opening a device."""
    @staticmethod
    def ide_image(file):
        path = n.CAMERA.parent / "gate-check/20261217-reflash-Nn5m43" / file
        image = np.zeros((720, 1280, 3), np.uint8)
        image[293:713, 355:733] = cv2.imread(str(path))
        return image

    def replay(self, before, opened, returns, wire, *, done=2.5):
        camera = Mock(seq=2, top=[(0., before)])
        clock = [0.]
        def receive(size):
            clock[0] += .125
            camera.top.append((clock[0], opened if clock[0] < 2 else before))
            return b"DONE\r\n" if clock[0] == done else b""
        self.board = Mock()
        self.board.read_until.side_effect = receive
        with patch.object(n, "monotonic", side_effect=lambda: clock[0]), \
                patch.object(n, "new_frames", return_value=iter(returns)), \
                patch.object(n, "record") as self.events:
            return n.actuate(self.board, wire, camera)

    def test_both_switches_one_dump_with_automatic_return(self):
        before, opened, closing, closed = map(self.ide_image,
            ("before.jpg", "gate-1965.jpg", "gate-3069.jpg", "gate-4763.jpg"))
        for wire in ("B1", "B2"):
            self.assertTrue(self.replay(before, opened, [closing, closed], wire))
            self.board.write.assert_called_once_with(b"DUMP\n")
            self.assertEqual(self.events.call_args.args[1], "GATE_DONE")
            self.assertEqual(self.events.call_args.kwargs["wire"], wire)

    def test_ack_without_motion_never_reports_success(self):
        folder = n.CAMERA / "nojudge-2rph78wt"
        before, opened, after = [cv2.imread(str(folder / f"gate-02-{part}.jpg"))
                                 for part in ("before", "open", "after")]
        with self.assertRaisesRegex(RuntimeError, "개폐 영상"):
            self.replay(before, opened, [after], "B1")
        self.board.write.assert_called_once_with(b"DUMP\n")
        self.assertEqual(self.events.call_args.args[1], "GATE_UNVERIFIED")

    def test_cards_behind_gate_do_not_mask_closed_rim(self):
        folder = n.CAMERA / "nojudge-wyebqe12"
        before,opened,after = [cv2.imread(str(folder/f"gate-04-{p}.jpg"))
                               for p in ("before","open","after")]
        self.assertGreater(n.blade_change(before,after),10)
        self.assertTrue(self.replay(before,opened,[after],"B1"))
        partial = after.copy()
        partial[550:621] = opened[550:621]
        with self.assertRaisesRegex(RuntimeError,"개폐 영상"):
            self.replay(before,opened,[partial],"B1")

    def test_early_or_missing_receipt_or_missing_return_never_retries(self):
        before = self.ide_image("before.jpg")
        opened = self.ide_image("gate-1965.jpg")
        for done, error in ((.125, "이른 DONE"), (None, "응답 없음"), (2.5, "개폐 영상")):
            with self.assertRaisesRegex(RuntimeError, error):
                self.replay(before, opened, [opened], "B2", done=done)
            self.board.write.assert_called_once_with(b"DUMP\n")


class DirectRelease(unittest.TestCase):
    def test_resume_descent_checks_physical_orientation_near_downward_pose(self):
        from lima_deal_one import slot_descent_pose_matches

        stopped = [-7.49, 522.43, 103.86, 20.01, 177.63, 112.77]
        self.assertTrue(slot_descent_pose_matches(stopped))
        for axis, delta in ((0, .6), (2, -31.), (4, .6), (5, .6)):
            invalid = stopped.copy()
            invalid[axis] += delta
            self.assertFalse(slot_descent_pose_matches(invalid))

    def test_resume_interrupted_descent_without_feeding_again(self):
        from lima_deal_one import FAST_GRASP_Z, run_continuous

        args = SimpleNamespace(first="A", next_card=7, count=7, from_open_a=False,
                               staged=False, reach_10mm=True, b_pitch_3deg=True, resume_descent=True)
        camera, proc = Mock(), MagicMock()
        proc.wait.return_value = 0

        def reply(process, marker):
            if marker == "HALLI_PLACED B":
                camera.release = "B"

        with patch.object(n, "LimaDealer") as factory, patch.object(n, "record"), \
                patch.object(n, "DealCheck"), patch.object(n, "respond"):
            dealer = factory.return_value
            dealer._command.return_value = ["bash", "-lc", "exec python3"]
            dealer._start.return_value.__enter__.return_value = proc
            dealer._read_until.side_effect = reply
            n.run_batch(camera, Mock(), Mock(), args)
            self.assertIn("--resume-descent", dealer._start.call_args.args)
        commands = [entry.args[0].strip() for entry in proc.stdin.write.call_args_list]
        self.assertEqual(commands, ["DESCEND B", "FINISH"])
        arm = Mock(at="SLOT_DESCENT")
        arm.locate.return_value = ("HOME", [])
        arm.inspect.side_effect = ["grippable", "clear"]
        self.assertTrue(run_continuous(arm, commands, fast=True, resume_descent=True))
        arm.press_until_card.assert_not_called()
        arm.approach_slot.assert_not_called()
        pose, speed, name = arm.pick_line.call_args.args
        self.assertEqual((pose[2], speed, name), (FAST_GRASP_Z["grippable"], 20., "SLOT_DOWN"))
        self.assertTrue(arm.pick_line.call_args.kwargs["guarded"])
        arm.place_and_return.assert_called_once_with("B")

    def test_resume_third_with_a_card_in_the_gripper(self):
        from lima_deal_one import run_continuous

        args = SimpleNamespace(first="A", next_card=3, count=20, from_open_a=False,
                               staged=False, reach_10mm=True, b_pitch_3deg=True, resume_held=True)
        camera, proc = Mock(), MagicMock()
        proc.wait.return_value = 0

        def reply(process, marker):
            if marker.startswith("HALLI_PLACED "):
                camera.release = marker.split()[-1]

        with patch.object(n, "LimaDealer") as factory, patch.object(n, "record"), \
                patch.object(n, "DealCheck"), patch.object(n, "respond") as respond:
            dealer = factory.return_value
            dealer._command.return_value = ["bash", "-lc", "exec python3"]
            dealer._start.return_value.__enter__.return_value = proc
            dealer._read_until.side_effect = reply
            n.run_batch(camera, Mock(), Mock(), args)
            self.assertEqual(dealer._start.call_args.args[-3:], ("--resume-held", "B", "--nojudge"))
            self.assertEqual(respond.call_count, 18)
        commands = [entry.args[0].strip() for entry in proc.stdin.write.call_args_list]
        self.assertEqual(commands, ["HELD B", "A"] + ["B", "A"]*8 + ["FINISH"])
        arm = Mock(at="PICK_LIFT")
        arm.locate.return_value = ("HOME", [])
        arm.inspect.return_value = "clear"
        self.assertTrue(run_continuous(arm, commands, fast=True, held_side="B"))
        arm.inspect.assert_called_once_with("picked-clear", 1)
        self.assertEqual(arm.pick.call_count, 17)
        self.assertEqual(arm.place_and_return.call_args_list, [call("B"), call("A")]*9)

    def test_fast_twenty_pitch_only_on_physical_b(self):
        import lima_deal_one as robot
        args = SimpleNamespace(first="A", next_card=1, count=20, from_open_a=False,
                               staged=False, reach_10mm=True, b_pitch_3deg=True)
        camera, proc, board, tap = Mock(), MagicMock(), Mock(), Mock()
        proc.wait.return_value = 0
        def reply(process, marker):
            if marker.startswith("HALLI_PLACED "):
                camera.release = marker.split()[-1]
        with patch.object(n, "LimaDealer") as factory, patch.object(n, "record"), \
                patch.object(n, "DealCheck"), patch.object(n, "respond") as respond:
            dealer = factory.return_value
            dealer._command.side_effect = lambda mode: ["bash", "-lc", "exec python3", mode]
            dealer._start.return_value.__enter__.return_value = proc
            dealer._read_until.side_effect = reply
            n.run_batch(camera, board, tap, args)
            self.assertEqual(dealer._start.call_args.args[3:],
                             ("--fast-batch","--reach-10mm","--b-pitch-3deg","--nojudge"))
            self.assertEqual(proc.stdin.write.call_args_list, [call("B\n"), call("A\n")]*10+[call("FINISH\n")])
            self.assertEqual(respond.call_count, 20)
        taught = [21.23, 727.49, 116.65, 72.87, 176.89, -16.03]
        self.assertEqual(robot.direct_release_plan("B",taught,True),
                         (robot.direct_release("B",taught),robot.DIRECT_JOINTS["B"]))
        target, joints = robot.direct_release_plan("A",taught,True)
        self.assertEqual(target[:3], robot.direct_release("A",taught)[:3])
        self.assertEqual(tuple(target[3:]), robot.TRIAL_B_ORIENTATION)
        self.assertEqual(joints, robot.TRIAL_B_JOINTS)

    def test_b_pitch_trial_only_deals_one_card_without_switches(self):
        args = SimpleNamespace(first="B", next_card=1, count=1, from_open_a=False,
                               staged=False, reach_10mm=True, b_pitch_trial=True)
        camera, proc = Mock(), MagicMock()
        proc.wait.return_value = 0

        def reply(process, marker):
            if marker == "HALLI_PLACED A":
                camera.release = "A"

        with patch.object(n, "LimaDealer") as factory, patch.object(n, "record") as log, \
                patch.object(n, "DealCheck"), patch.object(n, "respond") as respond:
            dealer = factory.return_value
            dealer._command.side_effect = lambda mode: ["bash", "-lc", "exec python3", mode]
            dealer._start.return_value.__enter__.return_value = proc
            dealer._read_until.side_effect = reply
            n.run_batch(camera, None, None, args)
            self.assertIn("--fast-batch", dealer._start.call_args.args)
            self.assertIn("--b-pitch-trial", dealer._start.call_args.args)
            self.assertIn("--reach-10mm", dealer._start.call_args.args)
            self.assertEqual(proc.stdin.write.call_args_list, [call("A\n"), call("FINISH\n")])
            log.assert_any_call(camera.folder, "PLACED", n=1, physical="B")
            self.assertEqual(log.call_args, call(camera.folder, "HOME"))
            respond.assert_not_called()
            with self.assertRaises(ValueError):
                n.run_batch(camera, Mock(), None, args)
            with self.assertRaises(ValueError):
                n.run_batch(camera, None, Mock(), args)
            args.count = 2
            with self.assertRaises(ValueError):
                n.run_batch(camera, None, None, args)
            dealer._start.assert_called_once()

    def test_b_trial_rotation_is_three_degrees_about_base_x(self):
        import numpy as np
        from lima_deal_one import direct_release, TRIAL_B_ORIENTATION

        def zyz(angles):
            a, b, c = np.deg2rad(angles)
            def rz(t):
                s, co = np.sin(t), np.cos(t)
                return np.array([[co, -s, 0], [s, co, 0], [0, 0, 1]])
            s, co = np.sin(b), np.cos(b)
            return rz(a) @ np.array([[co, 0, s], [0, 1, 0], [-s, 0, co]]) @ rz(c)

        t = np.deg2rad(3)
        rx = np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]])
        base = direct_release("A", [0.] * 6)
        np.testing.assert_allclose(zyz(TRIAL_B_ORIENTATION), rx @ zyz(base[3:]), atol=1e-6)

    def test_held_then_twenty(self):
        from lima_deal_one import run_continuous
        args = SimpleNamespace(first="A",next_card=1,count=20,finish_held_b=True,
                               from_open_a=False,staged=False,reach_10mm=True)
        camera, proc, arm = Mock(), MagicMock(), Mock(at="PICK_LIFT")
        proc.wait.return_value=0
        arm.locate.return_value=("HOME",[])
        arm.inspect.return_value="clear"
        def reply(process,marker):
            if marker.startswith("HALLI_PLACED "):
                camera.release=marker.split()[-1]
        with patch.object(n,"LimaDealer") as factory,patch.object(n,"record"), \
                patch.object(n,"DealCheck"),patch.object(n,"respond") as respond:
            dealer=factory.return_value
            dealer._command.return_value=["bash","-lc","exec python3"]
            dealer._start.return_value.__enter__.return_value=proc
            dealer._read_until.side_effect=reply
            n.run_batch(camera,Mock(),Mock(),args)
            self.assertIn("--finish-held-b",dealer._start.call_args.args)
            self.assertEqual(respond.call_count,21)
        requests=[c.args[0].strip() for c in proc.stdin.write.call_args_list]
        self.assertEqual(requests,["HELD A"]+["B","A"]*10+["FINISH"])
        self.assertTrue(run_continuous(arm,requests,fast=True,held_b=True))
        arm.inspect.assert_called_once_with("picked-clear",1)
        self.assertEqual(arm.press_until_card.call_count,20)
        self.assertEqual(arm.pick.call_count,20)
        self.assertEqual(arm.place_and_return.call_args_list,[call("A")]+[call("B"),call("A")]*10)
        arm.home.assert_called_once_with()

    def test_resume_ninth(self):
        for staged in (True, False):
            camera = Mock()
            args = SimpleNamespace(first="B", next_card=9, count=10,
                                   from_open_a=False, staged=staged, reach_10mm=True)
            proc = MagicMock()
            proc.wait.return_value = 0
            def reply(process, marker):
                if marker.startswith("HALLI_PLACED "):
                    camera.release = marker.split()[-1]
            with patch.object(n, "LimaDealer") as factory, patch.object(n,"DealCheck"), \
                    patch.object(n, "record") as log, patch.object(n,"respond"):
                dealer = factory.return_value
                dealer._command.return_value = ["bash","-lc","exec python3"]
                dealer._start.return_value.__enter__.return_value = proc
                dealer._read_until.side_effect = reply
                n.run_batch(camera, Mock(), Mock(), args)
                cmd = dealer._start.call_args.args
                self.assertEqual("--staged" in cmd, staged)
                self.assertIn("--reach-10mm", cmd)
                self.assertEqual(proc.stdin.write.call_args_list,
                                 [call("PICK A\n" if staged else "A\n"),call("B\n"),call("FINISH\n")])
                self.assertEqual([entry.kwargs for entry in log.call_args_list
                                  if entry.args[1] == "PLACED"],
                                 [dict(n=9,physical="B"),dict(n=10,physical="A")])
                self.assertEqual(log.call_args,call(camera.folder,"HOME"))

    def test_endpoints(self):
        from lima_deal_one import release_target, direct_release
        taught = [21.235569,727.491089,116.650757,72.872154,176.889389,-16.03461]
        for side,y in (("A",733.571045),("B",737.491089)):
            baseline=release_target(side,taught)
            tip=direct_release(side,taught)
            self.assertAlmostEqual(tip[1],y)
            self.assertEqual(tip[4],baseline[4]-2)
            for i in (0,2,3,5):
                self.assertEqual(tip[i],baseline[i])
            self.assertEqual(direct_release(side,taught),tip)
