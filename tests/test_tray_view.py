import unittest
from station_replay import station_replay
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import cv2 as cv
from nojudge import RecordingCamera
from tray_view import CAMERA, TrayView, a_card_edges


@station_replay
class TrayViewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.e = TrayView()

    def test_replay_lifts(self):
        paths = [*sorted((CAMERA / 'supervised-k4tyl4li').glob('*picked-clear-1-top.jpg')),
                 CAMERA/'supervised-65pa3isw/04-B-picked-clear-1-top.jpg',
                 CAMERA/'supervised-8_cly620/05-A-picked-clear-1-top.jpg',
                 CAMERA/'supervised-j68lyogg/06-B-picked-clear-1-top.jpg']
        self.assertEqual(len(paths), 6)
        for p in paths:
            frame = cv.imread(str(p))
            self.assertTrue(self.e.scene_ok(frame, True), p)
            self.assertEqual(self.e.lift_result(frame, self.e.front, allow_retry=False), 'clear', p)

    def test_distinguish(self):
        for path in [CAMERA/'trayA-y9ax80eb/top.jpg', CAMERA/'trayA-ubjmss2x/top.jpg']:
            frame = cv.imread(str(path))
            self.assertEqual(self.e.camera.pickup_observation(frame)[0], 'clear')
            self.assertEqual(self.e.lift_result(frame, self.e.front, allow_retry=True), 'unknown')
        for path in [CAMERA/'supervised-s6mepef4/06-B-after-1-outlet.jpg',
                     *sorted((CAMERA/'supervised-k4tyl4li').glob('*-after-1-outlet.jpg'))]:
            frame = cv.imread(str(path))
            self.assertEqual(self.e.camera.pickup_observation(frame)[0], 'grippable')
            self.assertEqual(self.e.lift_result(frame, self.e.front, allow_retry=False), 'unknown')
        for name in ('cover-19','miss-18'):
            frame = cv.imread(str(Path(__file__).parent/'fixtures'/f'dealer-{name}-top.jpg'))
            self.assertEqual(self.e.lift_result(frame, self.e.front, allow_retry=True), 'unknown')

    def test_release(self):
        def sample(n):
            return a_card_edges(cv.imread(str(CAMERA/'trayA-y9ax80eb'/f'side-{n:04d}.jpg')))
        self.assertAlmostEqual(sample(151)['mid_px'],383.5,delta=1)
        self.assertLess(sample(174)['mid_px'],sample(151)['mid_px'])
        self.assertIsNone(sample(269))

    def test_taper_and_interruption(self):
        for name in ('trayA-iim5c4di','trayA-m3au1q1a'):
            top,side = [cv.imread(str(CAMERA/name/file)) for file in ('top.jpg','side.jpg')]
            self.assertTrue(self.e.scene_ok(top))
            self.assertEqual(self.e.camera.pickup_observation(top)[0], 'unknown')
            self.assertEqual(self.e.supply(top,side), 'grippable')
            self.assertEqual(self.e.supply(top,self.e.front), 'unknown')
        self.assertFalse(self.e.scene_ok(cv.imread(str(CAMERA/'nojudge-ri68mf3_/scene-change.jpg'))))

    def test_after_clearing_b(self):
        self.assertTrue(self.e.scene_ok(cv.imread(str(CAMERA/'nojudge-_a7xen_0/scene-change.jpg'))))
        self.assertFalse(self.e.scene_ok(cv.imread(str(CAMERA/'nojudge-v6605ekb/scene-change.jpg'))))

    def test_nojudge_accepts_background_changes_and_honors_stop(self):
        recordings = (
            ("nojudge-q7ko05tt", "trayA-w2ka8_6y"),
            ("nojudge-cegtzc8e", "trayA-4sp7kl1f"),
        )
        for overhead, front in recordings:
            with self.subTest(overhead=overhead), TemporaryDirectory() as temp:
                folder = Path(temp)
                top = cv.imread(str(CAMERA / overhead / "scene-change.jpg"))
                side = cv.imread(str(CAMERA / front / "side.jpg"))
                camera = RecordingCamera(folder, [(1., top)], [(1., side)], single=True)
                camera.evidence = self.e
                with patch("nojudge.new_frames", side_effect=lambda *_: iter([top])), \
                        patch("fast_deal.monotonic", return_value=1.1):
                    self.assertIs(camera.frame(), top)
                    self.assertEqual(camera.supply_reading(top, side), "clear")
                    self.assertFalse(camera.stopped())
                    (folder / "stop").touch()
                    with self.assertRaisesRegex(RuntimeError, "정지 요청"):
                        camera.frame()

    def test_cover_check_accepts_brightness_change_while_card_is_held(self):
        folder = CAMERA / "nojudge-9nfooj2_"
        top, side = [cv.imread(str(folder / f"03-B-picked-clear-1-{axis}.jpg"))
                     for axis in ("top", "side")]
        self.assertEqual(self.e.lift_result(top, side, allow_retry=False), "clear")
        fixtures = Path(__file__).parent / "fixtures"
        cover_top, cover_side = [cv.imread(str(fixtures / f"dealer-cover-19-{axis}.jpg"))
                                 for axis in ("top", "side")]
        self.assertFalse(self.e.cover_in_place(cover_top, cover_side))
        self.assertFalse(self.e.cover_in_place(top, cover_side))
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            camera = RecordingCamera(folder, [(1., top)], [(1., cover_side)], single=True)
            camera.evidence = self.e
            with patch("fast_deal.monotonic", return_value=1.1), \
                    self.assertRaisesRegex(RuntimeError, "공급기 덮개 위치 확인 실패"):
                camera.check_scene(top)
            self.assertTrue(camera.stopped())
            self.assertTrue((folder / "scene-change-side.jpg").exists())

    def test_front_cover_check_ignores_exposure_changes(self):
        folder = CAMERA / "nojudge-9nfooj2_"
        top, side = [cv.imread(str(folder / f"03-B-picked-clear-1-{axis}.jpg"))
                     for axis in ("top", "side")]
        for gain, offset in ((.55, 0), (.75, 25), (1, 38), (1.25, 18)):
            with self.subTest(gain=gain, offset=offset):
                exposed = cv.convertScaleAbs(side, alpha=gain, beta=offset)
                self.assertTrue(self.e.cover_in_place(top, exposed))
        self.assertFalse(self.e.cover_in_place(top, side * 0))

    def test_resume_descent_confirms_the_card_from_both_views(self):
        folder = CAMERA / "nojudge-k86xez86"
        top = cv.imread(str(folder / "preflight-preview.jpg"))
        side = cv.imread(str(folder / "preflight-side.jpg"))
        self.assertEqual(self.e.supply(top, side), "unknown")
        self.assertEqual(self.e.supply(top, side, allow_tip_occlusion=True), "grippable")
        self.assertEqual(self.e.supply(top, self.e.front, allow_tip_occlusion=True), "unknown")
        partial = cv.imread(str(CAMERA / "nojudge-smpvhn1a/09-A-after-1-outlet.jpg"))
        self.assertEqual(self.e.supply(partial, side, allow_tip_occlusion=True), "angled_upper")
        camera = RecordingCamera(Path("."), [(1., top)], [(1., side)], single=True)
        camera.evidence = self.e
        with patch("fast_deal.monotonic", return_value=1.1), patch("nojudge.record"), \
                patch("nojudge.new_frames", return_value=iter([partial, top])):
            actual_top, actual_side = camera.resume_descent_frame()
        self.assertIs(actual_top, top)
        self.assertIs(actual_side, side)

    def test_partial_ninth(self):
        folder = CAMERA / "nojudge-smpvhn1a"
        for stage in ["after", *(f"corrected-{k}" for k in range(1, 6))]:
            top, side = [cv.imread(str(folder / f"09-A-{stage}-1-{name}.jpg"))
                         for name in ("outlet", "side")]
            self.assertEqual(self.e.supply(top,side), "angled_upper")

    def test_opposite_tilt_on_another_frame(self):
        top,side = [cv.imread(str(CAMERA/"trayA-hibe6ztv"/f)) for f in ("top.jpg","side.jpg")]
        self.assertLess(self.e.held_match(top)[0],.84)
        self.assertEqual(self.e.lift_result(top,side,allow_retry=False),"clear")
        self.assertEqual(self.e.lift_result(top,self.e.front,allow_retry=False),"unknown")
