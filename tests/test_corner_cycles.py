import math
import unittest
from station_replay import station_replay

from corner_cycles import Window, closed_jaw, review_sequence
from corner_pivot_review import arc_error, guide_check, implied_center, review


def window(t, z, torque, fz=1.):
    return Window.from_trace([
        ("rest", t + i * .05, (0., 0., z, 0., 170., 90.),
         (0., 0., fz, 0., torque, 0.), (0.,)*6, 1) for i in range(7)])


class ReplayTest(unittest.TestCase):
    @station_replay
    def test_december_18(self):
        data = review()
        self.assertLess(data["previous"]["residual_12_mm"], .04)
        self.assertGreater(data["previous"]["residual_15_mm"], 2.)
        self.assertGreater(data["current"]["residual_end_mm"], 2.)
        result = data["current"]["review"]
        self.assertEqual([r["result"] for r in result], ["partial_relief", "compression"])
        self.assertTrue(all(r["grasp"] == "unconfirmed" for r in result))
        self.assertAlmostEqual(result[-1]["travel_mm"], .997, places=3)
        cases = data["guide_hypothesis"]["scenarios"]
        for case in cases["2.5"]:
            self.assertLess(case["margin_to_existing_floor_mm"], 0)
            self.assertLess(case["radius_change_mm"], -1.7)
        self.assertFalse(data["comparison_trial"]["arrived"])

    def test_planar_center_of_known_arc(self):
        # Radius of five around (2, 3), rotating outwards in XZ.
        def pose(angle):
            return (2 - 5*math.cos(math.radians(angle)), 0.,
                    3 - 5*math.sin(math.radians(angle)), 0., 170.-angle, 90.)
        center = implied_center(pose(0), pose(8))
        self.assertLess(math.dist(center, (2., 3.)), 1e-9)
        self.assertLess(arc_error(pose(0), pose(17), center), 1e-9)
        estimate = guide_check(pose(0), pose(8), center, 9.)
        self.assertAlmostEqual(estimate["radius_change_mm"], 0.)
        self.assertAlmostEqual(estimate["height_change_mm"], pose(17)[2]-pose(8)[2])
        with self.assertRaises(ValueError):
            implied_center(pose(0), pose(0))

    def test_crc_fault_or_mismatch(self):
        frame = bytes.fromhex("090306f90000ffe500287c")
        self.assertEqual(closed_jaw([frame]*2), (3, 229))
        for other in (frame[:-1], frame[:-1]+b"z", bytes.fromhex("090306f90009ffe5002be0"),
                      bytes.fromhex("090306f90000ffe600288c")):
            with self.assertRaises(ValueError):
                closed_jaw([frame, other])

    def sequence(self, *pairs):
        return list(review_sequence(window(1, 80, .8), window(2, 80, 1.), pairs,
                                    empty=(3, 230), held=(2, 222), travel_mm=1.))

    def test_repeat_only_during_partial_relief(self):
        first = (window(3, 79.5, .9), window(4, 79.5, .9), (2, 222))
        second = (window(5, 79, .8), window(6, 79, .79), (2, 222))
        results = self.sequence(first, second, second)
        self.assertEqual([r["result"] for r in results], ["partial_relief", "load_recovered"])
        with self.assertRaises(ValueError):
            self.sequence(first, first)

    def test_travel_grip_and_resistance(self):
        for z, torque, jaw, expected in (
                (78.9, .75, (2, 222), "travel_exceeded"),
                (79.5, .75, (3, 230), "jaw_changed"),
                (79.5, 1., (2, 222), "no_clear_decrease"),
                (80., .7, (2, 222), "press_unconfirmed")):
            pair = (window(3, z, torque), window(4, z, torque), jaw)
            self.assertEqual(self.sequence(pair, pair)[0]["result"], expected)


if __name__ == "__main__":
    unittest.main()
