import math
import unittest

from robot_motion_controller.rotation_profile import OnePassRotation


class OnePassProfileTests(unittest.TestCase):
    def test_no_reverse_and_brake_latched_left(self):
        p = OnePassRotation(-1, .20, math.radians(.48))
        before = p.command(math.radians(-60), 0.0)
        self.assertLess(before, 0)
        self.assertLessEqual(abs(before), .20)
        p.command(math.radians(-.30), -.08)
        self.assertTrue(p.braking)
        for err, w in ((math.radians(.7), -.04),
                       (math.radians(-1.9), +.1),
                       (math.radians(.1), -.1)):
            self.assertEqual(p.command(err, w), 0.0)

    def test_no_reverse_and_brake_latched_right(self):
        p = OnePassRotation(1, .30, math.radians(.72))
        self.assertGreater(p.command(math.radians(90), 0.0), 0.0)
        self.assertEqual(p.command(math.radians(.1), .09), 0.0)
        self.assertTrue(p.braking)
        self.assertEqual(p.command(math.radians(-1.9), -.1), 0.0)

    def test_slows_near_goal_even_before_brake(self):
        p = OnePassRotation(1, .30, math.radians(.72))
        far = p.command(math.radians(40), 0.0)
        near = p.command(math.radians(5), 0.0)
        self.assertGreater(far, near)
        self.assertGreater(near, 0.0)
        self.assertFalse(p.braking)

    def test_symmetric_direction(self):
        p = OnePassRotation(1, .20, math.radians(.48))
        n = OnePassRotation(-1, .20, math.radians(.48))
        self.assertAlmostEqual(p.command(math.radians(7), .07),
                               -n.command(math.radians(-7), -.07))

    def test_invalid(self):
        with self.assertRaises(ValueError):
            OnePassRotation(0, .2, math.radians(.5))
        with self.assertRaises(ValueError):
            OnePassRotation(1, 0, math.radians(.5))


if __name__ == '__main__':
    unittest.main()
