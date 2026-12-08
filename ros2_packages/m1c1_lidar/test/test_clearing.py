import math
import unittest

from m1c1_lidar.clearing import gap_clearing_ranges


class GapClearingTest(unittest.TestCase):
    def test_only_the_hole_gets_a_shortened_ray(self):
        ranges = [2.0, math.inf, math.inf, 2.1, math.inf, 2.8] + [math.inf] * 714
        clearing = gap_clearing_ranges(ranges, math.tau / 720, 0.1, 6.0)
        self.assertEqual(clearing[1:3], [1.95, 1.95])
        self.assertTrue(all(math.isnan(clearing[i]) for i in (0, 3, 4, 5, 6)))
        self.assertEqual(ranges[1:3], [math.inf, math.inf])

    def test_invalid_or_unobserved_sectors_are_preserved(self):
        ranges = [2.0, math.nan, 2.0, math.inf, math.inf, math.inf, 2.0]
        ranges.extend([math.inf] * 713)
        self.assertTrue(all(math.isnan(value) for value in
                            gap_clearing_ranges(ranges, math.tau / 720, 0.1, 6.0)))

    def test_small_gap_crossing_scan_zero(self):
        ranges = [math.inf, 1.0] + [math.inf] * 717 + [1.04]
        clearing = gap_clearing_ranges(ranges, math.tau / 720, 0.1, 6.0)
        self.assertAlmostEqual(clearing[0], 0.95)
        self.assertEqual(sum(math.isfinite(value) for value in clearing), 1)


if __name__ == '__main__':
    unittest.main()
