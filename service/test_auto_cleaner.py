"""Air cleaner speed rule. Run: python3 -m unittest test_auto_cleaner (from service/)."""

import unittest

from auto_cleaner import next_level


class AutoCleanerTest(unittest.TestCase):

    def test_rising_follows_the_ranges(self):
        self.assertEqual(next_level(4, "off"), "off")
        self.assertEqual(next_level(5, "off"), "low")
        self.assertEqual(next_level(10, "low"), "low")
        self.assertEqual(next_level(11, "low"), "med")
        self.assertEqual(next_level(16, "med"), "med")
        self.assertEqual(next_level(17, "med"), "high")

    def test_a_jump_skips_speeds(self):
        self.assertEqual(next_level(30, "off"), "high")

    def test_falling_waits_three_micrograms_below_the_edge(self):
        self.assertEqual(next_level(14, "high"), "high")
        self.assertEqual(next_level(13, "high"), "med")
        self.assertEqual(next_level(8, "med"), "med")
        self.assertEqual(next_level(7, "med"), "low")
        self.assertEqual(next_level(2, "low"), "low")
        self.assertEqual(next_level(1, "low"), "off")

    def test_a_big_drop_falls_through_several_speeds(self):
        self.assertEqual(next_level(0, "high"), "off")
        self.assertEqual(next_level(9, "high"), "med")

    def test_rounds_like_the_page(self):
        self.assertEqual(next_level(4.5, "off"), "low")
        self.assertEqual(next_level(4.4, "off"), "off")

    def test_unknown_speed_starts_from_the_ranges(self):
        self.assertEqual(next_level(8, None), "low")


if __name__ == "__main__":
    unittest.main()
