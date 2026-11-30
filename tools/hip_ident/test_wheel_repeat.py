import unittest

import numpy as np

from fit_wheel_ident import coast_validation, summarize_releases


class WheelRepeatTest(unittest.TestCase):
    def coast(self, seq=(65535, 0, 1, 2, 3, 4), valid=(True,) * 6):
        point = np.array([63, 64, 64, 64, 64, 94])
        state = np.full(6, 8192)
        running = np.ones(6, dtype=bool)
        issue = .002 * np.arange(6)
        rx = issue + .001
        speed = -np.array([50., 40., 25., 15., 6., 1.])
        return coast_validation(point, state, running, np.array(seq), issue, rx,
                                np.array(valid), speed, running)

    def test_negative_release_interpolation_and_cooling_transition(self):
        releases = self.coast()
        release = releases["64"]
        self.assertEqual(release["direction"], -1)
        self.assertEqual(release["release_speed_rad_s"], -45.)
        self.assertEqual(release["end_reason"], "end of coast")
        self.assertAlmostEqual(release["measured_crossings"]["20"]["time_s"], .004)
        self.assertEqual(release["measured_crossings"]["5"]["status"], "right censored")
        by_target = summarize_releases(releases, (.01, .1, .2, 0.))
        self.assertAlmostEqual(release["model_threshold_times_s"]["20"], 1.25)
        self.assertEqual(by_target["-52"]["thresholds"]["20"]["measured_crossing_time_s"]["n"], 1)

    def test_missing_command_and_interrupted_feedback(self):
        release = self.coast(seq=(65535, 1, 2, 3, 4, 5))["64"]
        self.assertEqual(release["status"], "missing start command")
        release = self.coast(valid=(True, True, True, False, True, True))["64"]
        self.assertEqual(release["end_reason"], "feedback gap")
        crossing = release["measured_crossings"]["20"]
        self.assertEqual(crossing["status"], "right censored")
        self.assertAlmostEqual(crossing["observed_until_s"], .003)


if __name__ == "__main__":
    unittest.main()
