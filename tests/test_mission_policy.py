from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2'))
from mission_policy import ARRIVED, STALE, PlanCycle, Progress, at_target, stop_reason, tracking_decision


class MissionPolicyTest(unittest.TestCase):
    def test_freshness_limits_and_stop_precedence(self):
        def reason(*ages, saving=False, done=False, started=50):
            return stop_reason(100, started, saving, done, True, *(100-age for age in ages))
        limits = [.5, .7, 3, 5]
        self.assertIsNone(reason(.499, .699, 3, 5))
        for i, limit in enumerate(limits):
            ages = [0]*4
            ages[i] = limit+.001
            self.assertEqual(reason(*ages), STALE)
        self.assertEqual(reason(*limits, done=True), ARRIVED)
        self.assertEqual(reason(*limits, saving=True, done=True), 'saving map: execution stopped')
        self.assertEqual(reason(*limits, started=-2000), 'task timeout')

    def test_strict_goal_threshold(self):
        self.assertTrue(at_target(.299, 0, (0, 0)))
        self.assertFalse(at_target(.300, 0, (0, 0)))
        self.assertFalse(at_target(.25, .25, (0, 0)))

    def test_jump_and_stall_thresholds(self):
        p = Progress()
        self.assertFalse(p.jumped((0, 0)))
        self.assertFalse(p.jumped((.4, 0)))
        self.assertTrue(p.jumped((.4, .401)))
        self.assertFalse(p.stalled(10, (0, 0), True))
        self.assertFalse(p.stalled(22, (.2, 0), True))
        self.assertFalse(p.stalled(23, (.2, 0), False))
        self.assertTrue(p.stalled(23, (.2, 0), True))
        self.assertFalse(p.stalled(36, (.21, 0), True))  # moved beyond anchor

    def test_plan_lifecycle_and_late_result(self):
        p = PlanCycle()
        self.assertEqual(p.action(10, False, True), 'request')
        first = p.begin(10)
        self.assertEqual(p.action(12, True, True), 'wait')
        self.assertFalse(p.expired(15))
        self.assertTrue(p.expired(15.1))
        p.invalidate()
        second = p.begin(16)
        self.assertFalse(p.finish(first))
        self.assertTrue(p.owns(second))
        self.assertTrue(p.finish(second))
        p.received = 17
        self.assertEqual(p.action(18, True, True), 'track')
        self.assertEqual(p.action(19, True, True), 'request')
        self.assertEqual(p.action(20, True, False), 'wait')

    def test_follow_only_known_free_lookahead(self):
        args = ([(0, 0), (1, 0)], 0, 0, 0, .3)
        sample, _ = tracking_decision(*args, lambda _: True)
        self.assertEqual(sample.velocity, (.3, 0., 0.))
        self.assertIsNone(tracking_decision(*args, lambda _: False)[0])
        self.assertIsNone(tracking_decision([], 0, 0, 0, .3, lambda _: True)[0])


if __name__ == '__main__':
    unittest.main()