"""Exercise the ROS adapter without a simulator, action server or running clock."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2'))
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from rtabmap_msgs.msg import Info
from std_msgs.msg import Bool
from mission_navigator import MissionNavigator


class MissionAdapterTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = n = MissionNavigator()
        self.addCleanup(n.destroy_node)
        self.intent = n.publish_execution_intent = Mock()
        n.planner = Mock()
        n.buffer = Mock()
        tf = n.buffer.lookup_transform.return_value.transform
        tf.translation.x, tf.translation.y = 3.5, 3.5
        from geometry_msgs.msg import Quaternion
        tf.rotation = Quaternion(w=1.0)

    def ready(self):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 24
        grid.info.resolution = 1.0
        grid.data = [0] * (24 * 24)
        self.node.receive_occupancy_map(grid)
        self.node.receive_wheel_odometry(Odometry())
        self.node.receive_depth_capture(PointCloud2())
        self.node.receive_slam_health(Info(ref_id=1))

    def goal(self, x):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y = x, 3.5
        self.node.replace_goal(msg)

    def test_missing_inputs_stop_even_at_goal(self):
        self.goal(3.5)
        self.node.update_mission()
        self.intent.assert_called_once_with('waiting/stopped: stale odometry, depth, map or SLAM')

    def test_nonfinite_goal_does_not_replace_target(self):
        self.goal(12.5)
        epoch = self.node.plan.generation
        self.goal(float('nan'))
        self.assertEqual(self.node.goal, (12.5, 3.5))
        self.assertEqual(self.node.plan.generation, epoch)

    def test_arrival_in_estimated_map(self):
        self.ready()
        self.goal(3.75)
        self.node.last_trail = time.monotonic()
        self.node.update_mission()
        self.intent.assert_called_once_with('goal reached')
        self.assertEqual(self.node.trail.poses[-1].pose.position.x, 3.5)

    def test_stop_rejects_late_result(self):
        self.ready()
        n = self.node
        self.goal(12.5)
        n.request_global_plan(3.5, 3.5)
        epoch = n.plan.generation
        n.receive_save_state(Bool(data=True))
        result = Mock()
        n.handle_plan_result(result, epoch)
        result.result.assert_not_called()
        self.assertFalse(n.points)
        n.update_mission()
        self.intent.assert_called_with('saving map: execution stopped')

    def test_obsolete_acceptance_does_not_release_new_request(self):
        self.ready()
        n = self.node
        self.goal(12.5)
        n.request_global_plan(3.5, 3.5)
        first = n.planner.send_goal_async.return_value.add_done_callback.call_args.args[0]
        self.goal(14.5)
        n.request_global_plan(3.5, 3.5)
        obsolete = Mock()
        first(obsolete)
        obsolete.result.return_value.cancel_goal_async.assert_called_once()
        self.assertTrue(n.plan.pending)
        stale_result = Mock()
        n.handle_plan_result(stale_result, n.plan.generation - 1)
        stale_result.result.assert_not_called()
        self.assertTrue(n.plan.pending)

    def test_exploration_target_is_not_arrival(self):
        self.ready()
        self.goal(22.5)
        self.node.active_target = (3, 3)
        self.node.update_mission()
        self.assertFalse(self.node.done)
        self.assertNotEqual(self.intent.call_args.args[0], 'goal reached')

    def test_no_truth_subscriptions(self):
        self.assertFalse(any(s.topic_name.startswith('/ground_truth/') for s in self.node.subscriptions))


if __name__ == '__main__':
    unittest.main()