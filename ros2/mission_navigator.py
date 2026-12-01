#!/usr/bin/python3
"""Nav2 global plans -> omni body intent. Simulator port executes via CBF-QP."""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String, Float64MultiArray
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker

from route_policy import build_traversability, select_navigation_target
from mission_policy import ARRIVED, STALE, PlanCycle, Progress, at_target, stop_reason, tracking_decision


class MissionNavigator(Node):
    def __init__(self):
        super().__init__("omninav_mission_navigator")
        self.goal = (float(self.declare_parameter("goal_x", 26.0).value),
                     float(self.declare_parameter("goal_y", 5.0).value))
        self.speed = min(0.3, max(0.05, float(self.declare_parameter("speed", 0.3).value)))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(TwistStamped, "/navigation/cmd_vel", 1)
        self.tracking_pub = self.create_publisher(Float64MultiArray, "/navigation/tracking", 1)
        self.tracking = None
        self.reference = None
        self.reference_id = 0
        self.tracking_yaw = 0.0
        self.home_odom = None  # latched once per navigation process/session
        self.enable_pub = self.create_publisher(Bool, "/navigation/enabled", 1)
        self.status_pub = self.create_publisher(String, "/navigation/status", latched)
        self.marker_pub = self.create_publisher(Marker, "/navigation/status_marker", latched)
        self.path_pub = self.create_publisher(Path, "/navigation/global_path", latched)
        self.trail_pub = self.create_publisher(Path, "/navigation/trajectory", latched)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self.replace_goal, 1)
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.receive_occupancy_map, latched)
        self.odom_sub = self.create_subscription(Odometry, "/odometry/wheel", self.receive_wheel_odometry, 10)
        self.info_sub = self.create_subscription(Info, "/rtabmap/info", self.receive_slam_health, 10)
        self.depth_sub = self.create_subscription(PointCloud2, "/sensors/depth_cloud", self.receive_depth_capture, qos_profile_sensor_data)
        self.saving = False
        self.save_sub = self.create_subscription(Bool, "/navigation/saving", self.receive_save_state, latched)
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.map = self.grid = self.blocked = None
        self.odom = None
        self.depth_time = self.odom_time = self.info_time = self.map_time = 0
        self.visits = {}
        self.points = []
        self.plan = PlanCycle()
        self.active_target = None
        self.progress = Progress()
        self.started = time.monotonic()
        self.done = False
        self.trail = Path()
        self.trail.header.frame_id = "map"
        self.last_trail = 0
        self.timer = self.create_timer(0.1, self.update_mission)

    def replace_goal(self, msg):
        target = (msg.pose.position.x, msg.pose.position.y)
        if msg.header.frame_id != "map" or not all(math.isfinite(v) for v in target):
            return
        self.goal = target
        self.done = False
        self.visits.clear()
        self.invalidate_plan()

    def receive_save_state(self, msg):
        self.saving = msg.data
        self.invalidate_plan()

    def invalidate_plan(self):
        self.plan.invalidate()
        self.points = []
        self.reference = None
        self.tracking = None

    def receive_occupancy_map(self, msg):
        if msg.header.frame_id != "map" or not msg.info.width or msg.info.resolution <= 0:
            return
        # Current RTAB occupancy output is axis aligned; don't silently misread rotated maps.
        if abs(msg.info.origin.orientation.z) > 1e-5:
            return
        self.map = msg
        self.grid, self.blocked = build_traversability(msg.data, msg.info.width, msg.info.height, msg.info.resolution)
        self.map_time = time.monotonic()
        if self.points and not self.is_path_traversable(self.points):
            self.invalidate_plan()

    def receive_wheel_odometry(self, msg):
        self.odom, self.odom_time = msg, time.monotonic()
        p = msg.pose.pose.position
        if (self.home_odom is None and msg.header.frame_id == "odom" and
                all(math.isfinite(v) for v in (p.x, p.y))):
            self.home_odom = (p.x, p.y)

    def receive_slam_health(self, msg):
        if msg.ref_id > 0:
            self.info_time = time.monotonic()
        if msg.loop_closure_id or msg.proximity_detection_id:
            self.invalidate_plan()  # map corrections cannot mutate a live local-frame path

    def receive_depth_capture(self, msg):
        self.depth_time = time.monotonic()

    def map_to_cell(self, x, y):
        m = self.map.info
        return int(math.floor((x-m.origin.position.x)/m.resolution)), int(math.floor((y-m.origin.position.y)/m.resolution))

    def cell_to_map(self, cell):
        m = self.map.info
        return m.origin.position.x+(cell[0]+0.5)*m.resolution, m.origin.position.y+(cell[1]+0.5)*m.resolution

    def is_path_traversable(self, points):
        samples = list(points)
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            count = max(1, math.ceil(math.hypot(bx-ax, by-ay)/(self.map.info.resolution*.5)))
            samples.extend((ax+(bx-ax)*i/count, ay+(by-ay)*i/count) for i in range(1, count))
        for x, y in samples:
            cx, cy = self.map_to_cell(x, y)
            if not (0 <= cy < self.blocked.shape[0] and 0 <= cx < self.blocked.shape[1]) or self.blocked[cy, cx]:
                return False
        return True

    def publish_execution_intent(self, status, velocity=(0.0, 0.0, 0.0), enabled=False):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = velocity
        self.cmd_pub.publish(msg)
        self.enable_pub.publish(Bool(data=enabled))
        self.status_pub.publish(String(data=status))
        # Display-only, version-2 schema; the original 16 values are unchanged.
        # Inactive output never reuses a previous error/reference sample.
        d = self.tracking if enabled else None
        values = [float(msg.header.stamp.sec), float(msg.header.stamp.nanosec),
                  float(bool(d and d.valid)), float(self.reference_id)]
        values += ([*d.reference, *d.error, self.tracking_yaw, d.value,
                    d.nominal_derivative, 0.8, self.speed, *d.velocity] if d else [0.0]*12)
        values += self.encode_session_landmarks()
        self.tracking_pub.publish(Float64MultiArray(data=values))
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = msg.header.stamp
        marker.ns = "navigation_status"
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.pose.position.z = 1.4
        marker.scale.z = 0.20
        marker.color.a = 1.0
        marker.color.r = 0.3 if enabled else 1.0
        marker.color.g = 1.0 if enabled else 0.6
        marker.color.b = 0.3
        marker.text = status
        self.marker_pub.publish(marker)

    def encode_session_landmarks(self):
        """Read-only UI data. Missing TF must never change command/enable output."""
        goal_valid = all(math.isfinite(v) for v in self.goal)
        values = [2.0, float(self.home_odom is not None), *(self.home_odom or (0.0, 0.0)),
                  float(goal_valid), *(self.goal if goal_valid else (0.0, 0.0))]
        try:
            stamped = self.buffer.lookup_transform("odom", "map", Time())
            t, stamp = stamped.transform, stamped.header.stamp
            q = t.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            if all(math.isfinite(v) for v in (t.translation.x, t.translation.y, yaw)):
                return values + [1.0, float(stamp.sec), float(stamp.nanosec),
                                 t.translation.x, t.translation.y, yaw]
        except TransformException:
            pass
        return values + [0.0]*6

    def request_global_plan(self, x, y):
        target, exploring = select_navigation_target(self.grid, self.blocked, self.map_to_cell(x, y), self.map_to_cell(*self.goal), self.visits)
        if target is None:
            self.publish_execution_intent("blocked: no reachable known-free subgoal")
            return
        self.active_target = target
        tx, ty = self.cell_to_map(target)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.position.y = tx, ty
        goal.goal.pose.orientation.w = 1.0
        goal.planner_id = "GridBased"
        goal.use_start = False
        epoch = self.plan.begin(time.monotonic())
        future = self.planner.send_goal_async(goal)
        future.add_done_callback(lambda f: self.handle_plan_acceptance(f, epoch))
        self.publish_execution_intent("planning exploration subgoal" if exploring else "planning goal")

    def handle_plan_acceptance(self, future, epoch):
        try:
            handle = future.result()
            if not self.plan.owns(epoch):
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.plan.finish(epoch)
                return
            handle.get_result_async().add_done_callback(lambda f: self.handle_plan_result(f, epoch))
        except Exception as exc:
            self.get_logger().error(f"planner request failed: {exc}")
            self.plan.finish(epoch)

    def handle_plan_result(self, future, epoch):
        if not self.plan.finish(epoch):
            return
        try:
            response = future.result()
            path = response.result.path
            points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            if response.status != GoalStatus.STATUS_SUCCEEDED or not points or path.header.frame_id != "map" or not self.is_path_traversable(points):
                self.visits[self.active_target] = self.visits.get(self.active_target, 0)+1
                self.invalidate_plan()
                return
            self.points, self.plan.received = points, time.monotonic()
            self.reference = None  # a new plan starts a new reference segment
            self.path_pub.publish(path)
        except Exception as exc:
            self.get_logger().error(f"planner result failed: {exc}")
            self.invalidate_plan()

    def update_mission(self):
        now = time.monotonic()
        reason = stop_reason(now, self.started, self.saving, self.done,
                             self.map is not None and self.odom is not None,
                             self.odom_time, self.depth_time, self.info_time, self.map_time)
        if reason:
            if reason == STALE:
                self.invalidate_plan()
            self.publish_execution_intent(reason)
            return
        try:
            t = self.buffer.lookup_transform("map", "base_link", Time()).transform
            x, y = t.translation.x, t.translation.y
            q = t.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        except TransformException:
            self.invalidate_plan()
            self.publish_execution_intent("stopped: no estimated localization TF")
            return
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            self.invalidate_plan()
            self.publish_execution_intent("stopped: invalid estimated localization TF")
            return
        if self.progress.jumped((x, y)):
            self.invalidate_plan()
        reached = at_target(x, y, self.goal)
        # Preserve the exact acceptance pose even between periodic trail samples.
        if reached or now-self.last_trail > 0.5:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation = q
            self.trail.header.stamp = pose.header.stamp
            self.trail.poses.append(pose)
            self.trail_pub.publish(self.trail)
            self.last_trail = now
        if reached:
            self.done = True
            self.invalidate_plan()
            self.publish_execution_intent(ARRIVED)
            return
        if self.progress.stalled(now, (x, y), bool(self.points)):
            self.visits[self.active_target] = self.visits.get(self.active_target, 0)+1
            self.invalidate_plan()
            self.publish_execution_intent("stalled: no progress; replanning")
            return
        if self.active_target and at_target(x, y, self.cell_to_map(self.active_target)):
            self.visits[self.active_target] = self.visits.get(self.active_target, 0)+1
            self.invalidate_plan()
        if self.plan.expired(now):
            self.invalidate_plan()
        action = self.plan.action(now, bool(self.points), self.planner.server_is_ready())
        if action == 'request':
            self.request_global_plan(x, y)
            return
        if action == 'wait':
            self.publish_execution_intent("waiting for fresh global plan")
            return
        tracking, status = tracking_decision(self.points, x, y, yaw, self.speed, self.is_path_traversable)
        if tracking is None:
            self.invalidate_plan()
            self.publish_execution_intent(status)
            return
        if self.reference != tracking.reference:
            self.reference_id += 1
            self.reference = tracking.reference
        self.tracking, self.tracking_yaw = tracking, yaw
        self.publish_execution_intent(status, tracking.velocity, True)


def run_mission_navigator():
    rclpy.init()
    node = MissionNavigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            try:
                node.publish_execution_intent("shutdown")
            except rclpy.exceptions.RCLError:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run_mission_navigator()