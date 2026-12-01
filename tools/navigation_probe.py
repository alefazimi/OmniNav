#!/usr/bin/python3
"""Bounded live integration probe (run in same ROS domain as navigation launch)."""
import json
import time
import argparse
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, UInt64, Float64MultiArray
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped, TwistStamped


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--seconds",type=float,default=35)
    parser.add_argument("--observe-only", action="store_true", help="do not pause the mission for a partial export")
    args=parser.parse_args()
    rclpy.init()
    node = Node("navigation_probe")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    values = {}
    def status(msg):
        values["status"] = msg.data
        if msg.data == "goal reached":
            values["goal_reached_seen"] = True
    def tracking(msg):
        if not (len(msg.data)==16 or (len(msg.data)==29 and msg.data[16]==2)):
            values["tracking_schema_errors"]=values.get("tracking_schema_errors",0)+1
            return
        values["last_tracking"]=list(msg.data)
        if msg.data[2]:
            values["active_tracking_samples"]=values.get("active_tracking_samples",0)+1
            values["max_reference_id"]=max(values.get("max_reference_id",0),msg.data[3])
            values["max_V"]=max(values.get("max_V",0),msg.data[9])
        else:
            values["inactive_tracking_samples"]=values.get("inactive_tracking_samples",0)+1
    def intent(msg):
        twist = msg.twist
        values["last_intent"] = [twist.linear.x, twist.linear.y, twist.angular.z]
        if any(abs(v) > 0.001 for v in values["last_intent"]):
            values["nonzero_intent_seen"] = True
    subscriptions = [
        node.create_subscription(String, "/navigation/status", status, latched),
        node.create_subscription(Float64MultiArray, "/navigation/tracking", tracking, 1),
        node.create_subscription(OccupancyGrid, "/map", lambda m: values.update(map=[m.info.width, m.info.height],
            free=sum(v==0 for v in m.data), origin=[m.info.origin.position.x,m.info.origin.position.y]), latched),
        node.create_subscription(Odometry, "/odometry/wheel", lambda m: values.update(odom=[m.pose.pose.position.x,m.pose.pose.position.y]), 10),
        node.create_subscription(PointCloud2, "/rtabmap/cloud_map", lambda m: values.update(cloud_points=m.width), latched),
        node.create_subscription(PointCloud2, "/sensors/depth_cloud", lambda m: values.update(depth_points=m.width), qos_profile_sensor_data),
        node.create_subscription(TwistStamped, "/navigation/cmd_vel",
            intent, 1),
        node.create_subscription(UInt64, "/ground_truth/obstacle_contact_samples", lambda m: values.update(contact_samples=m.data), latched),
        # Evaluation-only physical comparison. Not part of SLAM/navigation inputs.
        node.create_subscription(PoseStamped, "/ground_truth/pose",
            lambda m: values.update(physical_pose=[m.pose.position.x,m.pose.position.y]), qos_profile_sensor_data),
    ]
    client = node.create_client(Trigger, "/navigation/save")
    start = time.monotonic()
    future = None
    while time.monotonic()-start < args.seconds and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.2)
        if not args.observe_only and time.monotonic()-start > args.seconds-10 and future is None and client.service_is_ready():
            future = client.call_async(Trigger.Request())
        if future and future.done():
            values["save"] = {"success": future.result().success, "message": future.result().message}
    values["topics"] = node.get_topic_names_and_types()
    print(json.dumps(values, indent=2), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()