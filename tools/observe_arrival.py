#!/usr/bin/python3
"""Read-only acceptance check. Run from startup in an isolated mission domain."""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', type=float, nargs=2, metavar=('MAP_X', 'MAP_Y'), default=(26.0, 5.0))
    parser.add_argument('--seconds', type=float, default=540, help='wall-time limit')
    parser.add_argument('--sim-seconds', type=float, help='optional deadline from sim reset (exit 3)')
    args = parser.parse_args()
    if not all(map(math.isfinite, (*args.goal, args.seconds))) or args.seconds <= 0:
        parser.error('expected finite map coordinates and a positive finite time limit')
    if args.sim_seconds is not None and not (math.isfinite(args.sim_seconds) and args.sim_seconds > 0):
        parser.error('expected a positive finite sim-time limit')

    rclpy.init()
    node = Node('omninav_arrival_observer')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    status = None
    sim_time = 0.0

    def on_clock(msg):
        nonlocal sim_time
        sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    if args.sim_seconds is not None:
        node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)

    def on_status(msg):
        nonlocal status
        status = msg.data

    node.create_subscription(String, '/navigation/status', on_status,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + args.seconds
    next_sample = 0.0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if args.sim_seconds is not None and sim_time >= args.sim_seconds:
                return 3
            now = time.monotonic()
            if now < next_sample:
                continue
            next_sample = now + 0.2
            try:
                tf = buffer.lookup_transform('map', 'base_link', Time())
            except TransformException:
                continue  # No localization is not zero error.
            p = tf.transform.translation
            error = math.hypot(p.x - args.goal[0], p.y - args.goal[1])
            if not math.isfinite(error):
                continue
            stamp = tf.header.stamp
            tf_time = stamp.sec + stamp.nanosec * 1e-9
            sample = dict(status=status, x=p.x, y=p.y, error=error, stamp=tf_time)
            if args.sim_seconds is not None:
                # Both come from simulator time. Do not backdate an arrival to
                # a stale transform, or count a sample observed after deadline.
                if sim_time <= 0 or abs(sim_time - tf_time) > .5:
                    continue
                sample['observed_sim_s'] = max(sim_time, tf_time)
                if sample['observed_sim_s'] > args.sim_seconds:
                    continue
            print(json.dumps(sample), flush=True)
            if status == 'goal reached' and error < 0.30:
                return 0
        return 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())