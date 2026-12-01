#!/usr/bin/python3
"""Export observed SLAM outputs, SQLite snapshot and task metadata on demand."""
import json
from pathlib import Path
import shutil
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy
from rtabmap_msgs.msg import MapGraph, Info
from rtabmap_msgs.srv import PublishMap
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, UInt64, Bool
from std_srvs.srv import Trigger, Empty

from depth_fusion import decode_cloud_xyz


def save_occupancy_map(directory, msg):
    grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
    pixels = np.full(grid.shape, 205, dtype=np.uint8)
    pixels[grid == 0] = 254
    pixels[grid > 0] = 0
    with (directory/"occupancy.pgm").open("wb") as out:
        out.write(f"P5\n{msg.info.width} {msg.info.height}\n255\n".encode())
        out.write(np.flipud(pixels).tobytes())
    origin = msg.info.origin.position
    (directory/"occupancy.yaml").write_text(
        f"image: occupancy.pgm\nmode: trinary\nresolution: {msg.info.resolution}\n"
        f"origin: [{origin.x}, {origin.y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


def save_optimized_cloud(directory, msg):
    points = decode_cloud_xyz(msg)
    points = points[np.isfinite(points).all(axis=1)]
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n")
    with (directory/"optimized_cloud.pcd").open("wb") as out:
        out.write(header.encode())
        out.write(np.asarray(points, dtype="<f4").tobytes())


class MissionRecorder(Node):
    def __init__(self):
        super().__init__("omninav_mission_recorder")
        self.directory = Path(str(self.declare_parameter("task_dir", "maps/task").value)).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.map = self.cloud = self.graph = self.path = None
        self.status = "not started"
        self.loops = 0
        self.saved = False
        self.completion_saved = False
        self.cloud_time = 0
        self.contact_samples = None
        self.saving = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions_ = [
            self.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), qos),
            self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self.receive_optimized_cloud, qos),
            self.create_subscription(MapGraph, "/rtabmap/mapGraph", lambda m: setattr(self, "graph", m), qos),
            self.create_subscription(RosPath, "/navigation/trajectory", lambda m: setattr(self, "path", m), qos),
            self.create_subscription(String, "/navigation/status", self.receive_mission_status, qos),
            self.create_subscription(Info, "/rtabmap/info", self.receive_slam_event, 10),
            self.create_subscription(UInt64, "/ground_truth/obstacle_contact_samples",
                lambda m: setattr(self, "contact_samples", m.data), qos),
        ]
        self.publish = self.create_client(PublishMap, "/rtabmap/rtabmap/publish_map")
        self.backup = self.create_client(Empty, "/rtabmap/rtabmap/backup", callback_group=ReentrantCallbackGroup())
        self.saving_pub = self.create_publisher(Bool, "/navigation/saving", qos)
        self.service = self.create_service(Trigger, "/navigation/save", self.save_mission_snapshot)
        self.timer = self.create_timer(2.0, self.check_mission_completion)

    def receive_optimized_cloud(self, msg):
        self.cloud, self.cloud_time = msg, time.monotonic()

    def receive_mission_status(self, msg):
        self.status = msg.data

    def receive_slam_event(self, msg):
        if msg.loop_closure_id or msg.proximity_detection_id:
            self.loops += 1

    def check_mission_completion(self):
        if self.publish.service_is_ready() and self.status == "goal reached" and not self.completion_saved:
            request = PublishMap.Request(global_map=True, optimized=True, graph_only=False)
            self.publish.call_async(request)
            if self.cloud is not None and time.monotonic()-self.cloud_time < 3:
                response = self.save_mission_snapshot(None, Trigger.Response())
                self.completion_saved = response.success

    def save_mission_snapshot(self, request, response):
        try:
            if self.saving:
                raise ValueError("save already in progress")
            if self.map is None or self.cloud is None:
                raise ValueError("wait for SLAM occupancy and optimized cloud outputs")
            if not self.backup.service_is_ready():
                raise ValueError("RTAB-Map backup service unavailable")
            self.saving = True
            saved_status = self.status
            self.saving_pub.publish(Bool(data=True))
            # Stop execution before RTAB-Map's serialized close/copy/reopen cycle.
            time.sleep(0.35)
            save_occupancy_map(self.directory, self.map)
            save_optimized_cloud(self.directory, self.cloud)
            # NEVER open the live SQLite DB: RTAB-Map 0.23 aborts on reader locks.
            # Its own service flushes/closes/copies to .back then reopens, under
            # the SLAM processing callback group. Copy only that CLOSED snapshot.
            event = threading.Event()
            future = self.backup.call_async(Empty.Request())
            future.add_done_callback(lambda _: event.set())
            if not event.wait(25):
                raise ValueError("RTAB-Map backup timed out; navigation remains stopped until SLAM returns")
            future.result()
            source = self.directory/"rtabmap.db.back"
            if not source.is_file():
                raise ValueError(f"RTAB-Map did not create backup: {source}")
            shutil.copyfile(source, self.directory/"rtabmap_snapshot.db")
            path = self.graph.poses if self.graph else []
            (self.directory/"optimized_trajectory.csv").write_text("x,y,z,qx,qy,qz,qw\n" + "".join(
                f"{p.position.x},{p.position.y},{p.position.z},{p.orientation.x},{p.orientation.y},{p.orientation.z},{p.orientation.w}\n"
                for p in path))
            trail = self.path.poses if self.path else []
            (self.directory/"executed_trajectory.csv").write_text("stamp_sec,x,y\n"+"".join(
                f"{p.header.stamp.sec+p.header.stamp.nanosec*1e-9},{p.pose.position.x},{p.pose.position.y}\n" for p in trail))
            (self.directory/"results.json").write_text(json.dumps({"status": saved_status,
                "loop_or_proximity_events": self.loops, "frame": "map", "observed_only": True,
                "obstacle_contact_physics_samples": self.contact_samples,
                "collision_validation": "evaluation-only MuJoCo contacts; floor excluded",
                "saved_unix": time.time()}, indent=2)+"\n")
            self.saved = True
            response.success, response.message = True, str(self.directory)
            self.get_logger().info(f"Saved SLAM outputs: {self.directory}")
        except (ValueError, OSError, RuntimeError) as exc:
            response.success, response.message = False, str(exc)
        finally:
            self.saving = False
            if rclpy.ok():
                self.saving_pub.publish(Bool(data=False))
        return response


def run_mission_recorder():
    rclpy.init()
    node = MissionRecorder()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run_mission_recorder()