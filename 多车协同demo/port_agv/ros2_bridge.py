#!/usr/bin/env python3
"""把教学仿真接到 ROS 2：每台车发布 /agvN/scan 和 /agvN/odom。

没有 Gazebo 时，学生仍然可以用 OriginBot 课上的方式看雷达和里程计：
  ros2 topic echo /agv1/scan
  ros2 topic echo /agv1/odom
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from port_agv.map_model import default_map_path
from port_agv.world import World


class FleetBridge(Node):
    def __init__(self, world: World):
        super().__init__("port_agv_fleet")
        self.world = world
        self.scan_pubs = {}
        self.odom_pubs = {}
        self.tf = TransformBroadcaster(self)
        for robot in world.robots:
            self.scan_pubs[robot.id] = self.create_publisher(LaserScan, f"/{robot.id}/scan", 10)
            self.odom_pubs[robot.id] = self.create_publisher(Odometry, f"/{robot.id}/odom", 10)
        self.timer = self.create_timer(0.05, self._tick)
        self.get_logger().info("多车教学仿真已接到 ROS 2，雷达话题 /agv1/scan /agv2/scan /agv3/scan")

    def _tick(self) -> None:
        if not self.world.finished:
            self.world.step(0.05)
        now = self.get_clock().now().to_msg()
        for robot in self.world.robots:
            self._publish_scan(robot, now)
            self._publish_odom(robot, now)

    def _publish_scan(self, robot, stamp) -> None:
        if robot.scan is None:
            return
        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = f"{robot.id}/laser_link"
        msg.angle_min = float(robot.scan.angle_min)
        msg.angle_max = float(robot.scan.angle_max)
        msg.angle_increment = float(robot.scan.angle_increment)
        msg.range_min = float(robot.scan.range_min)
        msg.range_max = float(robot.scan.range_max)
        msg.ranges = [float(v) for v in robot.scan.ranges]
        self.scan_pubs[robot.id].publish(msg)

    def _publish_odom(self, robot, stamp) -> None:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "map"
        msg.child_frame_id = f"{robot.id}/base_footprint"
        msg.pose.pose.position.x = robot.x
        msg.pose.pose.position.y = robot.y
        msg.pose.pose.orientation.z = math.sin(robot.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(robot.yaw / 2.0)
        msg.twist.twist.linear.x = robot.v
        msg.twist.twist.angular.z = robot.w
        self.odom_pubs[robot.id].publish(msg)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "map"
        tf.child_frame_id = f"{robot.id}/base_footprint"
        tf.transform.translation.x = robot.x
        tf.transform.translation.y = robot.y
        tf.transform.rotation.z = math.sin(robot.yaw / 2.0)
        tf.transform.rotation.w = math.cos(robot.yaw / 2.0)
        self.tf.sendTransform(tf)


def main() -> None:
    rclpy.init()
    world = World.from_map(default_map_path(1), strategy="nearest", robot_count=3)
    node = FleetBridge(world)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
