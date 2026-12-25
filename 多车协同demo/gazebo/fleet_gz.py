#!/usr/bin/env python3
"""Gazebo 多车调度：读世界坐标，按原教学逻辑发 /agvN/cmd_vel。"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from port_agv.map_model import default_map_path
from port_agv.world import World


def _import_gz():
    errors = []
    for transport_name, msgs_name in (
        ("gz.transport13", "gz.msgs10"),
        ("gz.transport14", "gz.msgs11"),
        ("gz.transport12", "gz.msgs9"),
    ):
        try:
            transport = __import__(transport_name, fromlist=["Node"])
            twist_mod = __import__(f"{msgs_name}.twist_pb2", fromlist=["Twist"])
            pose_mod = __import__(f"{msgs_name}.pose_v_pb2", fromlist=["Pose_V"])
            return transport.Node, twist_mod.Twist, pose_mod.Pose_V
        except Exception as exc:  # noqa: BLE001
            errors.append(f"{transport_name}: {exc}")
    raise RuntimeError("找不到 Gazebo Python 接口:\n" + "\n".join(errors))


def yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class FleetGz:
    def __init__(self, world: World, world_name: str):
        Node, Twist, Pose_V = _import_gz()
        self.world = world
        self.Twist = Twist
        self.node = Node()
        self.poses = {}
        self.pubs = {}
        for robot in world.robots:
            self.pubs[robot.id] = self.node.advertise(f"/{robot.id}/cmd_vel", Twist)
        self.node.subscribe(Pose_V, f"/world/{world_name}/dynamic_pose/info", self._on_poses)

    def _on_poses(self, msg) -> None:
        for pose in msg.pose:
            if pose.name in self.pubs:
                self.poses[pose.name] = (
                    pose.position.x,
                    pose.position.y,
                    yaw_from_quat(pose.orientation),
                )

    def publish_cmd(self) -> None:
        for robot in self.world.robots:
            msg = self.Twist()
            msg.linear.x = float(robot.v)
            msg.angular.z = float(robot.w)
            self.pubs[robot.id].publish(msg)

    def spin(self, seconds: float = 0.0) -> None:
        dt = 0.05
        start = time.time()
        last = start
        last_print = 0.0
        while True:
            now = time.time()
            if seconds > 0 and now - start >= seconds:
                for robot in self.world.robots:
                    robot.v = 0.0
                    robot.w = 0.0
                self.publish_cmd()
                break
            if now - last < dt:
                time.sleep(0.005)
                continue
            last = now
            if len(self.poses) < len(self.world.robots):
                self.publish_cmd()
                continue
            self.world.apply_poses(self.poses)
            if not self.world.finished:
                self.world.step(dt, integrate=False, arrive_dist=0.08)
            else:
                for robot in self.world.robots:
                    robot.v = 0.0
                    robot.w = 0.0
            self.publish_cmd()
            if now - last_print >= 1.0:
                last_print = now
                snap = self.world.snapshot()
                print(
                    f"t={snap['time']:.1f}s finished={snap['finished']} "
                    + " ".join(
                        f"{r['id']}:{r['state']}:{r['wait_reason'] or '-'}"
                        for r in snap["robots"]
                    ),
                    flush=True,
                )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", type=int, default=3, choices=[1, 2, 3, 4])
    parser.add_argument("--strategy", default="nearest")
    parser.add_argument("--robots", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=0.0)
    args = parser.parse_args()
    world = World.from_map(default_map_path(args.phase), strategy=args.strategy, robot_count=args.robots)
    world_name = "meishan" if args.phase == 4 else f"phase{args.phase}"
    fleet = FleetGz(world, world_name=world_name)
    print("Gazebo 调度已启动，等待车辆世界坐标 ...", flush=True)
    fleet.spin(args.seconds)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
