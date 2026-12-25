"""多车世界：派单、沿路网行驶、路口让行、到站假装装卸。"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from .dispatch import STRATEGIES, assign_tasks, finish_task, plan_dropoff, plan_hold
from .map_model import PortMap, Task, load_map
from .robot import FOLLOW_GAP, FRONT_STOP, OriginBot
from .traffic import IntersectionLocks

COLORS = {
    "agv1": "#c0392b",
    "agv2": "#2b5f8a",
    "agv3": "#3e6b4f",
    "agv4": "#b07a20",
    "agv5": "#6c4b8a",
    "agv6": "#1f7a8c",
    "agv7": "#c45c26",
    "agv8": "#3d5a40",
    "agv9": "#8c3a4a",
    "agv10": "#3454d1",
}


@dataclass
class World:
    port: PortMap
    robots: List[OriginBot]
    tasks: List[Task]
    strategy: str = "nearest"
    time: float = 0.0
    locks: IntersectionLocks = field(default_factory=IntersectionLocks)
    events: List[str] = field(default_factory=list)
    collisions: int = 0
    finished: bool = False

    @classmethod
    def from_map(cls, path, strategy: str = "nearest", robot_count: Optional[int] = None) -> "World":
        port = load_map(path)
        spawns = port.spawns[: robot_count or len(port.spawns)]
        robots = []
        for spawn in spawns:
            wp = port.waypoints[spawn["waypoint"]]
            robots.append(
                OriginBot(
                    id=str(spawn["id"]),
                    x=wp.x,
                    y=wp.y,
                    yaw=float(spawn.get("yaw", 0.0)),
                    color=COLORS.get(str(spawn["id"]), "#444444"),
                )
            )
        tasks = [
            Task(t.id, t.pickup, t.dropoff, t.box)
            for t in port.tasks
        ]
        world = cls(port=port, robots=robots, tasks=tasks, strategy=strategy)
        world.log(f"加载地图 {port.title}，{len(robots)} 台 OriginBot，策略 {strategy}")
        return world

    def log(self, message: str) -> None:
        stamp = f"{self.time:6.1f}s"
        self.events.append(f"[{stamp}] {message}")
        if len(self.events) > 200:
            self.events = self.events[-200:]

    def set_strategy(self, strategy: str) -> None:
        if strategy not in STRATEGIES:
            raise ValueError(strategy)
        self.strategy = strategy
        self.log(f"派单策略改为 {strategy}")

    def apply_poses(self, poses: Dict[str, tuple]) -> None:
        for robot in self.robots:
            pose = poses.get(robot.id)
            if pose is None:
                continue
            robot.x, robot.y, robot.yaw = pose

    def step(self, dt: float, integrate: bool = True, arrive_dist: float = 0.045, sense: bool = True) -> None:
        self.arrive_dist = arrive_dist
        if self.finished:
            return
        self.time += dt
        busy_nodes = self._busy_nodes()
        for line in assign_tasks(self.port, self.robots, self.tasks, self.strategy, busy_nodes):
            self.log(line)

        if sense:
            for robot in self.robots:
                robot.sense(self.port, self.robots)

        for robot in self.robots:
            self._step_robot(robot, dt, integrate=integrate, arrive_dist=arrive_dist)

        self._count_collisions()
        if all(task.status == "done" for task in self.tasks):
            if not self.finished:
                self.finished = True
                done = sum(1 for task in self.tasks if task.status == "done")
                self.log(f"全部任务完成：{done}/{len(self.tasks)}，碰撞计数 {self.collisions}")
            for robot in self.robots:
                if robot.state in ("to_hold", "waiting") and robot.task_id is None:
                    robot.state = "idle"
                    robot.v = 0.0
                    robot.w = 0.0
                    robot.wait_reason = ""

    def snapshot(self) -> Dict:
        return {
            "time": self.time,
            "strategy": self.strategy,
            "finished": self.finished,
            "collisions": self.collisions,
            "locks": self.locks.snapshot(),
            "tasks": [
                {
                    "id": t.id,
                    "pickup": t.pickup,
                    "dropoff": t.dropoff,
                    "status": t.status,
                    "assigned_to": t.assigned_to,
                }
                for t in self.tasks
            ],
            "robots": [
                {
                    "id": r.id,
                    "x": r.x,
                    "y": r.y,
                    "yaw": r.yaw,
                    "state": r.state,
                    "task_id": r.task_id,
                    "carrying": r.carrying,
                    "wait_reason": r.wait_reason,
                    "held_intersection": r.held_intersection,
                    "front_range": r.front_range(),
                }
                for r in self.robots
            ],
        }

    def _busy_nodes(self) -> List[str]:
        busy = []
        for robot in self.robots:
            node = robot.next_waypoint_id()
            if node:
                busy.append(node)
            if robot.held_intersection:
                busy.append(self.port.intersections[robot.held_intersection].waypoint)
        return busy

    def _step_robot(self, robot: OriginBot, dt: float, integrate: bool = True, arrive_dist: float = 0.045) -> None:
        if robot.state in ("loading", "unloading"):
            robot.v = 0.0
            robot.w = 0.0
            robot.dwell_left -= dt
            if robot.dwell_left <= 0:
                self._finish_dwell(robot)
            return

        if robot.state == "idle":
            robot.v = 0.0
            robot.w = 0.0
            return

        if robot.task_id is None and robot.state == "waiting" and not robot.path:
            robot.state = "idle"
            robot.wait_reason = ""
            return

        target = robot.current_target(self.port)
        if target is None:
            if robot.state == "to_hold":
                robot.state = "idle"
                robot.path = []
                robot.wait_reason = ""
                return
            self._arrive_station(robot)
            return

        next_id = robot.next_waypoint_id()
        intersection = self._intersection_of(next_id)
        approaching = False
        if intersection:
            ix, iy = self.port.xy(intersection.waypoint)
            dist = math.hypot(robot.x - ix, robot.y - iy)
            approaching = dist < intersection.radius + 0.22
            if approaching and robot.held_intersection != intersection.id:
                holder = self.locks.holder(intersection.id)
                if robot.task_id is None and self._tasked_robot_near(intersection, robot.id):
                    # 回库车让出作业车通道，沿原路退开一点。
                    back = 0.04
                    if integrate:
                        robot.x -= back * math.cos(robot.yaw)
                        robot.y -= back * math.sin(robot.yaw)
                        robot.v = 0.0
                        robot.w = 0.0
                    else:
                        robot.v = -0.08
                        robot.w = 0.0
                    robot.wait_reason = f"让行{intersection.label}"
                    robot.state = "waiting"
                    return
                if holder and holder != robot.id:
                    holder_robot = self._robot(holder)
                    if (
                        robot.task_id
                        and holder_robot
                        and holder_robot.task_id is None
                        and math.hypot(holder_robot.x - ix, holder_robot.y - iy) > intersection.radius
                    ):
                        self.locks.yield_to(intersection.id, holder, robot.id)
                        holder_robot.held_intersection = None
                if not self.locks.request(intersection.id, robot.id):
                    robot.v = 0.0
                    robot.w = 0.0
                    robot.wait_reason = f"等{intersection.label}"
                    robot.state = "waiting"
                    return
                robot.held_intersection = intersection.id
                robot.wait_reason = ""
                if robot.state == "waiting":
                    robot.state = self._cruise_state(robot)

        if self._blocked_by_leader(robot) or self._lidar_sees_robot(robot):
            robot.v = 0.0
            robot.w = 0.0
            robot.wait_reason = "跟车或雷达停车"
            robot.state = "waiting"
            return

        if robot.state == "waiting":
            robot.state = self._cruise_state(robot)
            robot.wait_reason = ""

        arrived = robot.step_towards_target(
            dt, target, slow=approaching, integrate=integrate, arrive_dist=arrive_dist
        )
        if arrived:
            robot.path_index += 1
            if robot.held_intersection:
                held = self.port.intersections[robot.held_intersection]
                hx, hy = self.port.xy(held.waypoint)
                if math.hypot(robot.x - hx, robot.y - hy) > held.radius * 0.55:
                    self.locks.release(robot.held_intersection, robot.id)
                    robot.held_intersection = None
            if robot.path_index >= len(robot.path):
                if robot.state == "to_hold":
                    robot.state = "idle"
                    robot.path = []
                    robot.wait_reason = ""
                    self.log(f"{robot.id} 回到停靠位，等待下一单")
                else:
                    self._arrive_station(robot)

        if robot.held_intersection:
            held = self.port.intersections[robot.held_intersection]
            hx, hy = self.port.xy(held.waypoint)
            if math.hypot(robot.x - hx, robot.y - hy) > held.radius + 0.08:
                self.locks.release(robot.held_intersection, robot.id)
                robot.held_intersection = None

    def _arrive_station(self, robot: OriginBot) -> None:
        if not robot.goal_station:
            robot.state = "idle"
            return
        station = self.port.stations[robot.goal_station]
        robot.v = 0.0
        robot.w = 0.0
        robot.dwell_left = station.dwell_s
        if robot.carrying:
            robot.state = "unloading"
            self.log(f"{robot.id} 到达 {station.label}，{station.action}（卸货）{station.dwell_s:.1f}s")
        else:
            robot.state = "loading"
            self.log(f"{robot.id} 到达 {station.label}，{station.action}（装货）{station.dwell_s:.1f}s")

    def _finish_dwell(self, robot: OriginBot) -> None:
        task = self._task(robot.task_id)
        if task is None:
            robot.state = "idle"
            return
        if robot.state == "loading":
            plan_dropoff(self.port, robot, task)
            self.log(f"{robot.id} 装货等待结束，前往 {self.port.stations[task.dropoff].label}")
            return
        finish_task(robot, task)
        self.locks.release_all(robot.id)
        robot.held_intersection = None
        self.log(f"{robot.id} 完成 {task.id}")
        if any(item.status == "queued" for item in self.tasks):
            return
        occupied = set()
        for other in self.robots:
            if other.id == robot.id:
                continue
            node = other.next_waypoint_id()
            if node:
                occupied.add(node)
            if other.state in ("idle", "to_hold") and self.port.holds:
                nearest = min(
                    self.port.holds,
                    key=lambda hold: (self.port.xy(hold)[0] - other.x) ** 2
                    + (self.port.xy(hold)[1] - other.y) ** 2,
                )
                occupied.add(nearest)
        if plan_hold(self.port, robot, occupied):
            self.log(f"{robot.id} 离开站点，前往停靠位")

    def _lidar_sees_robot(self, robot: OriginBot) -> bool:
        # 静态箱子由路网保证不穿；雷达急停只针对其他车，避免路边箱子误触发。
        hx, hy = math.cos(robot.yaw), math.sin(robot.yaw)
        for other in self.robots:
            if other.id == robot.id:
                continue
            dx, dy = other.x - robot.x, other.y - robot.y
            dist = math.hypot(dx, dy)
            if dist < 1e-6:
                return True
            ahead = (dx * hx + dy * hy) / dist
            if ahead > 0.55 and dist - other.radius < FRONT_STOP:
                return True
        return False

    def _blocked_by_leader(self, robot: OriginBot) -> bool:
        hx, hy = math.cos(robot.yaw), math.sin(robot.yaw)
        for other in self.robots:
            if other.id == robot.id:
                continue
            dx, dy = other.x - robot.x, other.y - robot.y
            dist = math.hypot(dx, dy)
            if dist > FOLLOW_GAP:
                continue
            if dist < 1e-6:
                return True
            ahead = (dx * hx + dy * hy) / dist
            if ahead > 0.35:
                return True
        return False

    def _intersection_of(self, waypoint_id: Optional[str]):
        if not waypoint_id:
            return None
        for item in self.port.intersections.values():
            if item.waypoint == waypoint_id:
                return item
        return None

    def _cruise_state(self, robot: OriginBot) -> str:
        if robot.task_id is None:
            return "to_hold"
        return "to_dropoff" if robot.carrying else "to_pickup"

    def _robot(self, robot_id: str) -> Optional[OriginBot]:
        for robot in self.robots:
            if robot.id == robot_id:
                return robot
        return None

    def _tasked_robot_near(self, intersection, self_id: str) -> bool:
        ix, iy = self.port.xy(intersection.waypoint)
        for other in self.robots:
            if other.id == self_id or not other.task_id:
                continue
            if math.hypot(other.x - ix, other.y - iy) < intersection.radius + 0.35:
                return True
        return False

    def _task(self, task_id: Optional[str]) -> Optional[Task]:
        if not task_id:
            return None
        for task in self.tasks:
            if task.id == task_id:
                return task
        return None

    def _count_collisions(self) -> None:
        for i, a in enumerate(self.robots):
            for b in self.robots[i + 1 :]:
                if math.hypot(a.x - b.x, a.y - b.y) < 0.10:
                    self.collisions += 1
                    self.log(f"碰撞警告 {a.id} 与 {b.id}")
