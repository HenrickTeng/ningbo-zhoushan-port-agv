"""任务派单。三种策略共用同一张地图和同一个 A*，方便课上对比。"""

from __future__ import annotations

from typing import Iterable, List, Optional, Sequence

from .map_model import PortMap, Task
from .robot import OriginBot

STRATEGIES = ("sequential", "nearest", "congestion")


def idle_robots(robots: Sequence[OriginBot]) -> List[OriginBot]:
    ready = {"idle", "to_hold", "waiting"}
    return [robot for robot in robots if robot.task_id is None and robot.state in ready]


def queued_tasks(tasks: Sequence[Task]) -> List[Task]:
    return [task for task in tasks if task.status == "queued"]


def assign_tasks(
    port: PortMap,
    robots: Sequence[OriginBot],
    tasks: Sequence[Task],
    strategy: str,
    busy_nodes: Iterable[str],
) -> List[str]:
    """给空闲车派单，返回本轮新派出的任务 id。"""
    if strategy not in STRATEGIES:
        raise ValueError(f"未知派单策略: {strategy}")
    logs: List[str] = []
    free = idle_robots(robots)
    pending = queued_tasks(tasks)
    if not free or not pending:
        return logs
    busy = set(busy_nodes)

    if strategy == "sequential":
        for robot, task in zip(free, pending):
            _bind(port, robot, task)
            logs.append(f"{robot.id} 按顺序接到 {task.id}: {task.pickup} → {task.dropoff}")
        return logs

    remaining_robots = list(free)
    remaining_tasks = list(pending)
    while remaining_robots and remaining_tasks:
        best = None
        for robot in remaining_robots:
            start = _nearest_waypoint(port, robot.x, robot.y)
            for task in remaining_tasks:
                try:
                    cost = _cost(port, start, task, strategy, busy)
                except RuntimeError:
                    continue
                if best is None or cost < best[0]:
                    best = (cost, robot, task)
        if best is None:
            break
        assert best is not None
        _, robot, task = best
        _bind(port, robot, task)
        remaining_robots.remove(robot)
        remaining_tasks.remove(task)
        label = "最近优先" if strategy == "nearest" else "拥堵感知"
        logs.append(f"{robot.id} {label}接到 {task.id}: {task.pickup} → {task.dropoff}")
    return logs


def _cost(port: PortMap, start: str, task: Task, strategy: str, busy: set) -> float:
    pickup = port.stations[task.pickup].waypoint
    dropoff = port.stations[task.dropoff].waypoint
    path = port.astar(start, pickup) + port.astar(pickup, dropoff)[1:]
    length = port.path_length(path)
    if strategy != "congestion":
        return length
    penalty = 0.8 * sum(1 for node in path if node in busy)
    return length + penalty


def _bind(port: PortMap, robot: OriginBot, task: Task) -> None:
    start = _nearest_waypoint(port, robot.x, robot.y)
    pickup = port.stations[task.pickup].waypoint
    robot.task_id = task.id
    robot.goal_station = task.pickup
    robot.carrying = False
    robot.set_path(port.astar(start, pickup))
    robot.state = "to_pickup"
    task.status = "assigned"
    task.assigned_to = robot.id


def plan_dropoff(port: PortMap, robot: OriginBot, task: Task) -> None:
    start = _nearest_waypoint(port, robot.x, robot.y)
    dropoff = port.stations[task.dropoff].waypoint
    robot.goal_station = task.dropoff
    robot.carrying = True
    robot.set_path(port.astar(start, dropoff))
    robot.state = "to_dropoff"


def finish_task(robot: OriginBot, task: Task) -> None:
    task.status = "done"
    robot.task_id = None
    robot.goal_station = None
    robot.carrying = False
    robot.path = []
    robot.path_index = 0
    robot.state = "idle"
    robot.wait_reason = ""


def plan_hold(port: PortMap, robot: OriginBot, occupied: set[str]) -> bool:
    """任务结束后离开站点，去空闲停靠位，避免堵住装卸点。"""
    if not port.holds:
        return False
    start = _nearest_waypoint(port, robot.x, robot.y)
    choices = [hold for hold in port.holds if hold not in occupied]
    if not choices:
        choices = list(port.holds)
    best = None
    for hold in choices:
        try:
            path = port.astar(start, hold)
        except RuntimeError:
            continue
        length = port.path_length(path)
        if best is None or length < best[0]:
            best = (length, path)
    if best is None:
        return False
    robot.goal_station = None
    robot.carrying = False
    robot.set_path(best[1])
    robot.state = "to_hold"
    return True


def _nearest_waypoint(port: PortMap, x: float, y: float) -> str:
    best_id = next(iter(port.waypoints))
    best_d = 1e9
    for wp in port.waypoints.values():
        d = (wp.x - x) ** 2 + (wp.y - y) ** 2
        if d < best_d:
            best_id, best_d = wp.id, d
    return best_id
