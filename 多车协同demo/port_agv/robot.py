"""OriginBot 差速车的教学运动学模型。不重画外形，只保留官方尺寸和激光雷达。"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from .map_model import PortMap

# 官方 OriginBot 大约 180 x 132 mm。v2 托盘先不画，仿真里到站等待即可。
BODY_LENGTH = 0.180
BODY_WIDTH = 0.132
WHEEL_BASE = 0.108
MAX_V = 0.28
MAX_W = 1.6
LIDAR_MIN = 0.08
LIDAR_MAX = 8.0
LIDAR_BEAMS = 180
FRONT_STOP = 0.10
FOLLOW_GAP = 0.32


def wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


@dataclass
class LidarScan:
    ranges: List[float]
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float = LIDAR_MIN
    range_max: float = LIDAR_MAX


@dataclass
class OriginBot:
    id: str
    x: float
    y: float
    yaw: float
    color: str
    state: str = "idle"
    v: float = 0.0
    w: float = 0.0
    path: List[str] = field(default_factory=list)
    path_index: int = 0
    goal_station: Optional[str] = None
    task_id: Optional[str] = None
    carrying: bool = False
    dwell_left: float = 0.0
    wait_reason: str = ""
    held_intersection: Optional[str] = None
    scan: Optional[LidarScan] = None
    trail: List[Tuple[float, float]] = field(default_factory=list)

    @property
    def radius(self) -> float:
        return 0.5 * math.hypot(BODY_LENGTH, BODY_WIDTH)

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.yaw

    def set_path(self, nodes: Sequence[str]) -> None:
        self.path = list(nodes)
        self.path_index = 1 if len(self.path) > 1 else 0
        self.state = "to_pickup" if not self.carrying else "to_dropoff"
        self.wait_reason = ""

    def current_target(self, port: PortMap) -> Optional[Tuple[float, float]]:
        if not self.path or self.path_index >= len(self.path):
            return None
        return port.xy(self.path[self.path_index])

    def next_waypoint_id(self) -> Optional[str]:
        if not self.path or self.path_index >= len(self.path):
            return None
        return self.path[self.path_index]

    def sense(self, port: PortMap, others: Sequence["OriginBot"], beams: int = LIDAR_BEAMS) -> LidarScan:
        ranges: List[float] = []
        angle_min = -math.pi
        angle_max = math.pi
        beams = max(36, int(beams))
        increment = (angle_max - angle_min) / beams
        nearby = port.obstacles_near(self.x, self.y, LIDAR_MAX)
        for i in range(beams):
            beam_yaw = self.yaw + angle_min + i * increment
            hit = port.lidar_range(self.x, self.y, beam_yaw, LIDAR_MAX, nearby)
            hit = min(hit, _circle_hit(self, others, beam_yaw))
            ranges.append(max(LIDAR_MIN, hit) if hit < LIDAR_MAX else LIDAR_MAX)
        self.scan = LidarScan(ranges, angle_min, angle_max, increment)
        return self.scan

    def front_range(self) -> float:
        if not self.scan:
            return LIDAR_MAX
        # 正前方 ±20°
        beams = self.scan.ranges
        n = len(beams)
        mid = n // 2
        span = max(1, int(n * 20 / 360))
        window = beams[mid - span : mid + span + 1]
        return min(window) if window else LIDAR_MAX

    def step_towards_target(
        self,
        dt: float,
        target: Tuple[float, float],
        slow: bool,
        integrate: bool = True,
        arrive_dist: float = 0.045,
    ) -> bool:
        tx, ty = target
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        if dist < arrive_dist:
            self.v = 0.0
            self.w = 0.0
            return True
        desired = math.atan2(dy, dx)
        err = wrap_angle(desired - self.yaw)
        self.w = max(-MAX_W, min(MAX_W, 2.4 * err))
        speed = MAX_V * (0.35 if slow else 1.0)
        if abs(err) > 0.7:
            speed *= 0.15
        elif abs(err) > 0.35:
            speed *= 0.45
        if dist < 0.18:
            speed *= max(0.25, dist / 0.18)
        self.v = speed
        if integrate:
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            self.yaw = wrap_angle(self.yaw + self.w * dt)
        if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.03:
            self.trail.append((self.x, self.y))
            if len(self.trail) > 400:
                self.trail = self.trail[-400:]
        return False


def _circle_hit(robot: OriginBot, others: Sequence[OriginBot], beam_yaw: float) -> float:
    dx, dy = math.cos(beam_yaw), math.sin(beam_yaw)
    best = LIDAR_MAX
    for other in others:
        if other.id == robot.id:
            continue
        fx, fy = other.x - robot.x, other.y - robot.y
        proj = fx * dx + fy * dy
        if proj <= 0.0:
            continue
        closest = fx * fx + fy * fy - proj * proj
        radius = other.radius
        if closest > radius * radius:
            continue
        offset = math.sqrt(max(0.0, radius * radius - closest))
        hit = proj - offset
        if LIDAR_MIN < hit < best:
            best = hit
    return best
