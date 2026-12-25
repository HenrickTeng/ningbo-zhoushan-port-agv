"""从 YAML 读港口地图，并在路网图上做 A*。扩图只改 YAML。"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import yaml

XY = Tuple[float, float]


@dataclass
class Rect:
    id: str
    x: float
    y: float
    w: float
    h: float
    kind: str = "box"
    label: str = ""

    def contains(self, px: float, py: float, pad: float = 0.0) -> bool:
        return (self.x - pad) <= px <= (self.x + self.w + pad) and (
            self.y - pad
        ) <= py <= (self.y + self.h + pad)

    def ray_hit(self, ox: float, oy: float, dx: float, dy: float, max_range: float) -> Optional[float]:
        """射线与轴对齐矩形求交，返回最近正距离。"""
        tmin, tmax = 0.0, max_range
        for origin, direction, lo, hi in (
            (ox, dx, self.x, self.x + self.w),
            (oy, dy, self.y, self.y + self.h),
        ):
            if abs(direction) < 1e-12:
                if origin < lo or origin > hi:
                    return None
                continue
            t1 = (lo - origin) / direction
            t2 = (hi - origin) / direction
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None
        if tmin <= 1e-6:
            return tmax if tmax > 1e-6 else None
        return tmin


@dataclass
class Waypoint:
    id: str
    x: float
    y: float
    kind: str = "road"


@dataclass
class Station:
    id: str
    waypoint: str
    label: str
    dwell_s: float
    action: str


@dataclass
class Intersection:
    id: str
    waypoint: str
    radius: float
    label: str


@dataclass
class Task:
    id: str
    pickup: str
    dropoff: str
    box: str = ""
    status: str = "queued"
    assigned_to: Optional[str] = None


@dataclass
class PortMap:
    name: str
    title: str
    width: float
    height: float
    scale: str
    notes: str
    one_way: bool
    roads: List[Rect]
    zones: List[Rect]
    obstacles: List[Rect]
    waypoints: Dict[str, Waypoint]
    edges: List[Tuple[str, str]]
    stations: Dict[str, Station]
    intersections: Dict[str, Intersection]
    spawns: List[dict]
    tasks: List[Task]
    holds: List[str] = field(default_factory=list)
    graph: Dict[str, List[Tuple[str, float]]] = field(default_factory=dict)
    obstacle_cell: float = 2.0
    obstacle_grid: Dict[Tuple[int, int], List[Rect]] = field(default_factory=dict)

    def xy(self, waypoint_id: str) -> XY:
        wp = self.waypoints[waypoint_id]
        return wp.x, wp.y

    def station_xy(self, station_id: str) -> XY:
        return self.xy(self.stations[station_id].waypoint)

    def nearest_intersection(self, x: float, y: float) -> Optional[Intersection]:
        best = None
        best_d = 1e9
        for item in self.intersections.values():
            ix, iy = self.xy(item.waypoint)
            d = math.hypot(x - ix, y - iy)
            if d <= item.radius and d < best_d:
                best, best_d = item, d
        return best

    def build_obstacle_index(self) -> None:
        grid: Dict[Tuple[int, int], List[Rect]] = {}
        cell = self.obstacle_cell
        for rect in self.obstacles:
            x0 = int(math.floor(rect.x / cell))
            y0 = int(math.floor(rect.y / cell))
            x1 = int(math.floor((rect.x + rect.w) / cell))
            y1 = int(math.floor((rect.y + rect.h) / cell))
            for ix in range(x0, x1 + 1):
                for iy in range(y0, y1 + 1):
                    grid.setdefault((ix, iy), []).append(rect)
        self.obstacle_grid = grid

    def obstacles_near(self, ox: float, oy: float, radius: float) -> List[Rect]:
        nearby = []
        seen = set()
        cell = self.obstacle_cell
        x0 = int(math.floor((ox - radius) / cell))
        y0 = int(math.floor((oy - radius) / cell))
        x1 = int(math.floor((ox + radius) / cell))
        y1 = int(math.floor((oy + radius) / cell))
        candidates: List[Rect]
        if self.obstacle_grid:
            candidates = []
            for ix in range(x0, x1 + 1):
                for iy in range(y0, y1 + 1):
                    candidates.extend(self.obstacle_grid.get((ix, iy), ()))
        else:
            candidates = self.obstacles
        for rect in candidates:
            if rect.id in seen:
                continue
            seen.add(rect.id)
            nearest_x = min(max(ox, rect.x), rect.x + rect.w)
            nearest_y = min(max(oy, rect.y), rect.y + rect.h)
            if math.hypot(ox - nearest_x, oy - nearest_y) <= radius:
                nearby.append(rect)
        return nearby

    def lidar_range(
        self,
        ox: float,
        oy: float,
        yaw: float,
        max_range: float,
        obstacles: Optional[Sequence[Rect]] = None,
    ) -> float:
        dx, dy = math.cos(yaw), math.sin(yaw)
        hit = max_range
        for rect in self.obstacles if obstacles is None else obstacles:
            dist = rect.ray_hit(ox, oy, dx, dy, max_range)
            if dist is not None and dist < hit:
                hit = dist
        return hit

    def astar(self, start: str, goal: str) -> List[str]:
        if start == goal:
            return [start]
        if start not in self.graph or goal not in self.graph:
            raise KeyError(f"路网点不存在: {start} -> {goal}")

        def h(node: str) -> float:
            ax, ay = self.xy(node)
            bx, by = self.xy(goal)
            return math.hypot(ax - bx, ay - by)

        open_heap: List[Tuple[float, str]] = [(h(start), start)]
        came: Dict[str, str] = {}
        gscore = {start: 0.0}
        closed = set()
        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            if current == goal:
                path = [current]
                while current in came:
                    current = came[current]
                    path.append(current)
                path.reverse()
                return path
            closed.add(current)
            for nxt, cost in self.graph[current]:
                tentative = gscore[current] + cost
                if tentative + 1e-9 < gscore.get(nxt, 1e18):
                    came[nxt] = current
                    gscore[nxt] = tentative
                    heapq.heappush(open_heap, (tentative + h(nxt), nxt))
        raise RuntimeError(f"路网不通: {start} -> {goal}")

    def path_length(self, nodes: Sequence[str]) -> float:
        total = 0.0
        for a, b in zip(nodes, nodes[1:]):
            ax, ay = self.xy(a)
            bx, by = self.xy(b)
            total += math.hypot(ax - bx, ay - by)
        return total


def _rect(raw: dict, default_kind: str) -> Rect:
    return Rect(
        id=str(raw.get("id", default_kind)),
        x=float(raw["x"]),
        y=float(raw["y"]),
        w=float(raw["w"]),
        h=float(raw["h"]),
        kind=str(raw.get("kind", default_kind)),
        label=str(raw.get("label", "")),
    )


def load_map(path: str | Path) -> PortMap:
    path = Path(path)
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    waypoints = {
        name: Waypoint(name, float(item["xy"][0]), float(item["xy"][1]), str(item.get("kind", "road")))
        for name, item in raw["waypoints"].items()
    }
    stations = {
        name: Station(
            id=name,
            waypoint=str(item["waypoint"]),
            label=str(item.get("label", name)),
            dwell_s=float(item.get("dwell_s", 3.0)),
            action=str(item.get("action", "假装装卸")),
        )
        for name, item in raw["stations"].items()
    }
    intersections = {
        name: Intersection(
            id=name,
            waypoint=str(item["waypoint"]),
            radius=float(item.get("radius", 0.28)),
            label=str(item.get("label", name)),
        )
        for name, item in raw.get("intersections", {}).items()
    }
    edges = [(str(a), str(b)) for a, b in raw["edges"]]
    port = PortMap(
        name=str(raw.get("name", path.stem)),
        title=str(raw.get("title", path.stem)),
        width=float(raw["size_m"][0]),
        height=float(raw["size_m"][1]),
        scale=str(raw.get("scale", "1:16")),
        notes=str(raw.get("notes", "")).strip(),
        one_way=bool(raw.get("one_way", True)),
        roads=[_rect(item, "road") for item in raw.get("roads", [])],
        zones=[_rect(item, "zone") for item in raw.get("zones", [])],
        obstacles=[_rect(item, "obstacle") for item in raw.get("obstacles", [])],
        waypoints=waypoints,
        edges=edges,
        stations=stations,
        intersections=intersections,
        spawns=list(raw.get("spawns", [])),
        tasks=[
            Task(str(t["id"]), str(t["pickup"]), str(t["dropoff"]), str(t.get("box", "")))
            for t in raw.get("tasks", [])
        ],
        holds=[name for name, wp in waypoints.items() if wp.kind == "hold"],
    )
    graph: Dict[str, List[Tuple[str, float]]] = {name: [] for name in waypoints}
    for a, b in edges:
        ax, ay = port.xy(a)
        bx, by = port.xy(b)
        cost = math.hypot(ax - bx, ay - by)
        graph[a].append((b, cost))
        if not port.one_way:
            graph[b].append((a, cost))
    for a, b in raw.get("spur_edges", []):
        a, b = str(a), str(b)
        ax, ay = port.xy(a)
        bx, by = port.xy(b)
        cost = math.hypot(ax - bx, ay - by)
        graph[a].append((b, cost))
        graph[b].append((a, cost))
    port.graph = graph
    port.build_obstacle_index()
    _validate(port)
    return port


def _validate(port: PortMap) -> None:
    for station in port.stations.values():
        if station.waypoint not in port.waypoints:
            raise ValueError(f"站点 {station.id} 的路网点不存在")
    for task in port.tasks:
        if task.pickup not in port.stations or task.dropoff not in port.stations:
            raise ValueError(f"任务 {task.id} 的站点不存在")
    for spawn in port.spawns:
        if spawn["waypoint"] not in port.waypoints:
            raise ValueError(f"出生点 {spawn['id']} 的路网点不存在")
    # 预跑一次 A*，扩图时如果边漏了会立刻报错。
    names = list(port.waypoints)
    if len(names) >= 2:
        port.astar(names[0], names[0])
        reachable = 0
        for name in names[1:]:
            try:
                port.astar(names[0], name)
                reachable += 1
            except RuntimeError:
                pass
        if reachable == 0:
            raise ValueError("路网从第一个点走不到任何其他点")


def default_map_path(phase: int = 1) -> Path:
    root = Path(__file__).resolve().parents[1]
    if phase == 4:
        return root / "maps" / "meishan.yaml"
    return root / "maps" / f"phase{phase}.yaml"
