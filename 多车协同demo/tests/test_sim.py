#!/usr/bin/env python3
"""不依赖窗口的回归：三期地图都能派单，一期能在时限内跑完且不撞车。"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from port_agv.map_model import default_map_path, load_map
from port_agv.world import World


def test_maps_load_and_route():
    for phase in (1, 2, 3, 4):
        port = load_map(default_map_path(phase))
        starts = [port.spawns[0]["waypoint"]] + [s.waypoint for s in port.stations.values()]
        for start in starts:
            for station in port.stations.values():
                path = port.astar(start, station.waypoint)
                assert path[0] == start
                assert path[-1] == station.waypoint


def _run_until_done(phase: int, seconds: float = 360.0):
    world = World.from_map(default_map_path(phase), strategy="nearest", robot_count=3)
    while world.time < seconds and not world.finished:
        world.step(0.05)
    assert world.finished, (phase, world.events[-12:], world.snapshot())
    assert world.collisions == 0, world.collisions
    assert all(task.status == "done" for task in world.tasks)
    return world


def test_phase1_finishes():
    _run_until_done(1)


def test_phase2_and_phase3_finish():
    _run_until_done(2, 480)
    _run_until_done(3, 480)


def test_strategies_assign():
    for strategy in ("sequential", "nearest", "congestion"):
        world = World.from_map(default_map_path(1), strategy=strategy, robot_count=3)
        for _ in range(20):
            world.step(0.05)
        assigned = [task for task in world.tasks if task.status != "queued"]
        assert assigned, strategy


if __name__ == "__main__":
    test_maps_load_and_route()
    test_strategies_assign()
    test_phase1_finishes()
    test_phase2_and_phase3_finish()
    print("ok")
