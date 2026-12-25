#!/usr/bin/env python3
"""启动多车协同教学 Demo。默认打开三期三维港口窗口。"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from port_agv.dispatch import STRATEGIES
from port_agv.map_model import default_map_path
from port_agv.world import World


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="OriginBot 港口多车协同教学仿真")
    parser.add_argument("--map", default="", help="地图 YAML；不填则按 --phase 选择")
    parser.add_argument("--phase", type=int, choices=[1, 2, 3, 4], default=3, help="1/2/3 是教室沙盘，4 是梅东码头 OSM 大场景")
    parser.add_argument("--strategy", default="nearest", choices=STRATEGIES)
    parser.add_argument("--robots", type=int, default=0, help="车辆数；0 表示用地图上的全部出生点")
    parser.add_argument("--headless", action="store_true", help="不打开窗口，只跑仿真")
    parser.add_argument("--seconds", type=float, default=180.0, help="无窗口模式最长仿真时间")
    parser.add_argument("--save", default="", help="无窗口模式把结果写到这个文本文件")
    parser.add_argument("--2d", dest="use_2d", action="store_true", help="使用原来的二维俯视窗口")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    map_path = Path(args.map) if args.map else default_map_path(args.phase)
    robot_count = args.robots if args.robots > 0 else None
    world = World.from_map(map_path, strategy=args.strategy, robot_count=robot_count)
    if not args.headless:
        if args.use_2d:
            from port_agv.viz_tk import run_gui
        else:
            from port_agv.viz_gl import run_gui
        run_gui(world)
        return 0

    dt = 0.05
    limit = args.seconds
    while world.time < limit and not world.finished:
        world.step(dt)
    snap = world.snapshot()
    lines = [
        f"map={map_path}",
        f"time={snap['time']:.2f}",
        f"finished={snap['finished']}",
        f"collisions={snap['collisions']}",
        f"strategy={snap['strategy']}",
    ]
    for task in snap["tasks"]:
        lines.append(f"{task['id']} {task['status']} {task['assigned_to']} {task['pickup']}->{task['dropoff']}")
    for event in world.events:
        lines.append(event)
    text = "\n".join(lines) + "\n"
    print(text)
    if args.save:
        Path(args.save).write_text(text, encoding="utf-8")
    done = all(task["status"] == "done" for task in snap["tasks"])
    return 0 if done and snap["collisions"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
