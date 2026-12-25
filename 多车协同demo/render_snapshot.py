#!/usr/bin/env python3
"""无窗口渲染一张俯视图，便于检查地图和多车状态。"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Rectangle

_cjk = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
if Path(_cjk).exists():
    font_manager.fontManager.addfont(_cjk)
    plt.rcParams["font.family"] = "Noto Sans CJK JP"
    plt.rcParams["axes.unicode_minus"] = False

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from port_agv.map_model import default_map_path
from port_agv.world import World


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", type=int, default=1)
    parser.add_argument("--seconds", type=float, default=18.0)
    parser.add_argument("--out", default=str(ROOT / "output" / "phase1_snapshot.png"))
    args = parser.parse_args()

    world = World.from_map(default_map_path(args.phase), strategy="nearest", robot_count=3)
    while world.time < args.seconds and not world.finished:
        world.step(0.05)

    port = world.port
    fig, ax = plt.subplots(figsize=(10, 10 * port.height / port.width + 0.6))
    ax.set_aspect("equal")
    ax.set_xlim(-0.15, port.width + 0.15)
    ax.set_ylim(-0.15, port.height + 0.15)
    ax.add_patch(Rectangle((0, 0), port.width, port.height, facecolor="#eeebe4", edgecolor="#cdc8bc"))
    for zone in port.zones:
        ax.add_patch(Rectangle((zone.x, zone.y), zone.w, zone.h, facecolor="#f7f5ef", edgecolor="#dfd9cd", lw=0.6))
    for road in port.roads:
        ax.add_patch(Rectangle((road.x, road.y), road.w, road.h, facecolor="#9aa0a6", edgecolor="none"))
    for obs in port.obstacles:
        color = {"box40": "#b8543f", "box20": "#c8a02c", "pillar": "#4f5559", "wall": "#5b6165"}.get(obs.kind, "#888")
        ax.add_patch(Rectangle((obs.x, obs.y), obs.w, obs.h, facecolor=color, edgecolor="none"))
    for station in port.stations.values():
        x, y = port.xy(station.waypoint)
        ax.scatter([x], [y], c="#0f4c5c", s=18, zorder=4)
        ax.text(x, y + 0.06, station.label, ha="center", va="bottom", fontsize=8, color="#0f4c5c")

    selected = world.robots[0]
    if selected.scan:
        for i in range(0, len(selected.scan.ranges), 4):
            rng = selected.scan.ranges[i]
            ang = selected.yaw + selected.scan.angle_min + i * selected.scan.angle_increment
            ax.plot(
                [selected.x, selected.x + rng * math.cos(ang)],
                [selected.y, selected.y + rng * math.sin(ang)],
                color="#e07a5f",
                lw=0.4,
                alpha=0.7,
            )

    for robot in world.robots:
        body = FancyBboxPatch(
            (robot.x - 0.09, robot.y - 0.066),
            0.18,
            0.132,
            boxstyle="round,pad=0.004,rounding_size=0.01",
            facecolor=robot.color,
            edgecolor="white",
            mutation_aspect=1,
        )
        # 旋转车体
        from matplotlib.transforms import Affine2D

        body.set_transform(Affine2D().rotate_around(robot.x, robot.y, robot.yaw) + ax.transData)
        ax.add_patch(body)
        ax.text(robot.x, robot.y + 0.12, f"{robot.id} {robot.state}", color=robot.color, ha="center", fontsize=8)

    ax.set_title(f"{port.title}   t={world.time:.1f}s   策略={world.strategy}")
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    print(args.out)


if __name__ == "__main__":
    main()
