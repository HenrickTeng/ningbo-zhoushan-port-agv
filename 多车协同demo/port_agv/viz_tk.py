"""教学用俯视窗口：地图、三台车、激光雷达、派单和路口令牌。"""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import ttk
from typing import Optional

from .dispatch import STRATEGIES
from .map_model import default_map_path
from .world import World

FONT = ("Noto Sans CJK SC", 10)
FONT_B = ("Noto Sans CJK SC", 11, "bold")
FONT_S = ("Noto Sans CJK SC", 9)

ZONE_FILL = {
    "yard": "#f2efe6",
    "gate": "#dedacd",
    "open": "#efece2",
    "quay": "#d3cdbe",
    "water": "#8db6c0",
    "zone": "#f7f5ef",
}

MAP_CHOICES = (
    ("一期 3.6×2.7 m", 1),
    ("二期 5.4×4.2 m", 2),
    ("三期 6.0×4.8 m", 3),
    ("梅山大场景 40.7×19.6 m", 4),
)
OBS_FILL = {
    "box40": "#b8543f",
    "box20": "#c8a02c",
    "pillar": "#4f5559",
    "wall": "#5b6165",
    "obstacle": "#8d99a6",
}


class DemoApp:
    def __init__(self, world: World, scale_px: float | None = None):
        self.world = world
        self.margin = 36
        self.paused = False
        self.speed = 1.0
        self.show_lidar = True
        self.show_camera = False
        self.selected = world.robots[0].id if world.robots else None
        self.root = tk.Tk()
        self.root.title("宁波舟山港 · OriginBot 多车协同教学 Demo")
        self.root.configure(bg="#ece8df")
        self.scale = scale_px or self._fit_scale()
        self._build()
        self._tick()

    def _fit_scale(self) -> float:
        screen_w = max(1280, self.root.winfo_screenwidth())
        screen_h = max(800, self.root.winfo_screenheight())
        usable_w = screen_w - 420
        usable_h = screen_h - 120
        port = self.world.port
        return max(18.0, min(usable_w / port.width, usable_h / port.height, 280.0))

    def run(self) -> None:
        self.root.mainloop()

    def _build(self) -> None:
        port = self.world.port
        canvas_w = int(port.width * self.scale + self.margin * 2)
        canvas_h = int(port.height * self.scale + self.margin * 2)
        left = tk.Frame(self.root, bg="#ece8df")
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        right = tk.Frame(self.root, bg="#f7f5ef", width=360)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        self.canvas = tk.Canvas(left, width=canvas_w, height=canvas_h, bg="#eeebe4", highlightthickness=0)
        self.canvas.pack(padx=8, pady=8)
        self.canvas.bind("<Button-1>", self._on_click)

        tk.Label(right, text=port.title, font=FONT_B, bg="#f7f5ef", wraplength=330, justify=tk.LEFT).pack(
            anchor="w", padx=12, pady=(12, 4)
        )
        tk.Label(
            right,
            text="车到站后原地等待，假装装卸。激光雷达必开，相机只画视野。",
            font=FONT_S,
            bg="#f7f5ef",
            fg="#5b6165",
            wraplength=330,
            justify=tk.LEFT,
        ).pack(anchor="w", padx=12)

        tk.Label(right, text="港口地图", font=FONT_B, bg="#f7f5ef").pack(anchor="w", padx=12, pady=(8, 2))
        self.map_var = tk.StringVar(value=self._map_label())
        map_box = ttk.Combobox(
            right,
            textvariable=self.map_var,
            values=[name for name, _ in MAP_CHOICES],
            state="readonly",
            width=22,
        )
        map_box.pack(anchor="w", padx=12)
        map_box.bind("<<ComboboxSelected>>", self._on_map)

        ctrl = tk.Frame(right, bg="#f7f5ef")
        ctrl.pack(fill=tk.X, padx=12, pady=8)
        self.pause_btn = ttk.Button(ctrl, text="暂停", command=self._toggle_pause)
        self.pause_btn.pack(side=tk.LEFT)
        ttk.Button(ctrl, text="单步", command=self._single_step).pack(side=tk.LEFT, padx=6)
        ttk.Label(ctrl, text="倍速").pack(side=tk.LEFT, padx=(8, 2))
        self.speed_var = tk.StringVar(value="1x")
        speed = ttk.Combobox(ctrl, textvariable=self.speed_var, values=["0.5x", "1x", "2x", "4x"], width=5, state="readonly")
        speed.pack(side=tk.LEFT)
        speed.bind("<<ComboboxSelected>>", self._on_speed)

        tk.Label(right, text="派单策略", font=FONT_B, bg="#f7f5ef").pack(anchor="w", padx=12, pady=(8, 2))
        self.strategy_var = tk.StringVar(value=self.world.strategy)
        for key, label in (
            ("sequential", "L0 顺序分配"),
            ("nearest", "L1 最近优先"),
            ("congestion", "L2 拥堵感知"),
        ):
            tk.Radiobutton(
                right,
                text=label,
                value=key,
                variable=self.strategy_var,
                command=self._on_strategy,
                bg="#f7f5ef",
                font=FONT,
                anchor="w",
            ).pack(fill=tk.X, padx=16)

        opts = tk.Frame(right, bg="#f7f5ef")
        opts.pack(fill=tk.X, padx=12, pady=6)
        self.lidar_var = tk.BooleanVar(value=True)
        self.camera_var = tk.BooleanVar(value=False)
        tk.Checkbutton(opts, text="显示激光雷达", variable=self.lidar_var, bg="#f7f5ef", font=FONT, command=self._on_flags).pack(
            anchor="w"
        )
        tk.Checkbutton(opts, text="显示相机视野", variable=self.camera_var, bg="#f7f5ef", font=FONT, command=self._on_flags).pack(
            anchor="w"
        )

        self.status = tk.Label(right, text="", font=FONT_S, bg="#f7f5ef", justify=tk.LEFT, anchor="nw")
        self.status.pack(fill=tk.X, padx=12, pady=6)

        tk.Label(right, text="事件", font=FONT_B, bg="#f7f5ef").pack(anchor="w", padx=12)
        self.log = tk.Text(right, height=18, font=FONT_S, bg="#fff", wrap=tk.WORD)
        self.log.pack(fill=tk.BOTH, expand=True, padx=12, pady=(2, 12))

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.pause_btn.configure(text="继续" if self.paused else "暂停")

    def _single_step(self) -> None:
        self.world.step(0.05, sense=False)
        selected = self._selected_robot()
        if selected is not None:
            selected.sense(self.world.port, self.world.robots, beams=72)
        self._draw()

    def _on_speed(self, _event=None) -> None:
        self.speed = float(self.speed_var.get().replace("x", ""))

    def _map_label(self) -> str:
        title = self.world.port.title
        for name, _phase in MAP_CHOICES:
            if name.split()[0] in title or name[:2] in title:
                return name
        if "梅东" in title or "梅山" in title:
            return MAP_CHOICES[-1][0]
        return MAP_CHOICES[0][0]

    def _on_map(self, _event=None) -> None:
        chosen = self.map_var.get()
        phase = next(phase for name, phase in MAP_CHOICES if name == chosen)
        strategy = self.strategy_var.get()
        self.world = World.from_map(default_map_path(phase), strategy=strategy, robot_count=None)
        self.selected = self.world.robots[0].id if self.world.robots else None
        self.scale = self._fit_scale()
        port = self.world.port
        self.canvas.configure(
            width=int(port.width * self.scale + self.margin * 2),
            height=int(port.height * self.scale + self.margin * 2),
        )
        self.paused = False
        self.pause_btn.configure(text="暂停")

    def _on_strategy(self) -> None:
        self.world.set_strategy(self.strategy_var.get())

    def _on_flags(self) -> None:
        self.show_lidar = bool(self.lidar_var.get())
        self.show_camera = bool(self.camera_var.get())

    def _on_click(self, event) -> None:
        x, y = self._from_canvas(event.x, event.y)
        best = None
        best_d = 0.18
        for robot in self.world.robots:
            d = math.hypot(robot.x - x, robot.y - y)
            if d < best_d:
                best, best_d = robot.id, d
        if best:
            self.selected = best

    def _tick(self) -> None:
        if not self.paused and not self.world.finished:
            steps = max(1, int(self.speed * 2))
            for _ in range(steps):
                self.world.step(0.05, sense=False)
        if self.show_lidar:
            selected = self._selected_robot()
            if selected is not None:
                selected.sense(self.world.port, self.world.robots, beams=72)
        self._draw()
        self.root.after(50, self._tick)

    def _to_canvas(self, x: float, y: float) -> tuple[float, float]:
        cx = self.margin + x * self.scale
        cy = self.margin + (self.world.port.height - y) * self.scale
        return cx, cy

    def _from_canvas(self, cx: float, cy: float) -> tuple[float, float]:
        x = (cx - self.margin) / self.scale
        y = self.world.port.height - (cy - self.margin) / self.scale
        return x, y

    def _rect(self, x, y, w, h, **kwargs):
        x0, y0 = self._to_canvas(x, y + h)
        x1, y1 = self._to_canvas(x + w, y)
        return self.canvas.create_rectangle(x0, y0, x1, y1, **kwargs)

    def _draw(self) -> None:
        self.canvas.delete("all")
        port = self.world.port
        self._rect(0, 0, port.width, port.height, fill="#eeebe4", outline="#cdc8bc", width=2)
        for zone in port.zones:
            self._rect(zone.x, zone.y, zone.w, zone.h, fill=ZONE_FILL.get(zone.kind, "#f7f5ef"), outline="#dfd9cd")
            if zone.label:
                tx, ty = self._to_canvas(zone.x + zone.w / 2, zone.y + zone.h / 2)
                self.canvas.create_text(tx, ty, text=zone.label, fill="#6f7673", font=FONT_S)
        for road in port.roads:
            self._rect(road.x, road.y, road.w, road.h, fill="#9aa0a6", outline="")
        for obs in port.obstacles:
            color = OBS_FILL.get(obs.kind, "#8d99a6")
            if obs.kind == "box40":
                color = "#b8543f" if hash(obs.id) % 2 == 0 else "#3f6b8c"
            self._rect(obs.x, obs.y, obs.w, obs.h, fill=color, outline="#000000")

        for a, b in port.edges:
            x0, y0 = self._to_canvas(*port.xy(a))
            x1, y1 = self._to_canvas(*port.xy(b))
            self.canvas.create_line(x0, y0, x1, y1, fill="#ffffff", dash=(4, 4), width=1)

        for item in port.intersections.values():
            ix, iy = port.xy(item.waypoint)
            cx, cy = self._to_canvas(ix, iy)
            r = item.radius * self.scale
            holder = self.world.locks.holder(item.id)
            outline = "#c0392b" if holder else "#2b5f8a"
            self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, outline=outline, width=2)
            if holder:
                self.canvas.create_text(cx, cy - r - 8, text=holder, fill=outline, font=FONT_S)

        for station in port.stations.values():
            sx, sy = port.xy(station.waypoint)
            cx, cy = self._to_canvas(sx, sy)
            self.canvas.create_rectangle(cx - 5, cy - 5, cx + 5, cy + 5, fill="#0f4c5c", outline="")
            self.canvas.create_text(cx, cy + 12, text=station.label, fill="#0f4c5c", font=FONT_S)

        selected = self._selected_robot()
        if selected and self.show_lidar and selected.scan:
            self._draw_lidar(selected)
        if selected and self.show_camera:
            self._draw_camera(selected)

        for robot in self.world.robots:
            self._draw_robot(robot)

        self._draw_status()

    def _draw_lidar(self, robot) -> None:
        scan = robot.scan
        n = len(scan.ranges)
        step = max(1, n // 60)
        for i in range(0, n, step):
            rng = scan.ranges[i]
            ang = robot.yaw + scan.angle_min + i * scan.angle_increment
            x2 = robot.x + rng * math.cos(ang)
            y2 = robot.y + rng * math.sin(ang)
            x0, y0 = self._to_canvas(robot.x, robot.y)
            x1, y1 = self._to_canvas(x2, y2)
            self.canvas.create_line(x0, y0, x1, y1, fill="#e07a5f", width=1)

    def _draw_camera(self, robot) -> None:
        fov = math.radians(80)
        reach = 0.9
        pts = [self._to_canvas(robot.x, robot.y)]
        for ang in (robot.yaw - fov / 2, robot.yaw + fov / 2):
            pts.append(self._to_canvas(robot.x + reach * math.cos(ang), robot.y + reach * math.sin(ang)))
        self.canvas.create_polygon(*sum(([p[0], p[1]] for p in pts), []), fill="#8db6c0", outline="#3f6b8c", stipple="gray50")

    def _draw_robot(self, robot) -> None:
        if len(robot.trail) > 1:
            coords = []
            for x, y in robot.trail:
                cx, cy = self._to_canvas(x, y)
                coords.extend([cx, cy])
            self.canvas.create_line(*coords, fill=robot.color, width=1)

        length, width = 0.180 * self.scale, 0.132 * self.scale
        cx, cy = self._to_canvas(robot.x, robot.y)
        corners = []
        for dx, dy in ((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)):
            lx, ly = dx * 0.180, dy * 0.132
            rx = robot.x + lx * math.cos(robot.yaw) - ly * math.sin(robot.yaw)
            ry = robot.y + lx * math.sin(robot.yaw) + ly * math.cos(robot.yaw)
            corners.extend(self._to_canvas(rx, ry))
        outline = "#111111" if robot.id == self.selected else "#ffffff"
        self.canvas.create_polygon(*corners, fill=robot.color, outline=outline, width=2)
        hx = robot.x + 0.10 * math.cos(robot.yaw)
        hy = robot.y + 0.10 * math.sin(robot.yaw)
        self.canvas.create_line(cx, cy, *self._to_canvas(hx, hy), fill="#ffffff", width=2)
        label = robot.id
        if robot.state in ("loading", "unloading"):
            label += " 装卸中"
        elif robot.state == "waiting":
            label += " 等待"
        self.canvas.create_text(cx, cy - width, text=label, fill=robot.color, font=FONT_S)

    def _selected_robot(self):
        for robot in self.world.robots:
            if robot.id == self.selected:
                return robot
        return self.world.robots[0] if self.world.robots else None

    def _draw_status(self) -> None:
        snap = self.world.snapshot()
        lines = [
            f"时间 {snap['time']:.1f}s    碰撞 {snap['collisions']}",
            f"策略 {snap['strategy']}    {'已完成' if snap['finished'] else '运行中'}",
            "",
        ]
        for robot in snap["robots"]:
            task = robot["task_id"] or "-"
            wait = f"  {robot['wait_reason']}" if robot["wait_reason"] else ""
            cargo = "载箱" if robot["carrying"] else "空车"
            lines.append(f"{robot['id']}  {robot['state']}  {task}  {cargo}{wait}")
            lines.append(f"    前方雷达 {robot['front_range']:.2f} m")
        lines.append("")
        for task in snap["tasks"]:
            who = task["assigned_to"] or "-"
            lines.append(f"{task['id']} {task['status']:8} {who}  {task['pickup']}→{task['dropoff']}")
        self.status.configure(text="\n".join(lines))
        self.log.delete("1.0", tk.END)
        self.log.insert(tk.END, "\n".join(self.world.events[-18:]))
        self.log.see(tk.END)


def run_gui(world: World) -> None:
    DemoApp(world).run()
