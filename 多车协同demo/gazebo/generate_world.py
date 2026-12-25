#!/usr/bin/env python3
"""把同一份 YAML 地图生成 Gazebo Harmonic 港口世界，并放入三台 OriginBot。"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from port_agv.map_model import default_map_path, load_map
from port_agv.world import COLORS

BOX_H = {"box40": 0.162, "box20": 0.162, "pillar": 0.12, "wall": 0.20, "obstacle": 0.15}
ZONE_COLOR = {
    "yard": "0.93 0.91 0.86 1",
    "gate": "0.84 0.82 0.76 1",
    "open": "0.91 0.89 0.84 1",
    "quay": "0.80 0.77 0.70 1",
    "water": "0.35 0.58 0.66 1",
    "zone": "0.94 0.93 0.90 1",
}
OBS_COLOR = {
    "box40": "0.72 0.33 0.25 1",
    "box20": "0.78 0.63 0.17 1",
    "pillar": "0.31 0.33 0.35 1",
    "wall": "0.36 0.38 0.40 1",
}


def sdf_box(
    name: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    color: str,
    collide: bool = True,
) -> str:
    collision = (
        f"""
        <collision name="collision">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>"""
        if collide
        else ""
    )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">{collision}
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>"""


def _rgba(hex_color: str) -> str:
    hex_color = hex_color.lstrip("#")
    r = int(hex_color[0:2], 16) / 255.0
    g = int(hex_color[2:4], 16) / 255.0
    b = int(hex_color[4:6], 16) / 255.0
    return f"{r:.3f} {g:.3f} {b:.3f} 1"


def originbot_sdf(name: str, x: float, y: float, yaw: float, color: str) -> str:
    """教学用 OriginBot：尺寸按 180×132 mm，速度控制，带 360 线激光雷达。"""
    rgba = _rgba(color)
    return f"""
    <model name="{name}">
      <pose>{x:.4f} {y:.4f} 0.0550 0 0 {yaw:.4f}</pose>
      <link name="base_link">
        <inertial>
          <mass>1.2</mass>
          <inertia>
            <ixx>0.004</ixx><iyy>0.005</iyy><izz>0.006</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry><box><size>0.180 0.132 0.090</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>0.180 0.132 0.090</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
        <visual name="lidar_visual">
          <pose>0 0 0.055 0 0 0</pose>
          <geometry><cylinder><radius>0.031</radius><length>0.020</length></cylinder></geometry>
          <material><ambient>0.12 0.12 0.12 1</ambient><diffuse>0.12 0.12 0.12 1</diffuse></material>
        </visual>
        <visual name="left_wheel">
          <pose>0.020 0.066 0.000 1.5708 0 0</pose>
          <geometry><cylinder><radius>0.0325</radius><length>0.025</length></cylinder></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
        <visual name="right_wheel">
          <pose>0.020 -0.066 0.000 1.5708 0 0</pose>
          <geometry><cylinder><radius>0.0325</radius><length>0.025</length></cylinder></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
        <sensor name="gpu_lidar" type="gpu_lidar">
          <pose>0 0 0.070 0 0 0</pose>
          <topic>/{name}/scan</topic>
          <update_rate>20</update_rate>
          <always_on>true</always_on>
          <visualize>true</visualize>
          <lidar>
            <scan>
              <horizontal>
                <samples>360</samples>
                <resolution>1</resolution>
                <min_angle>-3.1416</min_angle>
                <max_angle>3.1416</max_angle>
              </horizontal>
            </scan>
            <range>
              <min>0.08</min>
              <max>8.0</max>
              <resolution>0.01</resolution>
            </range>
          </lidar>
        </sensor>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/{name}/cmd_vel</topic>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>/{name}/odom</odom_topic>
        <odom_frame>{name}/odom</odom_frame>
        <robot_base_frame>{name}/base_link</robot_base_frame>
        <odom_publish_frequency>30</odom_publish_frequency>
      </plugin>
    </model>"""


def generate(map_path: Path, out_path: Path, robot_count: int = 3) -> None:
    port = load_map(map_path)
    world_name = map_path.stem
    cam_x = port.width / 2.0
    cam_y = -max(2.2, port.height * 0.45)
    cam_z = max(3.6, port.height * 0.85)
    pitch = math.atan2(cam_z, port.height * 0.55)
    parts = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.9">',
        f'  <world name="{world_name}">',
        '    <physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>',
        '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>',
        '    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>0.85 0.85 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.2 -0.9</direction></light>',
        f'    <gui fullscreen="0"><camera name="user_camera"><pose>{cam_x:.2f} {cam_y:.2f} {cam_z:.2f} 0 {pitch:.2f} 1.57</pose></camera></gui>',
        sdf_box("ground", port.width / 2, port.height / 2, -0.01, port.width + 0.2, port.height + 0.2, 0.02, "0.90 0.88 0.83 1"),
    ]
    for zone in port.zones:
        height = 0.012 if zone.kind == "water" else 0.004
        z = 0.006 if zone.kind == "water" else 0.002
        parts.append(
            sdf_box(
                f"zone_{zone.id}",
                zone.x + zone.w / 2,
                zone.y + zone.h / 2,
                z,
                zone.w,
                zone.h,
                height,
                ZONE_COLOR.get(zone.kind, "0.92 0.90 0.86 1"),
                collide=False,
            )
        )
    for road in port.roads:
        parts.append(
            sdf_box(
                f"road_{road.id}",
                road.x + road.w / 2,
                road.y + road.h / 2,
                0.004,
                road.w,
                road.h,
                0.003,
                "0.55 0.58 0.61 1",
                collide=False,
            )
        )
    for obs in port.obstacles:
        if obs.kind in ("box40", "box20"):
            try:
                denom = float(str(port.scale).split(":")[-1])
                h = 2.591 / max(denom, 1.0)
            except (TypeError, ValueError):
                h = BOX_H.get(obs.kind, 0.15)
        else:
            h = BOX_H.get(obs.kind, 0.15)
        color = OBS_COLOR.get(obs.kind, "0.5 0.5 0.5 1")
        if obs.kind == "box40":
            color = "0.72 0.33 0.25 1" if hash(obs.id) % 2 == 0 else "0.25 0.42 0.55 1"
        parts.append(
            sdf_box(
                obs.id,
                obs.x + obs.w / 2,
                obs.y + obs.h / 2,
                h / 2,
                obs.w,
                obs.h,
                h,
                color,
            )
        )
    for station in port.stations.values():
        sx, sy = port.xy(station.waypoint)
        parts.append(sdf_box(f"station_{station.id}", sx, sy, 0.008, 0.16, 0.16, 0.008, "0.86 0.72 0.28 1", collide=False))
    for spawn in port.spawns[:robot_count]:
        name = str(spawn["id"])
        wp = port.waypoints[spawn["waypoint"]]
        yaw = float(spawn.get("yaw", 0.0))
        parts.append(originbot_sdf(name, wp.x, wp.y, yaw, COLORS.get(name, "#3e6b4f")))
    parts += ["  </world>", "</sdf>", ""]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(parts), encoding="utf-8")
    print(f"wrote {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", type=int, default=3, choices=[1, 2, 3, 4])
    parser.add_argument("--robots", type=int, default=3)
    parser.add_argument("--out", default="")
    parser.add_argument("--all", action="store_true", help="生成一/二/三期全部世界")
    args = parser.parse_args()
    phases = (1, 2, 3) if args.all else (args.phase,)
    for phase in phases:
        stem = "meishan" if phase == 4 else f"phase{phase}"
        out = Path(args.out) if args.out and not args.all else Path(__file__).parent / "worlds" / f"{stem}.sdf"
        generate(default_map_path(phase), out, robot_count=args.robots)


if __name__ == "__main__":
    main()
