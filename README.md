# 宁波舟山港 AGV 教学项目

这是宁波舟山港微缩港口 AGV 课的项目仓库。当前能跑的是 OriginBot 在一/二/三期教室沙盘，以及梅东码头 OSM 大场景上的多车协同仿真。后面要做成类似 Go2 控制台那样的浏览器教育平台：老师在网页里选地图、派单策略和车队，学生看路径、路口和雷达。

## 现在先看这里

教学 demo 在 [`多车协同demo/`](多车协同demo/)。

```bash
cd 多车协同demo
./run_3d.sh
./run_3d.sh --phase 4
```

Gazebo 三维港口：

```bash
cd 多车协同demo
./run_gazebo.sh 3
```

Gazebo Harmonic 目前装在 Linux 主目录 `/home/henrick/.local/gz-harmonic`。项目盘如果是 NTFS，不要把 conda 环境放上去。

## 目录

| 路径 | 内容 |
|---|---|
| `多车协同demo/` | 多车调度、YAML 地图、三维窗口、Gazebo 世界、ROS 2 话题 |
| `*.SLDPRT` `*.SLDASM` `*.DWG` `*.DXF` | 本项目箱体、托盘和旧车模 |
| `ToDo_先有车_20261102.md` | 先把车做出来的备忘 |

OriginBot / 地瓜的官方资料请从原仓库和文档站获取，本仓库不再镜像这些内容：

- OriginBot 官网：https://www.originbot.org/
- 机器人端功能包：https://github.com/guyuehome/originbot
- 电脑端功能包：https://github.com/guyuehome/originbot_desktop
- 控制器源码：https://github.com/guyuehome/originbot_controller
- RDK 文档：https://developer.d-robotics.cc/rdk_doc
- TROS 文档：https://developer.d-robotics.cc/tros_doc

## 课上口径

- 场地按 2026-10-23 方案：一期 3.6×2.7 m，二期 5.4×4.2 m，三期 6.0×4.8 m
- 大场景用 OpenStreetMap 梅东码头公开轮廓，真实约 1965×845 m，仿真按 1:50 缩到约 40.7×19.6 m；箱位按 20 尺箱摆
- 车先不重画，到站后原地等待，假装装卸
- 派单现在有 L0 顺序分配、L1 最近优先、L2 拥堵感知；方案里还有 L3–L6
- 激光雷达必须开

Windows 这边接着做时，先读 `多车协同demo/README.md` 和 `多车协同demo/教学说明.md`。
