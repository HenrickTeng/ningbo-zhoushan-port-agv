# 宁波舟山港 OriginBot 多车协同教学 Demo

这是给课上用的仿真：三台地瓜 OriginBot 在 10 月 23 日的微缩港口地图上跑运输任务。车先不重画，到装卸点后原地等待，假装装卸。

默认打开三期大图的三维窗口。同一份 YAML 地图也能生成 Gazebo Harmonic 世界，后面加传感器、物理和 ROS 2 接口时不用重画场地。

港方施工图没有公开下载。窗口里的「梅山大场景」用的是 OpenStreetMap 上宁波舟山港梅东集装箱码头的公开轮廓和内部道路，真实大约 1965 m × 845 m，按 1:50 缩到约 40.7 × 19.6 m。这是其中一个正式港区，不是教室沙盘。

## 立刻运行

```bash
cd "/media/henrick/Windows/宁波港口agv项目/多车协同demo"
./run_3d.sh
./run_3d.sh --phase 4
```

窗口里可以：

- 左键拖动旋转，滚轮缩放
- 切换一期 / 二期 / 三期地图
- 切换 L0 顺序分配 / L1 最近优先 / L2 拥堵感知
- 看路口令牌、跟车等待、到站“假装装卸”
- 看选中车辆的激光雷达线

如果只想看原来的二维俯视图：

```bash
./run_3d.sh --2d
```

无窗口自检：

```bash
python3 tests/test_sim.py
python3 run_demo.py --headless --phase 1 --save output/phase1_headless.txt
```

## Gazebo 三维港口

Gazebo Harmonic 装在 Linux 主目录 `/home/henrick/.local/gz-harmonic`，不需要 sudo。项目盘是 NTFS，conda 环境放上去会坏，所以仿真软件留在 Linux 盘，地图和代码都在本目录。

```bash
./run_gazebo.sh 3
```

它会按当前 YAML 生成 `gazebo/worlds/phase3.sdf`，放入三台带激光雷达的 OriginBot，再用原来的派单和路口逻辑给 `/agv1/cmd_vel` 发速度。雷达话题是 `/agv1/scan`、`/agv2/scan`、`/agv3/scan`，里程计是 `/agv1/odom`。

只生成世界、不启动：

```bash
python3 gazebo/generate_world.py --all
```

## 和 OriginBot 课怎么接

另开一个终端：

```bash
source /opt/ros/jazzy/setup.bash
cd "/media/henrick/Windows/宁波港口agv项目/多车协同demo"
/usr/bin/python3 port_agv/ros2_bridge.py
```

注意：ROS 2 Jazzy 要用系统的 `/usr/bin/python3`（3.12）。如果直接敲 `python3`，可能会进到 conda 的 3.13，那样 `rclpy` 会导入失败。

再开一个终端：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic echo /agv1/scan --once
ros2 topic echo /agv2/odom --once
```

话题按多车命名空间分开，这和以后上真车 / Gazebo 的做法一致。官方 OriginBot 仿真默认只有一台车，所以这里先把 `/scan`、`/odom` 拆成 `/agv1/...`。

## 扩地图

只改 `maps/phase1.yaml` 这类文件：

1. 改 `size_m`
2. 加道路、箱子、站点
3. 加路网点 `waypoints` 和边 `edges`
4. 路口写进 `intersections`，调度会自动上锁

`phase2.yaml`、`phase3.yaml` 就是按 10 月 23 日二期、三期场地图扩出来的例子。`maps/meishan.yaml` 由 `python3 maps/generate_meishan.py` 根据 OSM 数据生成。改完 YAML 后重新运行 `python3 gazebo/generate_world.py --phase 3`，Gazebo 场地会跟着更新。

## 这版刻意没做的事

- 不重画 OriginBot，也不做托盘和横置 20ft 的动力学
- 装卸只是到站等待几秒
- 官方 OriginBot 的完整 URDF 以后可以直接替换现在的教学车模

车的尺寸按官方 OriginBot：约 180 × 132 mm。场地比例仍是 1:16。
