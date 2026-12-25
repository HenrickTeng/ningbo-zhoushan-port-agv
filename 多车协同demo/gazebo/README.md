# Gazebo 港口场地

同一份 YAML 地图会生成 Gazebo Harmonic 世界，并放入三台 OriginBot。

```bash
python3 gazebo/generate_world.py --all
./run_gazebo.sh 3
```

每台车单独命名空间：

- 速度：`/agv1/cmd_vel`
- 里程计：`/agv1/odom`
- 激光雷达：`/agv1/scan`

车模先用教学尺寸 180 × 132 mm，带 360 线雷达。课上先用速度控制，避免小轮子卡在路面接缝上。以后可以直接换成官方 `originbot_gazebo_harmonic` 的 URDF，地图和话题不用改。

扩图只改上一级的 `maps/phase3.yaml`，再重新生成 SDF。
