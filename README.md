# M-detector Pipeline — 动态点云过滤 + 静态地图累积

基于 FAST-LIO2 + M-detector + 体素累积器，从 LiDAR 点云中实时分离动态物体（行人/车辆）并生成干净的静态地图。

## 系统要求

| 依赖 | 版本 |
|------|------|
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| PCL | >= 1.12 |
| OpenCV | >= 4.5 |
| TBB | >= 2020 |
| Python | >= 3.10 |
| NumPy | >= 1.22 |

## 快速开始

```bash
# 1. 克隆（含子模块）
git clone --recursive <this-repo-url>
cd mdetector_pipeline

# 2. 安装依赖 + 编译
bash setup.sh

# 3. 放入 bag 数据到 bag/ 目录

# 4. 运行（0.5x 播放，带 RViz）
bash run.sh bag/your_bag
```

## 目录结构

```
mdetector_pipeline/
├── README.md
├── setup.sh                    # 安装系统依赖 + colcon build
├── run.sh                      # 一键启动 pipeline
├── qos_override.yaml           # rosbag QoS 兼容
├── .gitmodules                 # 子模块定义
├── config/
│   ├── mid360.yaml             # FAST-LIO2 参数（LiDAR/IMU/外参）
│   ├── mdetector_fastlio_mid360.yaml  # M-detector 算法参数
│   └── static_map_accumulator.yaml    # 累积器参数
├── rviz/
│   └── mdetector_clean_static_compare.rviz
├── src/
│   ├── fast_lio/               # → Ericsii/FAST_LIO_ROS2 (submodule)
│   ├── m_detector/             # → BreCaspian/M-Detector-ROS2 (submodule)
│   └── static_map_accumulator/ # 体素累积器（本仓库自有）
└── bag/                        # 放入 .db3 bag 文件
```

## 数据流

```
rosbag (.db3)
  → FAST-LIO2 (/laser_mapping)
      → /cloud_registered        配准后点云
      → /Odometry                里程计位姿
  → M-detector (/dynfilter_odom)
      → /m_detector/point_out    逐点动态标记
      → /m_detector/frame_out    聚类后动态物体
      → /m_detector/std_points   静态点云（逐帧）
  → static_map_accumulator
      → /m_detector/clean_static_map  跨帧累积的干净静态地图
```

## 运行选项

```bash
# 完整运行（0.5x, 带 RViz）
BAG_RATE=0.5 ENABLE_RVIZ=1 bash run.sh bag/722_E1

# 60秒短测验证
VERIFY_WALL_SECONDS=60 BAG_RATE=0.5 ENABLE_RVIZ=1 bash run.sh bag/722_E1

# 无 RViz 自动验收
BAG_RATE=0.5 ENABLE_RVIZ=0 bash run.sh bag/722_E1

# 2x 倍速
BAG_RATE=2.0 ENABLE_RVIZ=1 bash run.sh bag/722_E1
```

环境变量：

| 变量 | 默认值 | 说明 |
|------|--------|------|
| BAG_RATE | 0.5 | bag 播放倍速 |
| ENABLE_RVIZ | 1 | 是否启动 RViz |
| VERIFY_WALL_SECONDS | 0 | 现实秒数限制（0=完整播放） |
| ROS_DOMAIN_ID | 42 | ROS 域隔离 |

## 修改源码后重新编译

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## 许可证

- FAST-LIO2: GPL-2.0 (Ericsii/FAST_LIO_ROS2)
- M-detector: GPL-2.0 (BreCaspian/M-Detector-ROS2)
- static_map_accumulator: MIT

## 上游参考

- FAST-LIO2: https://github.com/hku-mars/FAST-LIO
- M-detector: https://github.com/hku-mars/M-detector
- FAST-LIO2 ROS2 移植: https://github.com/Ericsii/FAST_LIO_ROS2
- M-detector ROS2 移植: https://github.com/BreCaspian/M-Detector-ROS2
