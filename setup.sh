#!/bin/bash
# M-detector Pipeline — 依赖安装 + 编译
# 用法: bash setup.sh
set -eo pipefail

echo "============================================"
echo "M-detector Pipeline — 环境安装"
echo "============================================"

# ── 1. 系统依赖 ──
echo "[1/4] 安装系统依赖..."
sudo apt-get update -qq
sudo apt-get install -y -qq \
    libpcl-dev \
    libopencv-dev \
    libtbb-dev \
    python3-numpy \
    python3-pip \
    ros-humble-sensor-msgs-py \
    ros-humble-tf2-ros \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions \
    ros-humble-rviz2

# ── 2. 确认子模块 ──
echo "[2/4] 确认子模块..."
if [ ! -f src/fast_lio/CMakeLists.txt ]; then
    echo "子模块未初始化，正在 clone..."
    git submodule update --init --recursive
else
    echo "子模块已存在"
fi

if [ ! -f src/m_detector/CMakeLists.txt ]; then
    echo "M-detector 子模块未初始化..."
    git submodule update --init --recursive
fi

# ── 3. ROS 环境 ──
echo "[3/4] 加载 ROS 2 Humble..."
source /opt/ros/humble/setup.bash

# ── 4. 编译 ──
echo "[4/4] colcon build (首次编译约 5-10 分钟)..."
colcon build --symlink-install

echo ""
echo "============================================"
echo "安装完成！"
echo ""
echo "运行:  BAG_RATE=0.5 ENABLE_RVIZ=1 bash run.sh bag/xxx"
echo "============================================"
