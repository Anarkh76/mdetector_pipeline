#!/bin/bash
# M-detector Pipeline — 一体化运行脚本
# 用法: bash run.sh <bag_dir>
# 环境变量: BAG_RATE=0.5 ENABLE_RVIZ=1 VERIFY_WALL_SECONDS=0 ROS_DOMAIN_ID=42
set -eo pipefail

BAG_DIR="${1:?用法: bash run.sh <bag_dir>}"
BAG_RATE="${BAG_RATE:-0.5}"
ENABLE_RVIZ="${ENABLE_RVIZ:-1}"
VERIFY_WALL_SECONDS="${VERIFY_WALL_SECONDS:-0}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_DIR="$SCRIPT_DIR/logs"
mkdir -p "$LOG_DIR"

PIPE_LOG="$LOG_DIR/pipeline_${TIMESTAMP}.log"
VERIFY_LOG="$LOG_DIR/verify_${TIMESTAMP}.log"

# ── 路径 ──
QOS_FILE="$SCRIPT_DIR/qos_override.yaml"
M_DETECTOR_EXE="$SCRIPT_DIR/install/m_detector/lib/m_detector/dynfilter"
M_DETECTOR_CONFIG="$SCRIPT_DIR/config/mdetector_fastlio_mid360.yaml"
ACCUM_CONFIG="$SCRIPT_DIR/config/static_map_accumulator.yaml"
RVIZ_CONFIG="$SCRIPT_DIR/rviz/mdetector_clean_static_compare.rviz"

# ── 预检 ──
for f in "$BAG_DIR" "$QOS_FILE" "$M_DETECTOR_CONFIG" "$ACCUM_CONFIG"; do
    [ -e "$f" ] || { echo "错误: 缺少 $f" >&2; exit 1; }
done
[ -x "$M_DETECTOR_EXE" ] || { echo "错误: 未编译，先运行 bash setup.sh" >&2; exit 1; }

# ── 清理函数 ──
PIDS_TO_CLEAN=()
cleanup() {
    echo "[CLEANUP] 停止所有进程..." | tee -a "$PIPE_LOG"
    for pgid in "${PIDS_TO_CLEAN[@]}"; do
        kill -INT -- -"$pgid" 2>/dev/null || true
    done
    sleep 3
    for pgid in "${PIDS_TO_CLEAN[@]}"; do
        kill -KILL -- -"$pgid" 2>/dev/null || true
    done
    echo "[CLEANUP] 完成" | tee -a "$PIPE_LOG"
}
trap cleanup EXIT INT TERM

export ROS_DOMAIN_ID
source /opt/ros/humble/setup.bash
source "$SCRIPT_DIR/install/setup.bash" 2>/dev/null || true

echo "============================================" | tee "$PIPE_LOG"
echo "M-detector Pipeline"                         | tee -a "$PIPE_LOG"
echo "Bag: $BAG_DIR  Rate: ${BAG_RATE}x"          | tee -a "$PIPE_LOG"
echo "RViz: $ENABLE_RVIZ  Domain: $ROS_DOMAIN_ID" | tee -a "$PIPE_LOG"
echo "============================================" | tee -a "$PIPE_LOG"

# ── [1] TF ──
echo "[1/6] 启动 TF (map_level → camera_init, Y轴+15°)..." | tee -a "$PIPE_LOG"
setsid ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 \
    --roll 0 --pitch 0.2617993877991494 --yaw 0 \
    --frame-id map_level --child-frame-id camera_init \
    > "$LOG_DIR/tf_${TIMESTAMP}.log" 2>&1 &
PIDS_TO_CLEAN+=($!)
sleep 2

# ── [2] FAST-LIO2 ──
echo "[2/6] 启动 FAST-LIO2..." | tee -a "$PIPE_LOG"
setsid ros2 launch fast_lio mapping.launch.py \
    config_path:="$SCRIPT_DIR/config" \
    config_file:="mid360.yaml" \
    use_sim_time:=true \
    rviz:=false \
    > "$LOG_DIR/fastlio_${TIMESTAMP}.log" 2>&1 &
PIDS_TO_CLEAN+=($!)
echo "  等待 /laser_mapping..."
for i in $(seq 1 30); do
    if ros2 node list 2>/dev/null | grep -q "/laser_mapping"; then break; fi
    sleep 1
done
echo "  /laser_mapping 就绪" | tee -a "$PIPE_LOG"

# ── [3] M-detector ──
echo "[3/6] 启动 M-detector..." | tee -a "$PIPE_LOG"
setsid "$M_DETECTOR_EXE" --ros-args --params-file "$M_DETECTOR_CONFIG" \
    > "$LOG_DIR/mdetector_${TIMESTAMP}.log" 2>&1 &
PIDS_TO_CLEAN+=($!)
echo "  等待 /dynfilter_odom..."
for i in $(seq 1 30); do
    if ros2 node list 2>/dev/null | grep -q "/dynfilter_odom"; then break; fi
    sleep 1
done
echo "  /dynfilter_odom 就绪" | tee -a "$PIPE_LOG"

# ── [4] 累积器 ──
echo "[4/6] 启动 static_map_accumulator..." | tee -a "$PIPE_LOG"
setsid ros2 run static_map_accumulator static_map_accumulator \
    --ros-args --params-file "$ACCUM_CONFIG" -p use_sim_time:=true \
    > "$LOG_DIR/accumulator_${TIMESTAMP}.log" 2>&1 &
PIDS_TO_CLEAN+=($!)

# ── [5] RViz (可选) ──
if [ "$ENABLE_RVIZ" = "1" ]; then
    echo "[5/6] 启动 RViz..." | tee -a "$PIPE_LOG"
    # 自动检测 X11 显示
    XVFB=$(ls /tmp/.X11-unix/X* 2>/dev/null | head -1 | sed 's|.*/X||')
    DISPLAY=":${XVFB:-0}"
    export DISPLAY
    export XAUTHORITY="${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
    setsid rviz2 -d "$RVIZ_CONFIG" \
        > "$LOG_DIR/rviz_${TIMESTAMP}.log" 2>&1 &
    PIDS_TO_CLEAN+=($!)
    echo "  DISPLAY=$DISPLAY" | tee -a "$PIPE_LOG"
else
    echo "[5/6] 跳过 RViz" | tee -a "$PIPE_LOG"
fi

# ── [6] rosbag ──
echo "[6/6] 播放 rosbag (${BAG_RATE}x)..." | tee -a "$PIPE_LOG"
if [ "$VERIFY_WALL_SECONDS" -gt 0 ]; then
    timeout "$VERIFY_WALL_SECONDS" ros2 bag play "$BAG_DIR" \
        --clock --disable-keyboard-controls --rate "$BAG_RATE" \
        --qos-profile-overrides-path "$QOS_FILE" \
        > "$LOG_DIR/bag_${TIMESTAMP}.log" 2>&1 || true
else
    ros2 bag play "$BAG_DIR" \
        --clock --disable-keyboard-controls --rate "$BAG_RATE" \
        --qos-profile-overrides-path "$QOS_FILE" \
        > "$LOG_DIR/bag_${TIMESTAMP}.log" 2>&1 || true
fi

echo "Bag 播放完成" | tee -a "$PIPE_LOG"
sleep 5

# ── 统计 ──
echo "" | tee -a "$VERIFY_LOG"
echo "=== 运行统计 ($TIMESTAMP) ===" | tee -a "$VERIFY_LOG"
echo "M-detector 帧: $(grep -c 'Found Dynamic Objects' "$LOG_DIR/mdetector_${TIMESTAMP}.log" 2>/dev/null || echo 0)" | tee -a "$VERIFY_LOG"
echo "累积器帧: $(grep -c 'unique_observations' "$LOG_DIR/accumulator_${TIMESTAMP}.log" 2>/dev/null || echo 0)" | tee -a "$VERIFY_LOG"
echo "地图发布: $(grep -c 'Map publish' "$LOG_DIR/accumulator_${TIMESTAMP}.log" 2>/dev/null || echo 0)" | tee -a "$VERIFY_LOG"
echo "错误: $(grep -c 'ERROR\|Traceback' "$LOG_DIR/accumulator_${TIMESTAMP}.log" 2>/dev/null || echo 0)" | tee -a "$VERIFY_LOG"
echo "" | tee -a "$VERIFY_LOG"
echo "日志: $LOG_DIR" | tee -a "$VERIFY_LOG"
