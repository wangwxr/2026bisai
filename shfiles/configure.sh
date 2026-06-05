#!/bin/bash
# =====================================================
# configure.sh - 配置 Livox MID360 雷达 + D435i 相机
# =====================================================

echo "=========================================="
echo "  28com_uav 系统配置脚本"
echo "=========================================="

# ========== 清理 ROS 进程 ==========
echo ""
echo ">>> 清理现有 ROS 进程..."
pkill -9 roscore 2>/dev/null
pkill -9 rosmaster 2>/dev/null
pkill -9 roslaunch 2>/dev/null
pkill -9 rosout 2>/dev/null
sleep 1
echo "    ROS 进程已清理"

# ========== 雷达配置 ==========
echo ""
echo ">>> [1/2] 检测 Livox MID360 雷达网络..."

LIDAR_TIMEOUT=10  # 雷达检测超时时间(秒)

# 检测本机是否配置了雷达网卡 IP (192.168.1.50)
if ip addr | grep -q "192.168.1.50"; then
    echo " 目标ip：192.168.1.50能ping通，尝试配置雷达驱动参数 (${LIDAR_TIMEOUT}秒超时)..."
    cd ~/28com_uav/src/livox_ros_driver2/config
    
    if timeout ${LIDAR_TIMEOUT} python3 cfg.py; then
        echo ""
        echo ">>> 雷达配置完成!"
    else
        echo ""
        echo "    [警告] 雷达未响应 (${LIDAR_TIMEOUT}秒超时)，跳过雷达配置"
    fi
else
    echo "    [警告] 未检测到雷达网卡 (需配置网卡 IP 为 192.168.1.50)"
    echo "    跳过雷达配置，继续 D435i 配置..."
fi

# ========== D435i 相机配置 ==========
echo ""
echo ">>> [2/2] 读取 D435i 相机内参..."

CAMERA_TIMEOUT=15  # 相机读取超时时间(秒)
# 启动 realsense 驱动 (在新终端窗口)
echo "    启动 D435i 驱动 (新窗口)..."
mkdir -p ~/28com_uav/logs
gnome-terminal --title="D435i Driver" -- bash -c "source ~/28com_uav/devel/setup.bash && roslaunch realsense2_camera rs_camera.launch 2>&1 | tee ~/28com_uav/logs/realsense_configure.log; exec bash" &
sleep 4

# 读取内参
echo "    读取相机内参 (${CAMERA_TIMEOUT}秒超时)..."
source ~/28com_uav/devel/setup.bash
if timeout ${CAMERA_TIMEOUT} python3 ~/28com_uav/shfiles/read_d435i_intrinsics.py; then
    echo ">>> D435i 配置完成!"
else
    echo "    [警告] D435i 内参读取失败或超时"
fi

echo ""
echo "    提示: D435i 驱动窗口可手动关闭"
if [ -n "$ROSCORE_PID" ]; then
    kill $ROSCORE_PID 2>/dev/null || true
fi

# ========== 同步 ego-planner 配置 ==========
echo ""
echo ">>> [3/3] 同步 ego-planner 深度参数..."

CONFIG_FILE=~/28com_uav/config/d435i_camera.yaml
LAUNCH_FILE=~/28com_uav/src/ego-planner/src/planner/plan_manage/launch/FS-J310/FS-J310_ego-planner.launch

if [ -f "$CONFIG_FILE" ]; then
    # 使用 python 从 YAML 读取参数并用 sed 替换 launch 文件
    python3 << 'EOF'
import yaml
import re
import os

config_file = os.path.expanduser("~/28com_uav/config/d435i_camera.yaml")
launch_file = os.path.expanduser("~/28com_uav/src/ego-planner/src/planner/plan_manage/launch/FS-J310/FS-J310_ego-planner.launch")

with open(config_file, 'r') as f:
    config = yaml.safe_load(f)

depth = config.get('depth', {})
extrinsics = config.get('extrinsics', {})

# 读取 launch 文件
with open(launch_file, 'r') as f:
    content = f.read()

# 替换深度内参
content = re.sub(r'(<arg name="cx" value=")[^"]*(")', rf'\g<1>{depth.get("cx", 319.65)}\2', content)
content = re.sub(r'(<arg name="cy" value=")[^"]*(")', rf'\g<1>{depth.get("cy", 242.78)}\2', content)
content = re.sub(r'(<arg name="fx" value=")[^"]*(")', rf'\g<1>{depth.get("fx", 391.24)}\2', content)
content = re.sub(r'(<arg name="fy" value=")[^"]*(")', rf'\g<1>{depth.get("fy", 391.24)}\2', content)

# 替换外参
cam2body_R = extrinsics.get('cam2body_R', [0, 0, 1, -1, 0, 0, 0, -1, 0])
cam2body_T = extrinsics.get('cam2body_T', [0.1, 0.04, 0])
content = re.sub(r'(<arg name="cam2body_R" value=")[^"]*(")', rf'\g<1>{cam2body_R}\2', content)
content = re.sub(r'(<arg name="cam2body_T" value=")[^"]*(")', rf'\g<1>{cam2body_T}\2', content)

# 写回文件
with open(launch_file, 'w') as f:
    f.write(content)

print("    ego-planner 参数已同步:")
print(f"      depth: fx={depth.get('fx')}, fy={depth.get('fy')}, cx={depth.get('cx')}, cy={depth.get('cy')}")
print(f"      extrinsics: T={cam2body_T}")
EOF
    echo ">>> ego-planner 同步完成!"
else
    echo "    [警告] 配置文件不存在，跳过 ego-planner 同步"
fi

echo ""
echo "=========================================="
echo "  配置完成!"
echo "  - 雷达: cfg.py (如已连接)"
echo "  - D435i: ~/28com_uav/config/d435i_camera.yaml"
echo "  - ego-planner: launch 参数已同步"
echo "=========================================="
