#!/bin/bash
# =====================================================
# test_detection.sh - 仅启动检测模块，用于测试识别效果
# =====================================================
echo nvidia | sudo -S chmod 777 /dev/ttyTHS0

echo "=========================================="
echo "  检测模块测试（仅启动相机 + 目标检测）"
echo "=========================================="

# 1. 启动 D435i 相机
mkdir -p ~/28com_uav/logs
gnome-terminal -x bash -c "source $HOME/28com_uav/devel/setup.bash; roslaunch realsense2_camera rs_camera.launch 2>&1 | tee ~/28com_uav/logs/realsense_test.log; exec bash"
sleep 5s

# 2. 启动目标检测
gnome-terminal -x bash -c "source $HOME/28com_uav/devel/setup.bash; roslaunch object_det detection.launch; exec bash"
echo ""
echo "=========================================="
echo "  检测模块已启动"
echo "  查看 Object Detection 窗口确认识别效果"
echo "=========================================="
