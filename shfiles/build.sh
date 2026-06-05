#!/bin/bash
set -e
echo "=========================================="
echo "  28com_uav 编译脚本"
echo "=========================================="
cd ~/28com_uav
# 确保 livox_ros_driver2 使用 ROS1 的 package.xml
LIVOX_DIR=src/livox_ros_driver2
if [ ! -f "$LIVOX_DIR/package.xml" ]; then
    cp -f "$LIVOX_DIR/package_ROS1.xml" "$LIVOX_DIR/package.xml"
fi
# 增量编译整个工作区
catkin_make -DROS_EDITION=ROS1 -j4