#!/bin/bash
sudo -S chmod 777 /dev/ttyTHS0 <<< "nvidia" 2>/dev/null
# 自动检测飞控连接方式：USB 或 UART(/dev/ttyTHS0)
# 通过 PX4 飞控的 USB ID (26ac:0032) 识别
FC_PORT=$(sudo -S uhubctl <<< "nvidia" 2>/dev/null | grep -m1 "26ac:0032" | grep -o 'Port [0-9]*' | grep -o '[0-9]*')
if [ -n "$FC_PORT" ]; then
    echo "[飞控] USB 模式 — 检测到 PX4 在 Port $FC_PORT，正在重启该端口..."
    sudo -S uhubctl -a cycle -d 5 -p "$FC_PORT" <<< "nvidia" 2>/dev/null
else
    echo "[飞控] UART 模式 — 未检测到 USB 飞控，使用串口 /dev/ttyTHS0"
fi

# 创建带时间戳的日志目录并设置全局参数
export LOG_DIR="$HOME/28com_uav/logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR/detection_images"
echo "=========================================="
echo "  Log directory: $LOG_DIR"
echo "=========================================="

sleep 5s
gnome-terminal -x bash -c "source $HOME/28com_uav/devel/setup.bash;roslaunch realsense2_camera rs_camera.launch 2>&1 | tee $LOG_DIR/realsense.log; exec bash" 
sleep 5s
# 等待 roscore 启动后设置参数
rosparam set /log_dir "$LOG_DIR"
gnome-terminal -x bash -c "roslaunch usb_cam usb_cam.launch 2>&1 | tee $LOG_DIR/usb_cam.log; exec bash" 
sleep 3s
gnome-terminal -x bash -c "source \$HOME/28com_uav/devel/setup.bash; roslaunch livox_ros_driver2 msg_MID360.launch 2>&1 | tee $LOG_DIR/livox.log; exec bash"
sleep 3s
gnome-terminal  -x bash -c "roslaunch mavros px4.launch 2>&1 | tee $LOG_DIR/mavros.log; exec bash"
sleep 3s
gnome-terminal --tab  -e "bash -c 'source \$HOME/28com_uav/devel/setup.bash; roslaunch faster_lio mapping_mid360.launch rviz:=false 2>&1 | tee $LOG_DIR/faster_lio.log; exec bash;'"
sleep 3s
gnome-terminal --tab  -e "bash -c 'source \$HOME/28com_uav/devel/setup.bash; roslaunch ego_planner FS-J310_ego-planner.launch 2>&1 | tee $LOG_DIR/ego_planner.log; exec bash'"
sleep 8s
gnome-terminal --tab  -e "bash -c 'source \$HOME/28com_uav/devel/setup.bash; roslaunch object_det detection.launch 2>&1 | tee $LOG_DIR/detection.log; exec bash'"
sleep 3s
gnome-terminal --window  -e "bash -c 'export LOG_DIR=$LOG_DIR; source \$HOME/28com_uav/devel/setup.bash; roslaunch mission_pkg hit_balloon.launch enable_logging:=true 2>&1 | tee $LOG_DIR/mission_pkg.log; exec bash;'"
gnome-terminal --window  -e 'bash -c "rostopic echo /mavros/local_position/pose; exec bash;"'
