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

# ----------------- 系统资源实时监控与断连快照 (Resource & Crash Watchdog) -----------------
# 1. 持续记录全系统的 CPU 与内存占用情况（每 3 秒记录一次 top 20 进程）
# 作用：复盘飞行日志时，可以直观看到任意时刻程序的算力变化趋势
(
    while true; do
        echo -e "\n[$(date '+%Y-%m-%d %H:%M:%S')] -----------------------------------" >> "$LOG_DIR/system_resources.log"
        top -b -n 1 | head -n 20 >> "$LOG_DIR/system_resources.log"
        sleep 3
    done
) &

# 2. 实时监控相机掉线，在彻底断线的瞬间进行一次高精度的“案发现场资源定格快照”
# 作用：如果你看到这个日志里的瞬间进程算力飙高到了 100%，一眼就能定罪并精确找到是哪个程序。
(
    # 等待相机日志文件生成
    while [ ! -f "$LOG_DIR/realsense.log" ]; do sleep 0.5; done
    
    # 持续追踪最后一行
    tail -n0 -F "$LOG_DIR/realsense.log" | while read -r line; do
        # 捕捉 Librealsense 掉帧和断连的标志性报错
        if echo "$line" | grep -qE "No such device|VIDIOC_QBUF"; then
            echo -e "\n\n==================== [CRASH TRIGGERED] ====================" >> "$LOG_DIR/crash_report.log"
            echo "故障发生时间: $(date '+%Y-%m-%d %H:%M:%S.%3N')" >> "$LOG_DIR/crash_report.log"
            echo "触发日志行: $line" >> "$LOG_DIR/crash_report.log"
            
            echo -e "\n--- 相机掉线瞬间 (案发1秒内) 的全局 CPU 与内存满载快照 ---" >> "$LOG_DIR/crash_report.log"
            top -b -n 1 | head -n 25 >> "$LOG_DIR/crash_report.log"
            echo "===========================================================" >> "$LOG_DIR/crash_report.log"
            
            echo -e "\033[31m[严重警告] 捕捉到相机底层掉线！案发瞬时的 CPU 资源罪证已存至: $LOG_DIR/crash_report.log\033[0m"
            sleep 10 # 冷却 10 秒，避免同样的掉线日志瞬间刷屏并覆盖数据
        fi
    done
) &
# -----------------------------------------------------------------------------------------

sleep 5s
gnome-terminal -x bash -c "source $HOME/28com_uav/devel/setup.bash;roslaunch realsense2_camera rs_camera.launch 2>&1 | tee $LOG_DIR/realsense.log; exec bash" 
sleep 5s
# 等待 roscore 启动后设置参数
until rosparam set /log_dir "$LOG_DIR" 2>/dev/null; do
    echo "Waiting for roscore..."
    sleep 1
done
echo "log_dir parameter set to: $LOG_DIR"
gnome-terminal -x bash -c "roslaunch usb_cam usb_cam-test.launch 2>&1 | tee $LOG_DIR/usb_cam.log; exec bash" 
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
gnome-terminal --window  -e "bash -c 'export LOG_DIR=$LOG_DIR; source \$HOME/28com_uav/devel/setup.bash; roslaunch mission_pkg full_competition.launch enable_logging:=true 2>&1 | tee $LOG_DIR/mission_pkg.log; exec bash;'"
sleep 3s
gnome-terminal --window  -e 'bash -c "rostopic echo /mavros/local_position/pose; exec bash;"'
