#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
read_d435i_intrinsics.py - 读取 D435i 相机内参并生成配置文件

功能:
1. 启动 ROS 节点
2. 订阅 /camera/color/camera_info 获取 RGB 内参
3. 订阅 /camera/depth/camera_info 获取深度图内参
4. 生成 YAML 配置文件到 ~/28com_uav/config/d435i_camera.yaml
"""

import rospy
from sensor_msgs.msg import CameraInfo
import yaml
import os
import sys
import signal

class D435iIntrinsicsReader:
    def __init__(self):
        self.rgb_intrinsics = None
        self.depth_intrinsics = None
        self.config_path = os.path.expanduser("~/28com_uav/config/d435i_camera.yaml")
        
        # 超时设置
        self.timeout = 10.0  # 秒
        self.start_time = None
        
    def rgb_callback(self, msg):
        """处理 RGB camera_info"""
        if self.rgb_intrinsics is None:
            # K 矩阵: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
            K = msg.K
            self.rgb_intrinsics = {
                'fx': K[0],
                'fy': K[4],
                'cx': K[2],
                'cy': K[5]
            }
            rospy.loginfo(f"RGB 内参读取成功: fx={K[0]:.4f}, fy={K[4]:.4f}, cx={K[2]:.4f}, cy={K[5]:.4f}")
    
    def depth_callback(self, msg):
        """处理 Depth camera_info"""
        if self.depth_intrinsics is None:
            K = msg.K
            self.depth_intrinsics = {
                'fx': K[0],
                'fy': K[4],
                'cx': K[2],
                'cy': K[5]
            }
            rospy.loginfo(f"Depth 内参读取成功: fx={K[0]:.4f}, fy={K[4]:.4f}, cx={K[2]:.4f}, cy={K[5]:.4f}")
    
    def save_config(self):
        """保存配置到 YAML 文件 (保留现有外参)"""
        
        # 读取现有配置 (保留 extrinsics)
        existing_extrinsics = None
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, 'r') as f:
                    existing_config = yaml.safe_load(f)
                    if existing_config and 'extrinsics' in existing_config:
                        existing_extrinsics = existing_config['extrinsics']
                        rospy.loginfo("保留现有外参配置")
            except Exception as e:
                rospy.logwarn(f"读取现有配置失败: {e}")
        
        # 默认外参值
        default_R = [0, 0, 1, -1, 0, 0, 0, -1, 0]
        default_T = [0.1, 0.04, 0]
        
        # 使用现有值或默认值  
        ext_R = existing_extrinsics.get('cam2body_R', default_R) if existing_extrinsics else default_R
        ext_T = existing_extrinsics.get('cam2body_T', default_T) if existing_extrinsics else default_T
        
        # 构建 YAML 内容
        yaml_content = f"""# D435i 相机配置文件
# 由 configure.sh 自动生成/更新

# RGB 相机内参 - 用于 mission_pkg 目标定位
rgb:
  fx: {self.rgb_intrinsics['fx']}
  fy: {self.rgb_intrinsics['fy']}
  cx: {self.rgb_intrinsics['cx']}
  cy: {self.rgb_intrinsics['cy']}

# 深度相机内参 - 用于 ego-planner 避障
depth:
  fx: {self.depth_intrinsics['fx']}
  fy: {self.depth_intrinsics['fy']}
  cx: {self.depth_intrinsics['cx']}
  cy: {self.depth_intrinsics['cy']}

# 相机外参 - 相机相对于机身的变换
extrinsics:
  cam2body_R: {ext_R}
  cam2body_T: {ext_T}
"""
        
        with open(self.config_path, 'w') as f:
            f.write(yaml_content)
        
        rospy.loginfo(f"配置已保存到: {self.config_path}")
    
    def run(self):
        """主运行函数"""
        rospy.init_node('d435i_intrinsics_reader', anonymous=True)
        
        # 订阅 camera_info 话题
        rospy.Subscriber('/camera/color/camera_info', CameraInfo, self.rgb_callback)
        rospy.Subscriber('/camera/depth/camera_info', CameraInfo, self.depth_callback)
        
        rospy.loginfo("等待 D435i camera_info 消息...")
        rospy.loginfo("请确保 realsense 驱动已启动 (roslaunch realsense2_camera rs_camera.launch)")
        
        self.start_time = rospy.Time.now()
        rate = rospy.Rate(10)
        
        while not rospy.is_shutdown():
            # 检查是否已获取所有内参
            if self.rgb_intrinsics is not None and self.depth_intrinsics is not None:
                self.save_config()
                rospy.loginfo("D435i 内参读取完成!")
                return True
            
            # 检查超时
            elapsed = (rospy.Time.now() - self.start_time).to_sec()
            if elapsed > self.timeout:
                rospy.logerr(f"超时 ({self.timeout}s): 未能获取 camera_info")
                rospy.logerr("请检查:")
                rospy.logerr("  1. D435i 相机是否已连接")
                rospy.logerr("  2. realsense 驱动是否已启动")
                return False
            
            rate.sleep()
        
        return False


def main():
    try:
        reader = D435iIntrinsicsReader()
        success = reader.run()
        sys.exit(0 if success else 1)
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        print(f"错误: {e}")
        sys.exit(1)


if __name__ == '__main__':
    main()
