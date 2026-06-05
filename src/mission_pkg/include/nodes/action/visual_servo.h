/******************************************************************************
 * @file       visual_servo.h
 * @brief      Visual Servo - 四阶段控制（绝对yaw角控制版）
 ******************************************************************************/
#ifndef VISUAL_SERVO_H
#define VISUAL_SERVO_H

#include "base/drone_action_node.h"
#include <ros/time.h>

class VisualServo : public DroneActionNode {
public:
    VisualServo(const std::string& name, const NodeConfig& config);
    static PortsList providedPorts();
    virtual NodeStatus onStart() override;
    virtual NodeStatus onRunning() override;

private:
    // 四阶段状态机
    enum ServoState {
        INITIAL_ALIGN,  // 初始对齐：旋转yaw
        APPROACHING,    // 靠近：固定yaw，用vy控制
        FINAL_ALIGN,    // 再次对齐：旋转yaw
        SPRINTING       // 冲刺：固定yaw
    };
    
    // 状态
    ServoState current_state_;
    PixelTarget last_target_;
    ros::Time last_valid_detection_time_;
    bool has_ever_received_data_;
    double max_area_ratio_;
    ros::Time sprint_start_time_;
    int align_stable_frames_;
    double locked_yaw_;  // 锁定的yaw角
    double locked_x_, locked_y_;  // 锁定的X,Y位置（FINAL_ALIGN用）
    ros::Time last_stable_detection_time_;  // 上次计入stable的检测时间戳
    bool initial_align_entered_;  // 是否已进入过INITIAL_ALIGN（用于锁定位置）
    
    // 相机参数
    double img_cx_, img_cy_;
    int img_w_, img_h_;
    
    // 控制参数
    double k_p_yaw_;    // yaw角比例系数
    double kd_yaw_;     // yaw角微分系数
    double k_p_vy_;     // 横向速度比例系数
    double k_p_vz_;     // 垂直速度比例系数
    double kd_vy_;      // 横向速度微分系数
    double kd_vz_;      // 垂直速度微分系数
    double max_vy_, max_vz_;
    double approach_velocity_;
    double data_timeout_;
    double approach_area_threshold_;
    double center_tolerance_;       // 对齐判定区域比例
    double final_align_min_time_;   // 最终对齐最小持续时间
    double sprint_distance_;        // 冲刺距离
    double sprint_duration_;        // 冲刺插值时间
    double sprint_timeout_;         // 冲刺超时
    
    // 时间记录
    ros::Time final_align_start_time_;  // 进入FINAL_ALIGN的时间
    
    // 冲刺目标点（进入冲刺时计算）
    double sprint_target_x_, sprint_target_y_, sprint_target_z_;
    double sprint_start_x_, sprint_start_y_, sprint_start_z_;  // 冲刺起始点
    
    // 微分计算用
    double prev_err_x_, prev_err_y_;
    ros::Time prev_time_;
    
    // 常量
    static constexpr int ALIGN_STABLE_FRAMES_REQUIRED = 5;

    // 辅助函数
    void updateTargetData();
    bool isTargetLost();
    bool isCentered() const;
    double getCurrentYaw() const;
    double normalizeYaw(double yaw) const;
    bool shouldEnterFinalAlign(double current_ratio);  // 判断是否应该进入最终对齐（仅判断，打印日志，不切换状态）
};

#endif
