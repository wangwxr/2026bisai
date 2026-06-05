/******************************************************************************
 * @file       visual_servo.cpp
 * @brief      Visual Servo 行为树节点 - 四阶段控制（绝对yaw角控制版）
 *
 * @details    四阶段：初始对齐(位置控制) -> 靠近(速度控制) -> 再次对齐(位置控制) -> 冲刺(位置控制)
 *
 * @author     郭定<1604289397@qq.com>
 * @date       2026-01-27
 ******************************************************************************/
#include "nodes/action/visual_servo.h"


VisualServo::VisualServo(const std::string& name, const NodeConfig& config)
    : DroneActionNode(name, config), 
      current_state_(INITIAL_ALIGN),
      has_ever_received_data_(false),
      max_area_ratio_(0.0) {
    auto nh = mct->getROSHandle();
    nh->param<double>("cx", img_cx_, 320.0);
    nh->param<double>("cy", img_cy_, 240.0);
    nh->param<int>("img_w", img_w_, 640);
    nh->param<int>("img_h", img_h_, 480);
}

PortsList VisualServo::providedPorts() {
    return { InputPort<PixelTarget>("pixel_target", "像素目标"),
             
             // 控制参数
             InputPort<double>("k_p_yaw", 0.0008, "yaw角比例系数(rad/像素)"),
             InputPort<double>("kd_yaw", 0.001, "yaw角微分系数(rad/(pix/s))"),
             InputPort<double>("k_p_vy", 0.0020, "横向速度比例系数"),
             InputPort<double>("k_p_vz", 0.0020, "垂直速度比例系数"),
             InputPort<double>("kd_y", 0.0016, "横向速度微分系数"),
             InputPort<double>("kd_z", 0.0005, "垂直速度微分系数"),
             InputPort<double>("max_vy", 0.2, "最大横向速度"),
             InputPort<double>("max_vz", 0.3, "最大垂直速度"),
             InputPort<double>("approach_velocity", 0.2, "靠近阶段前进速度"),
             InputPort<double>("data_timeout", 1.0, "数据超时"),
             InputPort<double>("approach_area_threshold", 0.33, "靠近阶段结束面积阈值"),
             InputPort<double>("center_tolerance", 0.1, "对齐判定区域比例(0.1=目标宽高的1/10)"),
             InputPort<double>("final_align_min_time", 3.0, "最终对齐最小持续时间(秒)"),
             InputPort<double>("sprint_distance", 0.5, "冲刺距离(米)"),
             InputPort<double>("sprint_duration", 1.0, "冲刺插值时间(秒)"),
             InputPort<double>("sprint_timeout", 3.0, "冲刺超时(秒)") };
}

NodeStatus VisualServo::onStart() {
    // 加载参数
    k_p_yaw_ = getInput<double>("k_p_yaw").value();
    kd_yaw_ = getInput<double>("kd_yaw").value();
    k_p_vy_ = getInput<double>("k_p_vy").value();
    k_p_vz_ = getInput<double>("k_p_vz").value();
    kd_vy_ = getInput<double>("kd_y").value();
    kd_vz_ = getInput<double>("kd_z").value();
    max_vy_ = getInput<double>("max_vy").value();
    max_vz_ = getInput<double>("max_vz").value();
    approach_velocity_ = getInput<double>("approach_velocity").value();
    data_timeout_ = getInput<double>("data_timeout").value();
    approach_area_threshold_ = getInput<double>("approach_area_threshold").value();
    center_tolerance_ = getInput<double>("center_tolerance").value();
    final_align_min_time_ = getInput<double>("final_align_min_time").value();
    sprint_distance_ = getInput<double>("sprint_distance").value();
    sprint_duration_ = getInput<double>("sprint_duration").value();
    sprint_timeout_ = getInput<double>("sprint_timeout").value();
    
    // 初始化状态机
    current_state_ = INITIAL_ALIGN;
    has_ever_received_data_ = false;
    max_area_ratio_ = 0.0;
    align_stable_frames_ = 0;
    locked_yaw_ = 0.0;
    last_stable_detection_time_ = ros::Time(0);
    initial_align_entered_ = false;
    
    // 初始化微分状态
    prev_err_x_ = 0.0;
    prev_err_y_ = 0.0;
    prev_time_ = ros::Time::now();
    
    updateTargetData();
    
    ROS_INFO("[%s]: 4-Stage Visual Servo Started (PD Control, kd_y=%.4f, kd_z=%.4f)", 
             name().c_str(), kd_vy_, kd_vz_);
    
    return NodeStatus::RUNNING;
}

NodeStatus VisualServo::onRunning() {
    updateTargetData();
    
    // 目标丢失处理（冲刺阶段不检查）
    if (current_state_ != SPRINTING && isTargetLost()) {
        if (max_area_ratio_ > approach_area_threshold_) {
            sendHoverCommand();
            ROS_INFO("[%s]: Target lost after approach. SUCCESS.", name().c_str());
            return NodeStatus::SUCCESS;
        }
        ROS_WARN_THROTTLE(1.0, "[%s]: Target lost. Hovering...", name().c_str());
        sendHoverCommand();
        return NodeStatus::RUNNING;
    }
    
    // 计算基本量
    double img_area = static_cast<double>(img_w_) * img_h_;
    double current_ratio = last_target_.area() / img_area;
    double err_x = last_target_.center_x - img_cx_;
    double err_y = last_target_.center_y - img_cy_;
    
    // 获取当前yaw角
    double current_yaw = getCurrentYaw();
    
    // 四阶段状态机
    switch (current_state_) {
        case INITIAL_ALIGN: {
            // 阶段1：初始对齐 - 位置控制（锁定X/Y，调整Z和Yaw）
            
            // 首次进入时锁定X、Y位置（只在第一次进入时锁定）
            if (!initial_align_entered_ && fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0)) {
                locked_x_ = fcu_odom_ptr->pose.pose.position.x;
                locked_y_ = fcu_odom_ptr->pose.pose.position.y;
                initial_align_entered_ = true;
                ROS_INFO("[%s]: Locked X/Y position: (%.2f, %.2f)", name().c_str(), locked_x_, locked_y_);
            }
            
            ros::Time now = ros::Time::now();
            double dt = (now - prev_time_).toSec();
            if (dt < 0.001) dt = 0.001;
            
            // 计算yaw的微分项（限幅）
            double derr_yaw = std::clamp((err_x - prev_err_x_) / dt, -100.0, 100.0);
            
            // PD控制计算目标yaw角，限制每次最多±2度 ≈ ±0.05 rad
            double delta_yaw = -k_p_yaw_ * err_x - kd_yaw_ * derr_yaw;
            delta_yaw = std::clamp(delta_yaw, -0.05, 0.05);  // ±2度
            double target_yaw = normalizeYaw(current_yaw + delta_yaw);
            
            // 位置控制调整Z：根据像素误差微调（3倍速）
            double current_z = 0.0;
            if (fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0)) {
                current_z = fcu_odom_ptr->pose.pose.position.z;
            }
            double delta_z = std::clamp(-k_p_vz_ * err_y * 10.0, -0.05, 0.05);  // 10倍速
            double target_z = current_z + delta_z;
            
            // 更新前一帧状态
            prev_err_x_ = err_x;
            prev_time_ = now;
            
            // 位置控制：锁定X/Y，调整Z和Yaw
            geometry_msgs::Point target_pos;
            target_pos.x = locked_x_;
            target_pos.y = locked_y_;
            target_pos.z = target_z;
            publishPosition(target_pos, target_yaw, mavros_msgs::PositionTarget::FRAME_LOCAL_NED);
            
            // 居中即可切换（去掉连续帧要求）
            if (isCentered()) {
                // 锁定当前yaw角
                locked_yaw_ = current_yaw;
                current_state_ = APPROACHING;
                align_stable_frames_ = 0;
                ROS_INFO("[%s]: Initial aligned! Locked yaw:%.2f -> APPROACHING", 
                         name().c_str(), locked_yaw_);
            }
            
            ROS_INFO_THROTTLE(1.0, "[%s]: INITIAL_ALIGN(POS) - err:(%.0f,%.0f) pos:(%.2f,%.2f,%.2f) yaw:%.2f", 
                             name().c_str(), err_x, err_y, locked_x_, locked_y_, target_z, target_yaw);
            break;
        }
        
        case APPROACHING: {
            // 阶段2：靠近 - 固定yaw角，使用PD控制横向误差
            
            // 退回条件：误差过大 且 目标靠近边界
            double half_edge = std::max(last_target_.width, last_target_.height) / 2.0;
            double max_error = std::max(std::abs(err_x), std::abs(err_y));
            bool misaligned = max_error > 1.2 * half_edge;
            
            // 检查目标是否靠近图像边界
            double left = last_target_.center_x - last_target_.width / 2;
            double right = last_target_.center_x + last_target_.width / 2;
            double top = last_target_.center_y - last_target_.height / 2;
            double bottom = last_target_.center_y + last_target_.height / 2;
            const double margin = 30.0;  // 边界距离阈值
            bool near_edge = (left < margin || right > img_w_ - margin || 
                             top < margin || bottom > img_h_ - margin);
            
            if (misaligned && near_edge) {
                ROS_WARN("[%s]: MISALIGNED + NEAR_EDGE! err:(%.0f,%.0f) > 1.2*%.0f -> INITIAL_ALIGN",
                         name().c_str(), err_x, err_y, half_edge);
                current_state_ = INITIAL_ALIGN;
                align_stable_frames_ = 0;
                initial_align_entered_ = false;  // 重新进入时需要重新锁定X/Y
                break;
            }
            
            ros::Time now = ros::Time::now();
            double dt = (now - prev_time_).toSec();
            if (dt < 0.001) dt = 0.001;  // 防止除零
            
            // 计算微分项（限幅防止检测跳变导致速度突变）
            double derr_x = std::clamp((err_x - prev_err_x_) / dt, -100.0, 100.0);
            double derr_y = std::clamp((err_y - prev_err_y_) / dt, -100.0, 100.0);
            
            // PD控制
            double vy = std::clamp(-k_p_vy_ * err_x - kd_vy_ * derr_x, -max_vy_, max_vy_);
            double vz = std::clamp(-k_p_vz_ * err_y - kd_vz_ * derr_y, -max_vz_, max_vz_);
            
            // 更新前一帧状态
            prev_err_x_ = err_x;
            prev_err_y_ = err_y;
            prev_time_ = now;
            
            // 判断是否需要进入最终对齐阶段
            if (shouldEnterFinalAlign(current_ratio)) {
                current_state_ = FINAL_ALIGN;
                final_align_start_time_ = ros::Time::now();
                align_stable_frames_ = 0;
                if (fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0)) {
                    locked_x_ = fcu_odom_ptr->pose.pose.position.x;
                    locked_y_ = fcu_odom_ptr->pose.pose.position.y;
                }
                break;
            }
            
            // 固定前进速度，yaw角锁定
            publishVelocityWithYaw(approach_velocity_, vy, vz, locked_yaw_);
            
            ROS_INFO_THROTTLE(1.0, "[%s]: APPROACHING(PD) - vx:%.2f vy:%.2f vz:%.2f ratio:%.1f%% max:%.1f%% err:(%.0f,%.0f)", 
                             name().c_str(), approach_velocity_, vy, vz, current_ratio*100, max_area_ratio_*100, err_x, err_y);
            break;
        }
        
        case FINAL_ALIGN: {
            // 阶段3：再次对齐 - 位置控制（X、Y锁定，只调整yaw和Z）
            double align_dt = (ros::Time::now() - final_align_start_time_).toSec();
            
            // 计算目标yaw角
            double target_yaw = current_yaw - k_p_yaw_ * err_x;
            target_yaw = normalizeYaw(target_yaw);
            
            // 计算目标Z位置：当前Z + 误差调整
            double current_z = 0.0;
            if (fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0)) {
                current_z = fcu_odom_ptr->pose.pose.position.z;
            }
            // 根据像素误差调整Z位置(比例控制，小增量)
            double delta_z = std::clamp(-k_p_vz_ * err_y, -0.05, 0.05);
            double target_z = current_z + delta_z;
            
            // 使用位置控制：X、Y锁定，Z和yaw根据视觉反馈调整
            geometry_msgs::Point target_pos;
            target_pos.x = locked_x_;
            target_pos.y = locked_y_;
            target_pos.z = target_z;
            publishPosition(target_pos, target_yaw, mavros_msgs::PositionTarget::FRAME_LOCAL_NED);
            
            // 最小对齐时间 + 居中判定 + 面积阈值
            if (align_dt >= final_align_min_time_ && isCentered() && current_ratio > approach_area_threshold_) {
                // 对齐后冲刺
                locked_yaw_ = current_yaw;
                current_state_ = SPRINTING;
                sprint_start_time_ = ros::Time::now();
                
                // 记录冲刺起始点并计算冲刺目标点
                if (fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0)) {
                    sprint_start_x_ = fcu_odom_ptr->pose.pose.position.x;
                    sprint_start_y_ = fcu_odom_ptr->pose.pose.position.y;
                    sprint_start_z_ = fcu_odom_ptr->pose.pose.position.z;
                    sprint_target_x_ = sprint_start_x_ + sprint_distance_ * std::cos(locked_yaw_);
                    sprint_target_y_ = sprint_start_y_ + sprint_distance_ * std::sin(locked_yaw_);
                    sprint_target_z_ = sprint_start_z_;
                }
                
                ROS_INFO("[%s]: Final aligned! pixel:(%.1f,%.1f) yaw:%.2f -> SPRINTING. Start:(%.2f,%.2f) Target:(%.2f,%.2f)", 
                         name().c_str(), last_target_.center_x, last_target_.center_y,
                         locked_yaw_, sprint_start_x_, sprint_start_y_, sprint_target_x_, sprint_target_y_);
            }
            
            ROS_INFO_THROTTLE(0.5, "[%s]: FINAL_ALIGN - pixel:(%.1f,%.1f) pos:(%.2f,%.2f,%.2f) yaw:%.2f err:(%.0f,%.0f) t:%.1f/%.1fs", 
                             name().c_str(), last_target_.center_x, last_target_.center_y,
                             locked_x_, locked_y_, target_z, target_yaw, err_x, err_y,
                             align_dt, final_align_min_time_);
            break;
        }
        
        case SPRINTING: {
            // 阶段4：冲刺 - 位置控制，1秒内线性插值从起点到终点
            double dt = (ros::Time::now() - sprint_start_time_).toSec();
            
            // 超时保护
            if (dt > sprint_timeout_) {
                sendHoverCommand();
                
                // 检查气球是否还在
                ros::Duration(0.3).sleep();
                updateTargetData();
                
                if (isTargetLost()) {
                    // 气球消失了 = 刺中了
                    ROS_INFO("[%s]: Sprint timeout, balloon GONE. SUCCESS!", name().c_str());
                    return NodeStatus::SUCCESS;
                } else {
                    // 气球还在 = 刺歪了，返回 FINAL_ALIGN 重新对齐
                    // locked_x_/y_ 仍保持着「靠近→最终对齐」时的位置，无需重新赋值
                    ROS_WARN("[%s]: Sprint timeout, balloon STILL THERE! Back to FINAL_ALIGN at (%.2f, %.2f)", 
                             name().c_str(), locked_x_, locked_y_);
                    current_state_ = FINAL_ALIGN;
                    final_align_start_time_ = ros::Time::now();
                    align_stable_frames_ = 0;
                    break;
                }
            }
            
            // 计算插值比例（sprint_duration_内完成插值，之后保持目标点）
            double t = std::min(dt / sprint_duration_, 1.0);
            
            // 线性插值计算当前目标点
            geometry_msgs::Point target_pos;
            target_pos.x = sprint_start_x_ + t * (sprint_target_x_ - sprint_start_x_);
            target_pos.y = sprint_start_y_ + t * (sprint_target_y_ - sprint_start_y_);
            target_pos.z = sprint_start_z_ + t * (sprint_target_z_ - sprint_start_z_);
            
            // 检查是否到达最终目标点
            geometry_msgs::Point final_target;
            final_target.x = sprint_target_x_;
            final_target.y = sprint_target_y_;
            final_target.z = sprint_target_z_;
            if (checkArrival(final_target, 0.1, locked_yaw_, 0.1)) {
                sendHoverCommand();
                
                // 检查气球是否还在（等待一小段时间让检测稳定）
                ros::Duration(0.3).sleep();
                updateTargetData();
                
                if (isTargetLost()) {
                    // 气球消失了 = 刺中了
                    ROS_INFO("[%s]: Sprint reached target, balloon GONE. SUCCESS!", name().c_str());
                    return NodeStatus::SUCCESS;
                } else {
                    // 气球还在 = 刺歪了，返回 FINAL_ALIGN 重新对齐
                    // locked_x_/y_ 仍保持着「靠近→最终对齐」时的位置，无需重新赋值
                    ROS_WARN("[%s]: Sprint reached target, balloon STILL THERE! Back to FINAL_ALIGN at (%.2f, %.2f)", 
                             name().c_str(), locked_x_, locked_y_);
                    current_state_ = FINAL_ALIGN;
                    final_align_start_time_ = ros::Time::now();
                    align_stable_frames_ = 0;
                    break;
                }
            }
            
            // 发送插值后的位置指令
            publishPosition(target_pos, locked_yaw_, mavros_msgs::PositionTarget::FRAME_LOCAL_NED);
            
            // 调试信息
            double cur_x = 0, cur_y = 0;
            if (fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0)) {
                cur_x = fcu_odom_ptr->pose.pose.position.x;
                cur_y = fcu_odom_ptr->pose.pose.position.y;
            }
            ROS_INFO_THROTTLE(0.1, "[%s]: SPRINT - t:%.2f cur:(%.2f,%.2f) cmd:(%.2f,%.2f) final:(%.2f,%.2f) yaw:%.2f", 
                             name().c_str(), t, cur_x, cur_y, target_pos.x, target_pos.y, 
                             sprint_target_x_, sprint_target_y_, locked_yaw_);
            break;
        }
    }
    
    return NodeStatus::RUNNING;
}

void VisualServo::updateTargetData() {
    auto target_res = getInput<PixelTarget>("pixel_target");
    if (!target_res) return;

    PixelTarget current_target = target_res.value();
    if (current_target.is_detected) {
        last_target_ = current_target;
        last_valid_detection_time_ = ros::Time::now(); 
        has_ever_received_data_ = true;
        
        double img_area = static_cast<double>(img_w_) * img_h_;
        double ratio = last_target_.area() / img_area;
        if (ratio > max_area_ratio_) {
            max_area_ratio_ = ratio;
        }
    }
}

bool VisualServo::isTargetLost() {
    if (!has_ever_received_data_) return true;
    return (ros::Time::now() - last_valid_detection_time_).toSec() > data_timeout_;
}

bool VisualServo::isCentered() const {
    double err_x = last_target_.center_x - img_cx_;
    double err_y = last_target_.center_y - img_cy_;
    double tol_w = last_target_.width * center_tolerance_;
    double tol_h = last_target_.height * center_tolerance_;
    return std::abs(err_x) < tol_w && std::abs(err_y) < tol_h;
}

double VisualServo::getCurrentYaw() const {
    if (!fcu_odom_ptr || fcu_odom_ptr->header.stamp == ros::Time(0)) {
        return 0.0;
    }
    auto& q = fcu_odom_ptr->pose.pose.orientation;
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

double VisualServo::normalizeYaw(double yaw) const {
    while (yaw > M_PI) yaw -= 2 * M_PI;
    while (yaw < -M_PI) yaw += 2 * M_PI;
    return yaw;
}

bool VisualServo::shouldEnterFinalAlign(double current_ratio) {
    // 进入FINAL_ALIGN条件：面积达到阈值
    if (current_ratio > approach_area_threshold_) {
        ROS_INFO("[%s]: Area %.1f%% > %.1f%% -> FINAL_ALIGN. pixel:(%.1f,%.1f) size:(%.1fx%.1f)", 
                 name().c_str(), current_ratio*100, approach_area_threshold_*100,
                 last_target_.center_x, last_target_.center_y,
                 last_target_.width, last_target_.height);
        return true;
    }
    
    return false;
}

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<VisualServo>("VisualServo");
}
