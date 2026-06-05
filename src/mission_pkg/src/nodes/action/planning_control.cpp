/******************************************************************************
 * @file       planning_control.cpp
 * @brief      Planning Control 行为树节点 - 规划器控制
 *
 * @details    与外部路径规划器交互，执行复杂导航任务
 *
 * @author     郭定<1604289397@qq.com>
 * @date       2026-01-06
 ******************************************************************************/
#include "nodes/action/planning_control.h"
#include "utils/pose_utils.h"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

PlanningControl::PlanningControl(const std::string& name, const NodeConfig& config)
    : DroneActionNode(name, config), has_planner_cmd(false) {
    
    auto nh = mct->getROSHandle();
    std::string goal_topic, cmd_topic;
    nh->param<std::string>("goal_topic", goal_topic, "/move_base_simple/goal");
    nh->param<std::string>("planner_cmd_topic", cmd_topic, "/planning/pos_cmd");

    planner_goal_pub = nh->advertise<geometry_msgs::PoseStamped>(goal_topic, 10);
    planner_cmd_sub = nh->subscribe(cmd_topic, 1, &PlanningControl::plannerCmdCallback, this);
}

PortsList PlanningControl::providedPorts() {
    return { InputPort<Position3D>("goal", "目标点(x;y;z)"),
             InputPort<double>("offset_z", 0.0, "相对于目标的Z轴偏移(随飞机航向)"),
             InputPort<double>("tolerance", 0.1, "到达容差"),
             InputPort<bool>("control_yaw", false, "是否控制偏航角"),
             InputPort<int>("max_retries", 3, "目标超时最大重试次数"),
             InputPort<double>("goal_timeout", 5.0, "目标响应超时时间(秒)"),
             OutputPort<Position3D>("final_position", "到达的最终位置(x;y;z)") };
}

void PlanningControl::plannerCmdCallback(const quadrotor_msgs::PositionCommand::ConstPtr& msg) {
    last_planner_cmd = *msg;
    has_planner_cmd = true;
    
    // 检测规划器输出的目标位置是否还在变化
    // 正常飞行时 position 每帧都不同 → 持续刷新计时器
    // 卡住时 traj_server 悬停在旧轨迹终点 → position 不变 → 计时器不刷新 → 超时触发重试
    double dx = msg->position.x - last_cmd_pos_.x;
    double dy = msg->position.y - last_cmd_pos_.y;
    double dz = msg->position.z - last_cmd_pos_.z;
    if (dx*dx + dy*dy + dz*dz > 0.01) {  // 位置变化超过 0.1m
        last_cmd_time_ = ros::Time::now();
        last_cmd_pos_ = msg->position;
    }
}

bool PlanningControl::initializeTarget(const Position3D& pos) {
    original_goal_ = pos;  // 保存原始目标
    target_pos_ = pos;
    retry_count_ = 0;  // 重置重试计数

    double target_x = target_pos_.x;
    double target_y = target_pos_.y;
    double target_z = target_pos_.z;

    // 仅在 offset_z != 0 时才需要 odom 来计算航向偏移
    if (std::abs(offset_z) > 1e-6) {
        auto& q = fcu_odom_ptr->pose.pose.orientation;
        double q_norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (q_norm2 < 1e-6) {
            ROS_WARN_THROTTLE(2.0, "[%s]: Waiting for valid odometry data (needed for offset_z)...", name().c_str());
            return false;
        }
        tf2::Quaternion q_curr;
        tf2::fromMsg(q, q_curr);
        double r, p, yaw;
        tf2::Matrix3x3(q_curr).getRPY(r, p, yaw);
        target_x += offset_z * cos(yaw);
        target_y += offset_z * sin(yaw);
    }

    // 向规划器发送目标
    geometry_msgs::PoseStamped ps;
    ps.header.stamp = ros::Time::now();
    ps.header.frame_id = "world";
    ps.pose.position.x = target_x;
    ps.pose.position.y = target_y;
    ps.pose.position.z = target_z;
    
    tf2::Quaternion q_tgt;
    q_tgt.setRPY(0, 0, 0); 
    ps.pose.orientation = tf2::toMsg(q_tgt);

    planner_goal_pub.publish(ps);
    has_planner_cmd = false;
    goal_send_time_ = ros::Time::now();  // 记录发送时间
    last_cmd_time_ = ros::Time::now();   // 初始化超时基准，防止旧 pos_cmd 导致立即超时

    // 为了 checkArrival 判断，更新目标点
    target_pos_.x = target_x;
    target_pos_.y = target_y;

    target_initialized = true;
    ROS_INFO("[%s]: Target acquired! Planning navigation start -> (%.2f, %.2f, %.2f), offset: %.2f", 
             name().c_str(), target_x, target_y, target_z, offset_z);
    return true;
}

NodeStatus PlanningControl::onStart() {
    auto off_res = getInput<double>("offset_z");
    offset_z = off_res.value();

    auto tol_res = getInput<double>("tolerance");
    tolerance = tol_res.value();

    auto yaw_res = getInput<bool>("control_yaw");
    control_yaw = yaw_res.value();

    auto max_retries_res = getInput<int>("max_retries");
    max_retries_ = max_retries_res.value();

    auto timeout_res = getInput<double>("goal_timeout");
    goal_timeout_ = timeout_res.value();

    ROS_INFO("[%s]: Initialized with offset_z=%.2f, tolerance=%.2f, control_yaw=%d, max_retries=%d, timeout=%.1fs",
             name().c_str(), offset_z, tolerance, control_yaw, max_retries_, goal_timeout_);

    // 尝试获取目标点
    auto goal_res = getInput<Position3D>("goal");
    if (!goal_res) {
        ROS_INFO("[%s]: Waiting for goal...", name().c_str());
        target_initialized = false;
        sendHoverCommand();
        return NodeStatus::RUNNING;
    }
    ROS_INFO("goal:%f,%f,%f", goal_res.value().x, goal_res.value().y, goal_res.value().z);

    // 初始化目标（内部会检查 odom 有效性，无效返回 false 等待）
    if (!initializeTarget(goal_res.value())) {
        target_initialized = false;
        sendHoverCommand();
        return NodeStatus::RUNNING;
    }

    // 捕获初始偏航角 (供 !control_yaw 使用)
    auto& qi = fcu_odom_ptr->pose.pose.orientation;
    double qi_norm2 = qi.x*qi.x + qi.y*qi.y + qi.z*qi.z + qi.w*qi.w;
    initial_yaw_ = (qi_norm2 > 1e-6) ? PoseUtils::getYawFromQuat(qi) : 0.0;
    return NodeStatus::RUNNING;
}

NodeStatus PlanningControl::onRunning() {
    // 如果目标还未初始化，尝试获取
    if (!target_initialized) {
        auto goal_res = getInput<Position3D>("goal");
        if (!goal_res) {
            sendHoverCommand();
            return NodeStatus::RUNNING;
        }
        
        if (!initializeTarget(goal_res.value())) {
            sendHoverCommand();
            return NodeStatus::RUNNING;  // 等待 odom
        }
        initial_yaw_ = PoseUtils::getYawFromQuat(fcu_odom_ptr->pose.pose.orientation);
        ROS_INFO("[%s]: Target acquired!", name().c_str());
    }

    // 检查是否到达 (3D 距离)
    geometry_msgs::Point target;
    target.x = target_pos_.x;
    target.y = target_pos_.y;
    target.z = target_pos_.z;
    if (checkArrival(target, tolerance)) {
        ROS_INFO("[%s]: Planning navigation completed.", name().c_str());
        
        // 输出最终到达的位置
        Position3D final_pos;
        final_pos.x = fcu_odom_ptr->pose.pose.position.x;
        final_pos.y = fcu_odom_ptr->pose.pose.position.y;
        final_pos.z = fcu_odom_ptr->pose.pose.position.z;
        setOutput("final_position", final_pos);
        
        ROS_INFO("[%s]: Final position: (%.2f, %.2f, %.2f)", 
                 name().c_str(), final_pos.x, final_pos.y, final_pos.z);
        
        sendHoverCommand();
        return NodeStatus::SUCCESS;
    }

    // 超时检测：检查上次收到轨迹的时间
    // 无论是“从未收到”还是“中途断了”都能检测
    ros::Time check_time = has_planner_cmd ? last_cmd_time_ : goal_send_time_;
    double elapsed = (ros::Time::now() - check_time).toSec();
    
    if (elapsed > goal_timeout_) {
        if (retry_count_ < max_retries_) {
            republishGoalWithOffset();
        } else {
            ROS_ERROR("[%s]: Max retries (%d) reached. Goal unreachable!", 
                     name().c_str(), max_retries_);
            sendHoverCommand();
            return NodeStatus::FAILURE;
        }
    }

    if (!has_planner_cmd) {
        // 规划器还没计算好返回当前目标的新轨迹起点前，必须保持悬停
        // 否则会发送陈旧的 last_planner_cmd (或者全0)，导致飞机瞬间往之前的位置掉高
        sendHoverCommand();
        return NodeStatus::RUNNING;
    }

    // 发布规划器生成的位置控制量
    geometry_msgs::Point target_pos = last_planner_cmd.position;
    double target_yaw;
    
    if (control_yaw) {
        target_yaw = last_planner_cmd.yaw;
    } else {
        // 保持初始航向 (锁定启动时的 yaw)
        target_yaw = initial_yaw_;
    }
    
    publishPosition(target_pos, target_yaw);
    
    // ROS_INFO_THROTTLE(2.0, "[%s]: Publishing position: (%.2f, %.2f, %.2f), yaw: %.2f, control_yaw: %d",
    //                   name().c_str(), target_pos.x, target_pos.y, target_pos.z, 
    //                   target_yaw, control_yaw);
    
    return NodeStatus::RUNNING;
}

void PlanningControl::republishGoalWithOffset() {
    retry_count_++;
    
    // 计算当前航向（odom 无效时默认 yaw=0）
    double yaw = 0.0;
    auto& q = fcu_odom_ptr->pose.pose.orientation;
    double q_norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (q_norm2 > 1e-6) {
        tf2::Quaternion q_curr;
        tf2::fromMsg(q, q_curr);
        double r, p;
        tf2::Matrix3x3(q_curr).getRPY(r, p, yaw);
    } else {
        ROS_WARN("[%s]: Odometry invalid, using yaw=0 for retry offset", name().c_str());
    }
    
    // 相机Z轴偏移 (朝前方向) - 转换到世界坐标系
    // 相机Z = 机体X = 世界坐标系中沿yaw方向
    double z_offset_world_x = z_offset_increment_ * retry_count_ * cos(yaw);
    double z_offset_world_y = z_offset_increment_ * retry_count_ * sin(yaw);
    
    // 在原始目标基础上增加前向偏移
    Position3D adjusted_goal = original_goal_;
    adjusted_goal.x += z_offset_world_x;
    adjusted_goal.y += z_offset_world_y;
    
    ROS_WARN("[%s]: Goal timeout! Retry %d/%d with forward_offset=+%.2fm -> goal=(%.2f, %.2f, %.2f)",
             name().c_str(), retry_count_, max_retries_, 
             z_offset_increment_ * retry_count_, 
             adjusted_goal.x, adjusted_goal.y, adjusted_goal.z);
    
    // 再加上 offset_z 参数 (也是沿航向)
    double target_x = adjusted_goal.x + offset_z * cos(yaw);
    double target_y = adjusted_goal.y + offset_z * sin(yaw);
    double target_z = adjusted_goal.z;

    // 发布新目标
    geometry_msgs::PoseStamped ps;
    ps.header.stamp = ros::Time::now();
    ps.header.frame_id = "world";
    ps.pose.position.x = target_x;
    ps.pose.position.y = target_y;
    ps.pose.position.z = target_z;
    
    tf2::Quaternion q_tgt;
    q_tgt.setRPY(0, 0, 0);
    ps.pose.orientation = tf2::toMsg(q_tgt);

    planner_goal_pub.publish(ps);
    has_planner_cmd = false;
    goal_send_time_ = ros::Time::now();
    last_cmd_time_ = ros::Time::now();  // 重置超时计时器，给新目标留出规划时间

    // 更新目标点 (用于到达判断)
    target_pos_.x = target_x;
    target_pos_.y = target_y;
    target_pos_.z = target_z;
}

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<PlanningControl>("PlanningControl");
}
