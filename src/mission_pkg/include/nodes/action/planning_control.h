/******************************************************************************
 * @file       planning_control.h
 * @brief      Planning Control 行为树节点声明
 *
 * @author     郭定<1604289397@qq.com>
 * @date       2026-01-06
 ******************************************************************************/
#ifndef PLANNING_CONTROL_H
#define PLANNING_CONTROL_H

#include "base/drone_action_node.h"
#include <quadrotor_msgs/PositionCommand.h>

class PlanningControl : public DroneActionNode {
public:
    PlanningControl(const std::string& name, const NodeConfig& config);
    
    static PortsList providedPorts();

    virtual NodeStatus onStart() override;
    virtual NodeStatus onRunning() override;

private:
   void plannerCmdCallback(const quadrotor_msgs::PositionCommand::ConstPtr& msg);
   bool initializeTarget(const Position3D& pos);
   void republishGoalWithOffset();  // 重发目标点（带Z偏移）

    Position3D target_pos_;
    Position3D original_goal_;  // 原始目标点（用于重试）
    geometry_msgs::Point last_cmd_pos_;  // 上一次 pos_cmd 的位置（用于停滞检测）
    double tolerance;
    double offset_z;
    bool control_yaw;
    double initial_yaw_{0.0};  // Starting yaw when control_yaw is false
    bool target_initialized;

    // 重试相关
    ros::Time goal_send_time_;     // 目标发送时间
    ros::Time last_cmd_time_;      // 最后收到轨迹的时间
    int retry_count_{0};           // 当前重试次数
    double z_offset_increment_{0.1};  // Z轴偏移增量
    int max_retries_{3};           // 最大重试次数
    double goal_timeout_{5.0};     // 目标超时时间(秒)

    ros::Publisher planner_goal_pub;
    ros::Subscriber planner_cmd_sub;
    quadrotor_msgs::PositionCommand last_planner_cmd;
    bool has_planner_cmd;
};

#endif // PLANNING_CONTROL_H
