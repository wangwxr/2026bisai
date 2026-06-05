/******************************************************************************
 * @file       aruco_detector.h
 * @brief      ArUco 二维码检测行为树节点
 *
 * @author     郭定<1604289397@qq.com>
 * @date       2026-01-14
 ******************************************************************************/
#ifndef ARUCO_DETECTOR_H
#define ARUCO_DETECTOR_H

#include "base/drone_action_node.h"
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

class ArucoDetector : public DroneActionNode {
public:
    ArucoDetector(const std::string& name, const NodeConfig& config);
    
    static PortsList providedPorts();

    virtual NodeStatus onStart() override;
    virtual NodeStatus onRunning() override;

private:
    // 图像回调
    void imageCallback(const sensor_msgs::Image::ConstPtr& msg);
    
    // 订阅器
    ros::Subscriber img_sub_;
    
    // 状态
    bool has_new_image_;
    cv::Mat last_image_;
    ros::Time start_time_;
    
    // 参数
    double timeout_;
    
    // ArUco 检测器
    cv::Ptr<cv::aruco::Dictionary> aruco_dict_;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
};

#endif // ARUCO_DETECTOR_H
