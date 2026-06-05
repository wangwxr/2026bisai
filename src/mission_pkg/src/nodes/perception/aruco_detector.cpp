/******************************************************************************
 * @file       aruco_detector.cpp
 * @brief      ArUco 二维码检测行为树节点实现
 *
 * @details    从 USB 相机读取图像，检测 ArUco 标记并输出 ID
 *
 * @author     郭定<1604289397@qq.com>
 * @date       2026-01-14
 ******************************************************************************/
#include "nodes/perception/aruco_detector.h"

ArucoDetector::ArucoDetector(const std::string& name, const NodeConfig& config)
    : DroneActionNode(name, config), has_new_image_(false) {
    
    auto nh = mct->getROSHandle();
    
    // 订阅 USB 相机图像
    img_sub_ = nh->subscribe("/usb_cam/image_raw", 1, &ArucoDetector::imageCallback, this);
    
    // 初始化 ArUco 检测器
    aruco_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250); 
    detector_params_ = cv::aruco::DetectorParameters::create();
}

PortsList ArucoDetector::providedPorts() {
    return { InputPort<double>("timeout", 20.0, "检测超时时间(秒)"),
             OutputPort<int>("aruco_id", "检测到的 ArUco ID") };
}

void ArucoDetector::imageCallback(const sensor_msgs::Image::ConstPtr& msg) {
    try {
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        last_image_ = cv_ptr->image;
        has_new_image_ = true;
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("[%s]: cv_bridge exception: %s", name().c_str(), e.what());
    }
}

NodeStatus ArucoDetector::onStart() {
    auto timeout_res = getInput<double>("timeout");
    timeout_ = timeout_res.value();
    
    has_new_image_ = false;
    start_time_ = ros::Time::now();
    
    ROS_INFO("[%s]: ArUco detection started. Timeout: %.1fs", name().c_str(), timeout_);
    return NodeStatus::RUNNING;
}

NodeStatus ArucoDetector::onRunning() {
    // 检查超时
    double elapsed = (ros::Time::now() - start_time_).toSec();
    if (elapsed > timeout_) {
        ROS_WARN("[%s]: ArUco detection timeout (%.1fs)", name().c_str(), timeout_);
        return NodeStatus::FAILURE;
    }
    
    // 等待新图像
    if (!has_new_image_) {
        ROS_INFO_THROTTLE(2.0, "[%s]: Waiting for image... (%.1f/%.1fs)", 
                         name().c_str(), elapsed, timeout_);
        return NodeStatus::RUNNING;
    }
    
    has_new_image_ = false;
    
    // ArUco 检测
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    
    cv::aruco::detectMarkers(last_image_, aruco_dict_, corners, ids, detector_params_);
    
    // 检查是否检测到标记
    if (ids.empty()) {
        ROS_INFO_THROTTLE(1.0, "[%s]: No ArUco markers detected. (%.1f/%.1fs)", 
                         name().c_str(), elapsed, timeout_);
        return NodeStatus::RUNNING;
    }
    
    // 检测成功！取第一个检测到的 ID
    int detected_id = ids[0];
    
    // 醒目打印检测结果
    ROS_INFO("[%s]: ", name().c_str());
    ROS_INFO("[%s]: ================================", name().c_str());
    ROS_INFO("[%s]:   ARUCO ID DETECTED: %d", name().c_str(), detected_id);
    ROS_INFO("[%s]: ================================", name().c_str());
    ROS_INFO("[%s]: ", name().c_str());
    
    // 显示带标注的检测结果图片
    cv::Mat debug_img = last_image_.clone();
    cv::aruco::drawDetectedMarkers(debug_img, corners, ids);
    
    // 从参数服务器获取日志目录，保存图片
    std::string log_dir;
    auto nh = mct->getROSHandle();
    nh->param<std::string>("log_dir", log_dir, "/home/nvidia/28com_ws/logs/default");
    std::string save_path = log_dir + "/aruco_id_" + std::to_string(detected_id) + ".jpg";
    cv::imwrite(save_path, debug_img);
    ROS_INFO("[%s]: Result image saved to: %s", name().c_str(), save_path.c_str());
    
    // 显示窗口（如果程序不立即退出可以看到）
    cv::imshow("ArUco Detection Result", debug_img);
    cv::waitKey(500);  // 等待 500ms，确保有时间渲染显示

    
    // 输出到黑板
    setOutput("aruco_id", detected_id);
    
    return NodeStatus::SUCCESS;
}

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<ArucoDetector>("ArucoDetector");
}
