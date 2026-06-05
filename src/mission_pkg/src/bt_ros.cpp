/******************************************************************************
 * @file       bt_ros.cpp
 * @brief      行为树 ROS 主节点 - 加载和执行任务行为树
 * 
 * @details    负责初始化 ROS、加载行为树插件、创建并执行行为树
 * 
 * @author     郭定<1604289397@qq.com>
 * @date       2026-01-06
 *****************************************************************************/
#include <ros/ros.h>
#include <behaviortree_cpp/xml_parsing.h>
#include <boost/stacktrace.hpp>

#include <csignal>
#include <filesystem>
#include <fstream>
#include <vector>
#include <string>

#include "mavros_cnt.h"
#include "nodes/action/takeoff.h"
#include "nodes/action/land.h"

namespace fs = std::filesystem;
using namespace BT;

//==============================================================================
// 常量定义
//==============================================================================
namespace {
    constexpr int ASYNC_SPINNER_THREADS = 2;
    const std::string LIB_PREFIX = "lib";
    const std::string SO_EXTENSION = ".so";
}

//==============================================================================
// 信号处理
//==============================================================================

/**
 * @brief 信号处理函数 - 捕获崩溃信号并打印堆栈跟踪
 */
void signalHandler(int signum) {
    std::cerr << "\n[FATAL] Received signal " << signum << std::endl;
    std::cerr << "Stack trace:\n" << boost::stacktrace::stacktrace();
    std::exit(signum);
}

/**
 * @brief 注册信号处理器
 */
void registerSignalHandlers() {
    std::signal(SIGSEGV, signalHandler);
    std::signal(SIGABRT, signalHandler);
}

//==============================================================================
// 插件加载
//==============================================================================

/**
 * @brief 从 devel/lib 目录扫描并加载行为树插件 (.so 文件)
 * @return 插件文件的完整路径列表
 */
std::vector<std::string> loadPluginLibraries() {
    std::vector<std::string> lib_files;
    
    const char* cmake_prefix_path = std::getenv("CMAKE_PREFIX_PATH");
    if (!cmake_prefix_path) {
        ROS_ERROR("CMAKE_PREFIX_PATH environment variable not set!");
        return lib_files;
    }

    std::string prefix_path_str(cmake_prefix_path);
    size_t devel_pos = prefix_path_str.find("/devel");
    
    if (devel_pos == std::string::npos) {
        ROS_ERROR("Failed to find 'devel' in CMAKE_PREFIX_PATH: %s", prefix_path_str.c_str());
        return lib_files;
    }

    std::string devel_lib_path = prefix_path_str.substr(0, devel_pos + 6) + "/lib";
    
    try {
        for (const auto& entry : fs::directory_iterator(devel_lib_path)) {
            if (!entry.is_regular_file() || entry.path().extension() != SO_EXTENSION) {
                continue;
            }
            
            std::string filename = entry.path().filename().string();
            // 只加载非标准库文件（不以 "lib" 开头的 .so 文件）
            if (filename.substr(0, LIB_PREFIX.size()) != LIB_PREFIX) {
                lib_files.push_back(entry.path().string());
                ROS_DEBUG("Found plugin: %s", filename.c_str());
            }
        }
        ROS_INFO("Loaded %zu plugin(s) from: %s", lib_files.size(), devel_lib_path.c_str());
    } catch (const fs::filesystem_error& e) {
        ROS_ERROR("Filesystem error while loading plugins: %s", e.what());
    }

    if (lib_files.empty()) {
        ROS_WARN("No behavior tree plugins found in %s", devel_lib_path.c_str());
    }

    return lib_files;
}

/**
 * @brief 注册所有插件到行为树工厂
 */
void registerPlugins(BehaviorTreeFactory& factory, const std::vector<std::string>& plugin_files) {
    for (const auto& plugin_path : plugin_files) {
        try {
            factory.registerFromPlugin(plugin_path);
            ROS_DEBUG("Registered plugin: %s", plugin_path.c_str());
        } catch (const std::exception& e) {
            ROS_ERROR("Failed to register plugin %s: %s", plugin_path.c_str(), e.what());
        }
    }
}

//==============================================================================
// 配置管理
//==============================================================================

/**
 * @brief 行为树配置参数
 */
struct BehaviorTreeConfig {
    std::string tree_config_path;
    bool is_debug;
    bool generate_xml;
    std::string xml_output_file;
};

/**
 * @brief 从 ROS 参数服务器加载配置
 */
BehaviorTreeConfig loadConfiguration(ros::NodeHandle& nh_private) {
    BehaviorTreeConfig config;
    
    nh_private.param<std::string>("config_path", config.tree_config_path,
                                   "/home/zy/ws/src/mission_pkg/config/hitballon.xml");
    nh_private.param<bool>("is_debug", config.is_debug, false);
    nh_private.param<bool>("is_gen_xml", config.generate_xml, false);
    nh_private.param<std::string>("xml_file", config.xml_output_file, "cfg.xml");
    
    ROS_INFO("Behavior Tree Config Path: %s", config.tree_config_path.c_str());
    
    return config;
}

//==============================================================================
// XML 生成
//==============================================================================

/**
 * @brief 生成行为树节点模型 XML 文件（用于调试和文档）
 */
bool generateNodeModelXML(const BehaviorTreeFactory& factory, const std::string& output_file) {
    try {
        auto xml_model = writeTreeNodesModelXML(factory, false);
        
        std::ofstream file(output_file);
        if (!file.is_open()) {
            ROS_ERROR("Failed to open file for writing: %s", output_file.c_str());
            return false;
        }
        
        file << xml_model;
        file.close();
        
        ROS_INFO("Successfully generated XML model: %s", output_file.c_str());
        return true;
        
    } catch (const std::exception& e) {
        ROS_ERROR("Failed to generate XML model: %s", e.what());
        return false;
    }
}

//==============================================================================
// 主函数
//==============================================================================

int main(int argc, char** argv) {
    // 1. 信号处理器注册
    registerSignalHandlers();
    
    // 2. ROS 初始化
    ros::init(argc, argv, "mission");
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");
    
    ROS_INFO("=== Behavior Tree Mission Node Started ===");
    
    // 3. 初始化 MAVROS 连接管理器
    auto mavros_connector = MavRosConnect::getInstance(
        std::make_shared<ros::NodeHandle>(nh)
    );
    
    // 4. 加载配置
    BehaviorTreeConfig config = loadConfiguration(nh_private);
    
    // 5. 加载插件
    std::vector<std::string> plugin_files = loadPluginLibraries();
    
    // 6. 创建行为树工厂并注册插件
    BehaviorTreeFactory factory;
    registerPlugins(factory, plugin_files);
    
    // 7. 如果需要生成 XML 模型文件，生成后退出
    if (config.generate_xml) {
        if (generateNodeModelXML(factory, config.xml_output_file)) {
            ROS_INFO("XML generation completed. Exiting.");
            return 0;
        } else {
            ROS_ERROR("XML generation failed.");
            return 1;
        }
    }
    
    // 8. 从配置文件创建行为树
    Tree tree;
    try {
        tree = factory.createTreeFromFile(config.tree_config_path);
        ROS_INFO("Behavior tree loaded successfully from: %s", config.tree_config_path.c_str());
        
        // 打印黑板参数（用于调试）
        ROS_INFO("=== Blackboard Parameters ===");
        tree.rootBlackboard()->debugMessage();
        
    } catch (const std::exception& e) {
        ROS_FATAL("Failed to create behavior tree: %s", e.what());
        return 1;
    }
    
    // 9. 启用日志记录（可选）
    StdCoutLogger logger(tree);
    
    // 10. 启动异步回调处理线程
    // AsyncSpinner 在独立线程处理 ROS 回调（订阅、定时器等）
    ros::AsyncSpinner spinner(ASYNC_SPINNER_THREADS);
    spinner.start();
    ROS_INFO("AsyncSpinner started with %d threads", ASYNC_SPINNER_THREADS);
    
    // 11. 执行行为树（阻塞直到任务完成）
    ROS_INFO("=== Starting Behavior Tree Execution ===");
    tree.tickWhileRunning();
    ROS_INFO("=== Behavior Tree Execution Completed ===");
    
    // 12. 清理和退出
    spinner.stop();
    ROS_INFO("Mission node shutting down.");
    
    return 0;
}
