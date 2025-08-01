#include "LidarPoseHeightCalculator.h"
#include <ros/ros.h>
#include <signal.h>

// 信号处理函数
void signalHandler(int sig)
{
    ROS_INFO("Shutting down lidar pose height calculator...");
    ros::shutdown();
}

int main(int argc, char** argv)
{
    // 初始化ROS节点
    ros::init(argc, argv, "lidar_pose_height_calculator");
    
    // 注册信号处理函数
    signal(SIGINT, signalHandler);
    
    try {
        // 创建计算器实例
        LidarPoseHeightCalculator calculator;
        
        ROS_INFO("Lidar pose height calculator started. Waiting for point cloud data...");
        ROS_INFO("Subscribed topics:");
        ROS_INFO("  - /velodyne_points (sensor_msgs/PointCloud2)");
        ROS_INFO("  - /imu/data (sensor_msgs/Imu)");
        ROS_INFO("Publishing topics:");
        ROS_INFO("  - ~/lidar_pose (geometry_msgs/PoseStamped)");
        ROS_INFO("  - ~/ground_cloud (sensor_msgs/PointCloud2)");
        ROS_INFO("Press Ctrl+C to stop...");
        
        // 进入ROS事件循环
        ros::spin();
        
    } catch (const std::exception& e) {
        ROS_ERROR("Exception in main: %s", e.what());
        return 1;
    }
    
    ROS_INFO("Lidar pose height calculator terminated.");
    return 0;
}