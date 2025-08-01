#ifndef LIDAR_POSE_HEIGHT_CALCULATOR_H
#define LIDAR_POSE_HEIGHT_CALCULATOR_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float32.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/ModelCoefficients.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/icp.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

class LidarPoseHeightCalculator
{
public:
    /**
     * @brief 构造函数
     */
    LidarPoseHeightCalculator();
    
    /**
     * @brief 析构函数
     */
    ~LidarPoseHeightCalculator();

private:
    // ROS相关成员
    ros::NodeHandle nh_;
    ros::Subscriber pointcloud_sub_;
    ros::Subscriber imu_sub_;
    ros::Publisher pose_pub_;
    ros::Publisher ground_cloud_pub_;
    ros::Publisher plane_marker_pub_;
    ros::Publisher lidar_pitch_pub_;
    
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    
    // 点云处理相关
    pcl::PointCloud<pcl::PointXYZ>::Ptr previous_cloud_;
    Eigen::Matrix4f cumulative_transform_;
    
    // 配置参数
    double ground_distance_threshold_;    // 地面分割距离阈值
    double ground_angle_threshold_;       // 地面法向量角度阈值
    int max_iterations_;                  // RANSAC最大迭代次数
    double voxel_size_;                   // 体素滤波尺寸
    double height_filter_min_;            // 高度过滤最小值
    double height_filter_max_;            // 高度过滤最大值
    double width_filter_min_;   
    double width_filter_max_;     
    double dis_filter_min_;   
    double dis_filter_max_;
    double imu_fusion_weight_;            // IMU融合权重
    
    // 可视化参数
    bool enable_plane_visualization_;     // 是否启用平面可视化
    int plane_grid_size_;                 // 平面网格密度
    double plane_transparency_;           // 平面透明度
    
    // IMU数据
    Eigen::Quaterniond current_orientation_;
    bool imu_initialized_;
    
    // 回调函数
    /**
     * @brief IMU数据回调函数
     * @param msg IMU消息
     */
    void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
    
    /**
     * @brief 点云数据回调函数
     * @param msg 点云消息
     */
    void pointcloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);
    
    // 点云处理函数
    /**
     * @brief 点云预处理（滤波、降采样）
     * @param cloud 输入点云
     * @return 处理后的点云
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr preprocessPointCloud(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud);
    
    /**
     * @brief 地面分割
     * @param cloud 输入点云
     * @param ground_cloud 输出地面点云
     * @param coefficients 输出平面系数
     */
    void segmentGround(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                      pcl::PointCloud<pcl::PointXYZ>::Ptr& ground_cloud,
                      pcl::ModelCoefficients::Ptr& coefficients);
    
    // 姿态和高度计算函数
    /**
     * @brief 根据地面平面系数计算高度
     * @param coefficients 平面系数
     * @return 雷达相对地面高度
     */
    double calculateHeight(const pcl::ModelCoefficients::Ptr& coefficients);
    
    /**
     * @brief 根据地面法向量计算姿态
     * @param coefficients 平面系数
     * @return 旋转矩阵
     */
    Eigen::Matrix3d calculateAttitudeFromGround(
        const pcl::ModelCoefficients::Ptr& coefficients);
    
    /**
     * @brief 融合IMU和激光雷达姿态数据
     * @param lidar_rotation 激光雷达计算的旋转矩阵
     * @return 融合后的旋转矩阵
     */
    Eigen::Matrix3d fuseWithIMU(const Eigen::Matrix3d& lidar_rotation);
    
    // 发布函数
    /**
     * @brief 发布位姿信息
     * @param header 消息头
     * @param height 高度
     * @param rotation 旋转矩阵
     */
    void publishPose(const std_msgs::Header& header, 
                    double height, 
                    const Eigen::Matrix3d& rotation);
    
    /**
     * @brief 发布地面点云
     * @param header 消息头
     * @param ground_cloud 地面点云
     */
    void publishGroundCloud(const std_msgs::Header& header,
                           const pcl::PointCloud<pcl::PointXYZ>::Ptr& ground_cloud);
    
    /**
     * @brief 发布平面可视化标记
     * @param header 消息头
     * @param coefficients 平面系数
     * @param ground_cloud 地面点云用于确定平面范围
     */
    void publishPlaneMarker(const std_msgs::Header& header,
                           const pcl::ModelCoefficients::Ptr& coefficients,
                           const pcl::PointCloud<pcl::PointXYZ>::Ptr& ground_cloud);
    
    // 工具函数
    /**
     * @brief 从旋转矩阵提取欧拉角
     * @param rotation 旋转矩阵
     * @param roll 横滚角输出
     * @param pitch 俯仰角输出
     * @param yaw 偏航角输出
     */
    void getEulerAngles(const Eigen::Matrix3d& rotation,
                       double& roll, double& pitch, double& yaw);
    
    /**
     * @brief 参数初始化
     */
    void initializeParameters();
};

#endif // LIDAR_POSE_HEIGHT_CALCULATOR_H
