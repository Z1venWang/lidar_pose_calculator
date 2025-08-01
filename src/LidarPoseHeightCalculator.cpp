#include "LidarPoseHeightCalculator.h"
#include <iomanip>
#include <sstream>

LidarPoseHeightCalculator::LidarPoseHeightCalculator() : 
    nh_("~"),
    previous_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
    cumulative_transform_(Eigen::Matrix4f::Identity()),
    imu_initialized_(false)
{
    initializeParameters();
    
    pointcloud_sub_ = nh_.subscribe("/livox/lidar", 1, 
        &LidarPoseHeightCalculator::pointcloudCallback, this);
    imu_sub_ = nh_.subscribe("/livox/imu", 1,
        &LidarPoseHeightCalculator::imuCallback, this);
    pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("lidar_pose", 1);
    ground_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("ground_cloud", 1);
    plane_marker_pub_ = nh_.advertise<visualization_msgs::Marker>("ground_plane_marker", 1);
    lidar_pitch_pub_ = nh_.advertise<std_msgs::Float32>("lidar_pitch", 1);
    
    ROS_INFO("LidarPoseHeightCalculator initialized");
    ROS_INFO("Parameters:");
    ROS_INFO("  ground_distance_threshold: %.3f", ground_distance_threshold_);
    ROS_INFO("  ground_angle_threshold: %.1f deg", ground_angle_threshold_);
    ROS_INFO("  voxel_size: %.3f", voxel_size_);
    ROS_INFO("  imu_fusion_weight: %.3f", imu_fusion_weight_);
}

LidarPoseHeightCalculator::~LidarPoseHeightCalculator()
{
    ROS_INFO("LidarPoseHeightCalculator destroyed");
}

void LidarPoseHeightCalculator::initializeParameters()
{
    nh_.param("ground_distance_threshold", ground_distance_threshold_, 0.1);
    nh_.param("ground_angle_threshold", ground_angle_threshold_, 10.0);
    nh_.param("max_iterations", max_iterations_, 1000);
    nh_.param("voxel_size", voxel_size_, 0.1);
    nh_.param("height_filter_min", height_filter_min_, -3.0);
    nh_.param("height_filter_max", height_filter_max_, 1.0);
    nh_.param("width_filter_min", width_filter_min_, -3.0);
    nh_.param("width_filter_max", width_filter_max_, 3.0);
    nh_.param("dis_filter_min", dis_filter_min_, 0.0);
    nh_.param("dis_filter_max", dis_filter_max_, 20.0);
    nh_.param("imu_fusion_weight", imu_fusion_weight_, 0.98);
    
    nh_.param("enable_plane_visualization", enable_plane_visualization_, true);
    nh_.param("plane_grid_size", plane_grid_size_, 15);
    nh_.param("plane_transparency", plane_transparency_, 0.3);
}

void LidarPoseHeightCalculator::imuCallback(const sensor_msgs::Imu::ConstPtr& msg)
{
    current_orientation_.x() = msg->orientation.x;
    current_orientation_.y() = msg->orientation.y;
    current_orientation_.z() = msg->orientation.z;
    current_orientation_.w() = msg->orientation.w;
    
    if (current_orientation_.norm() > 0.1) {
        current_orientation_.normalize();
        imu_initialized_ = true;
    }
}

void LidarPoseHeightCalculator::pointcloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    try {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);
        
        if (cloud->empty()) {
            ROS_WARN_THROTTLE(5.0, "Received empty point cloud");
            return;
        }
        
        ROS_DEBUG("Processing point cloud with %lu points", cloud->size());
        
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud = preprocessPointCloud(cloud);
        
        if (filtered_cloud->empty()) {
            ROS_WARN_THROTTLE(5.0, "No points after filtering");
            return;
        }
        
        // 地面分割
        pcl::PointCloud<pcl::PointXYZ>::Ptr ground_cloud;
        pcl::ModelCoefficients::Ptr ground_coefficients;
        segmentGround(filtered_cloud, ground_cloud, ground_coefficients);
        
        if (!ground_coefficients || ground_coefficients->values.size() < 4) {
            ROS_WARN_THROTTLE(5.0, "Failed to find ground plane");
            return;
        }
        
        // 计算高度和姿态
        double height = calculateHeight(ground_coefficients);
        Eigen::Matrix3d rotation = calculateAttitudeFromGround(ground_coefficients);
        
        // 如果有IMU数据，进行融合
        if (imu_initialized_) {
            rotation = fuseWithIMU(rotation);
        }
        
        // 发布结果
        publishPose(msg->header, height, rotation);
        publishGroundCloud(msg->header, ground_cloud);
        
        // 如果启用平面可视化则发布平面标记
        if (enable_plane_visualization_) {
            publishPlaneMarker(msg->header, ground_coefficients, ground_cloud);
        }
        
        // 保存当前点云用于下一帧配准
        *previous_cloud_ = *filtered_cloud;
        
    } catch (const std::exception& e) {
        ROS_ERROR("Error processing point cloud: %s", e.what());
    }
}

pcl::PointCloud<pcl::PointXYZ>::Ptr LidarPoseHeightCalculator::preprocessPointCloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
    voxel_filter.setInputCloud(cloud);
    voxel_filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel_filter.filter(*filtered_cloud);
    
    pcl::PassThrough<pcl::PointXYZ> pass_filter;
    pass_filter.setInputCloud(filtered_cloud);
    pass_filter.setFilterFieldName("z");
    pass_filter.setFilterLimits(height_filter_min_, height_filter_max_);
    pass_filter.filter(*filtered_cloud);
    
    pcl::PassThrough<pcl::PointXYZ> pass_filter1;
    pass_filter1.setInputCloud(filtered_cloud);
    pass_filter1.setFilterFieldName("y");
    pass_filter1.setFilterLimits(width_filter_min_, width_filter_max_);
    pass_filter1.filter(*filtered_cloud);
    
    pcl::PassThrough<pcl::PointXYZ> pass_filter2;
    pass_filter2.setInputCloud(filtered_cloud);
    pass_filter2.setFilterFieldName("x");
    pass_filter2.setFilterLimits(dis_filter_min_, dis_filter_max_);
    pass_filter2.filter(*filtered_cloud);
    
    ROS_DEBUG("Point cloud filtered: %lu -> %lu points", 
             cloud->size(), filtered_cloud->size());
    
    return filtered_cloud;
}

void LidarPoseHeightCalculator::segmentGround(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& ground_cloud,
    pcl::ModelCoefficients::Ptr& coefficients)
{
    ground_cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);
    coefficients.reset(new pcl::ModelCoefficients);
    
    // RANSAC平面分割
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(ground_distance_threshold_);
    seg.setMaxIterations(max_iterations_);
    
    // 设置轴约束，地面法向量应该接近垂直方向
    Eigen::Vector3f axis(0, 0, 1);  // z轴
    seg.setAxis(axis);
    seg.setEpsAngle(ground_angle_threshold_ * M_PI / 180.0);
    
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);
    
    if (inliers->indices.empty()) {
        ROS_WARN_THROTTLE(5.0, "No ground plane found");
        return;
    }
    
    ROS_DEBUG("Ground segmentation found %lu inliers", inliers->indices.size());
    
    // 打印平面信息
    double a = coefficients->values[0];
    double b = coefficients->values[1]; 
    double c = coefficients->values[2];
    double d = coefficients->values[3];
    
    double norm = std::sqrt(a*a + b*b + c*c);
    ROS_INFO_THROTTLE(2.0, "Ground plane: %.3fx + %.3fy + %.3fz + %.3f = 0", a, b, c, d);
    ROS_INFO_THROTTLE(2.0, "Normal vector: [%.3f, %.3f, %.3f], norm: %.3f", a/norm, b/norm, c/norm, norm);
    
    // 计算平面与各坐标轴的夹角
    Eigen::Vector3d normal(a/norm, b/norm, c/norm);
    Eigen::Vector3d x_axis(1, 0, 0);
    Eigen::Vector3d y_axis(0, 1, 0);
    Eigen::Vector3d z_axis(0, 0, 1);
    
    double angle_x = std::acos(std::abs(normal.dot(x_axis))) * 180.0 / M_PI;
    double angle_y = std::acos(std::abs(normal.dot(y_axis))) * 180.0 / M_PI;
    double angle_z = std::acos(std::abs(normal.dot(z_axis))) * 180.0 / M_PI;
    
    ROS_INFO_THROTTLE(2.0, "Plane angles with axes - X: %.1f, Y: %.1f, Z: %.1f", 
                        angle_x, angle_y, angle_z);
    
    // 提取地面点
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(false);
    extract.filter(*ground_cloud);
}

double LidarPoseHeightCalculator::calculateHeight(
    const pcl::ModelCoefficients::Ptr& coefficients)
{
    if (!coefficients || coefficients->values.size() < 4) {
        return 0.0;
    }
    
    // 平面方程: ax + by + cz + d = 0
    // 雷达原点(0,0,0)到平面的距离: |d| / sqrt(a^2 + b^2 + c^2)
    double a = coefficients->values[0];
    double b = coefficients->values[1];
    double c = coefficients->values[2];
    double d = coefficients->values[3];
    
    double norm = std::sqrt(a*a + b*b + c*c);
    if (norm < 1e-6) {
        ROS_WARN("Invalid plane coefficients");
        return 0.0;
    }
    
    double distance = std::abs(d) / norm;
    
    // 如果法向量指向下方，说明雷达在地面上方
    if (c < 0) {
        return distance;
    } else {
        return -distance;  // 雷达在地面下方（异常情况）
    }
}

Eigen::Matrix3d LidarPoseHeightCalculator::calculateAttitudeFromGround(
    const pcl::ModelCoefficients::Ptr& coefficients)
{
    if (!coefficients || coefficients->values.size() < 4) {
        return Eigen::Matrix3d::Identity();
    }
    
    // 地面法向量
    Eigen::Vector3d ground_normal(
        coefficients->values[0],
        coefficients->values[1], 
        coefficients->values[2]
    );
    
    double norm = ground_normal.norm();
    if (norm < 1e-6) {
        ROS_WARN("Invalid ground normal vector");
        return Eigen::Matrix3d::Identity();
    }
    
    ground_normal.normalize();
    
    // 确保法向量指向上方
    if (ground_normal.z() < 0) {
        ground_normal = -ground_normal;
    }
    
    // 计算雷达相对于地面的旋转
    // 理想情况下，z轴应该与地面法向量平行
    Eigen::Vector3d z_axis(0, 0, 1);
    
    // 使用Rodrigues旋转公式计算旋转矩阵
    Eigen::Vector3d rotation_axis = z_axis.cross(ground_normal);
    double rotation_angle = std::acos(std::max(-1.0, std::min(1.0, z_axis.dot(ground_normal))));
    
    if (rotation_axis.norm() < 1e-6) {
        // 法向量已经和z轴平行
        return Eigen::Matrix3d::Identity();
    }
    
    rotation_axis.normalize();
    
    // 使用角轴表示法创建旋转矩阵
    Eigen::AngleAxisd angle_axis(rotation_angle, rotation_axis);
    return angle_axis.toRotationMatrix();
}

Eigen::Matrix3d LidarPoseHeightCalculator::fuseWithIMU(
    const Eigen::Matrix3d& lidar_rotation)
{
    if (!imu_initialized_) {
        return lidar_rotation;
    }
    
    // 使用互补滤波融合IMU和激光雷达姿态
    Eigen::Matrix3d imu_rotation = current_orientation_.toRotationMatrix();
    
    // 转换为四元数进行插值
    Eigen::Quaterniond lidar_quat(lidar_rotation);
    Eigen::Quaterniond imu_quat = current_orientation_;
    
    // 球面线性插值 (SLERP)
    Eigen::Quaterniond fused_quat = imu_quat.slerp(1.0 - imu_fusion_weight_, lidar_quat);
    fused_quat.normalize();
    
    return fused_quat.toRotationMatrix();
}

void LidarPoseHeightCalculator::publishPose(
    const std_msgs::Header& header, 
    double height, 
    const Eigen::Matrix3d& rotation)
{
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header = header;
    pose_msg.header.frame_id = "base_link";
    
    // 位置（高度）
    pose_msg.pose.position.x = 0.0;
    pose_msg.pose.position.y = 0.0;
    pose_msg.pose.position.z = height;
    
    // 姿态
    Eigen::Quaterniond quat(rotation);
    quat.normalize();
    pose_msg.pose.orientation.x = quat.x();
    pose_msg.pose.orientation.y = quat.y();
    pose_msg.pose.orientation.z = quat.z();
    pose_msg.pose.orientation.w = quat.w();
    
    pose_pub_.publish(pose_msg);
    
    // 发布TF变换
    geometry_msgs::TransformStamped transform_stamped;
    transform_stamped.header = header;
    transform_stamped.header.frame_id = "livox_frame";
    transform_stamped.child_frame_id = "base_link";
    
    transform_stamped.transform.translation.x = 0.0;
    transform_stamped.transform.translation.y = 0.0;
    transform_stamped.transform.translation.z = height;
    transform_stamped.transform.rotation = pose_msg.pose.orientation;
    
    tf_broadcaster_.sendTransform(transform_stamped);
    
    // 提取并打印欧拉角
    double roll, pitch, yaw;
    getEulerAngles(rotation, roll, pitch, yaw);
    
    std_msgs::Float32 pitch_msg;
    pitch_msg.data = (float)(pitch * 180.0 / M_PI);
    lidar_pitch_pub_.publish(pitch_msg);

    ROS_INFO_THROTTLE(1.0, "Height: %.3f m, Roll: %.1f, Pitch: %.1f, Yaw: %.1f", 
                     height, roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI);
}

void LidarPoseHeightCalculator::publishGroundCloud(
    const std_msgs::Header& header,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& ground_cloud)
{
    if (!ground_cloud || ground_cloud->empty()) {
        return;
    }
    
    sensor_msgs::PointCloud2 ground_msg;
    pcl::toROSMsg(*ground_cloud, ground_msg);
    ground_msg.header = header;
    ground_cloud_pub_.publish(ground_msg);
}

void LidarPoseHeightCalculator::publishPlaneMarker(
    const std_msgs::Header& header,
    const pcl::ModelCoefficients::Ptr& coefficients,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& ground_cloud)
{
    if (!coefficients || coefficients->values.size() < 4 || !ground_cloud || ground_cloud->empty()) {
        return;
    }
    
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.header.frame_id = header.frame_id;
    marker.ns = "ground_plane";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::TRIANGLE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.color.a = plane_transparency_;
    
    marker.scale.x = 1.0;
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;
    
    // ax + by + cz + d = 0
    double a = coefficients->values[0];
    double b = coefficients->values[1];
    double c = coefficients->values[2];
    double d = coefficients->values[3];
    
    double norm = std::sqrt(a*a + b*b + c*c);
    if (norm < 1e-6) {
        ROS_WARN("Invalid plane coefficients, norm too small: %f", norm);
        return;
    }
    
    a /= norm;
    b /= norm;
    c /= norm;
    d /= norm;
    
    ROS_DEBUG("Plane equation: %.3fx + %.3fy + %.3fz + %.3f = 0", a, b, c, d);
    
    float min_x = std::numeric_limits<float>::max();
    float max_x = std::numeric_limits<float>::lowest();
    float min_y = std::numeric_limits<float>::max();
    float max_y = std::numeric_limits<float>::lowest();
    
    for (const auto& point : ground_cloud->points) {
        if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
            min_x = std::min(min_x, point.x);
            max_x = std::max(max_x, point.x);
            min_y = std::min(min_y, point.y);
            max_y = std::max(max_y, point.y);
        }
    }
    
    if (min_x >= max_x || min_y >= max_y) {
        ROS_WARN("Invalid ground cloud bounds: x[%.2f, %.2f], y[%.2f, %.2f]", min_x, max_x, min_y, max_y);
        return;
    }
    
    // 扩展边界
    float margin = std::max((max_x - min_x) * 0.1f, 0.5f);  // 10%边界或至少0.5m
    min_x -= margin;
    max_x += margin;
    min_y -= margin;
    max_y += margin;
    
    ROS_DEBUG("Plane bounds: x[%.2f, %.2f], y[%.2f, %.2f]", min_x, max_x, min_y, max_y);
    
    // 检查c系数，确保可以求解z
    if (std::abs(c) < 1e-3) {
        ROS_WARN("Plane is nearly vertical (c=%.6f), cannot visualize as z-function", c);
        return;
    }
    
    // 创建网格点
    int grid_size = plane_grid_size_;  // 使用配置的网格密度
    float x_step = (max_x - min_x) / grid_size;
    float y_step = (max_y - min_y) / grid_size;
    
    // 生成三角形网格
    for (int i = 0; i < grid_size; ++i) {
        for (int j = 0; j < grid_size; ++j) {
            float x1 = min_x + i * x_step;
            float y1 = min_y + j * y_step;
            float x2 = min_x + (i + 1) * x_step;
            float y2 = min_y + (j + 1) * y_step;
            
            // 根据平面方程计算z坐标: z = -(ax + by + d) / c
            float z1 = -(a * x1 + b * y1 + d) / c;
            float z2 = -(a * x2 + b * y1 + d) / c;
            float z3 = -(a * x1 + b * y2 + d) / c;
            float z4 = -(a * x2 + b * y2 + d) / c;
            
            // 检查z值的合理性（防止异常值）
            std::vector<float> z_values = {z1, z2, z3, z4};
            bool valid = true;
            for (float z : z_values) {
                if (!std::isfinite(z) || std::abs(z) > 50.0) {  // 限制z值在合理范围内
                    valid = false;
                    break;
                }
            }
            
            if (!valid) continue;
            
            // 第一个三角形 (x1,y1,z1) -> (x2,y1,z2) -> (x1,y2,z3)
            geometry_msgs::Point p1, p2, p3;
            p1.x = x1; p1.y = y1; p1.z = z1;
            p2.x = x2; p2.y = y1; p2.z = z2;
            p3.x = x1; p3.y = y2; p3.z = z3;
            
            marker.points.push_back(p1);
            marker.points.push_back(p2);
            marker.points.push_back(p3);
            
            // 第二个三角形 (x2,y1,z2) -> (x2,y2,z4) -> (x1,y2,z3)
            geometry_msgs::Point p4, p5, p6;
            p4.x = x2; p4.y = y1; p4.z = z2;
            p5.x = x2; p5.y = y2; p5.z = z4;
            p6.x = x1; p6.y = y2; p6.z = z3;
            
            marker.points.push_back(p4);
            marker.points.push_back(p5);
            marker.points.push_back(p6);
        }
    }
    
    if (marker.points.empty()) {
        ROS_WARN("No valid triangles generated for plane visualization");
        return;
    }
    
    ROS_DEBUG("Generated %lu triangle vertices for plane visualization", marker.points.size());
    plane_marker_pub_.publish(marker);
    
    // 发布平面方程文本标记
    visualization_msgs::Marker text_marker;
    text_marker.header = header;
    text_marker.header.frame_id = header.frame_id;
    text_marker.ns = "plane_equation";
    text_marker.id = 1;
    text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text_marker.action = visualization_msgs::Marker::ADD;
    
    // 计算平面中心点用于显示文本
    float center_x = (min_x + max_x) / 2.0f;
    float center_y = (min_y + max_y) / 2.0f;
    float center_z = -(a * center_x + b * center_y + d) / c;
    
    text_marker.pose.position.x = center_x;
    text_marker.pose.position.y = center_y;
    text_marker.pose.position.z = center_z + 0.5; // 稍微抬高显示
    text_marker.pose.orientation.w = 1.0;
    
    text_marker.scale.z = 0.3;
    text_marker.color.r = 1.0;
    text_marker.color.g = 1.0;
    text_marker.color.b = 1.0;
    text_marker.color.a = 1.0;
    
    std::stringstream ss;
    ss << std::fixed << std::setprecision(3);
    ss << "Ground Plane\n";
    ss << a << "x + " << b << "y + " << c << "z + " << d << " = 0\n";
    ss << "Height: " << std::abs(d) << "m\n";
    ss << "Tilt: " << std::acos(std::abs(c)) * 180.0 / M_PI << "°";
    text_marker.text = ss.str();
    
    plane_marker_pub_.publish(text_marker);
    
    ROS_DEBUG("Published plane marker with %lu triangles and text at (%.2f, %.2f, %.2f)", 
             marker.points.size()/3, center_x, center_y, center_z);
}
void LidarPoseHeightCalculator::getEulerAngles(
    const Eigen::Matrix3d& rotation,
    double& roll, double& pitch, double& yaw)
{
    // ZYX欧拉角提取
    pitch = std::asin(-rotation(2, 0));
    
    if (std::cos(pitch) > 1e-6) {
        roll = std::atan2(rotation(2, 1), rotation(2, 2));
        yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    } else {
        // Gimbal lock情况
        roll = 0.0;
        yaw = std::atan2(-rotation(0, 1), rotation(1, 1));
    }
}
