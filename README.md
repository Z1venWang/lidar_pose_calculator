### 发布话题
- `~/lidar_pose` (geometry_msgs/PoseStamped) - 计算得到的位姿
- `~/ground_cloud`# 激光雷达姿态与高度计算器

基于ROS的激光雷达姿态和相对地面高度自主计算系统，使用PCL点云处理库实现地面检测和姿态估计。

## 功能特性

- **地面自动检测**：使用RANSAC算法进行平面分割
- **姿态计算**：基于地面法向量计算Roll/Pitch/Yaw角度
- **高度估计**：计算激光雷达相对地面的实时高度
- **传感器融合**：可选的IMU数据融合提高精度
- **实时处理**：优化的点云预处理和滤波算法

## 项目结构

```
lidar_pose_calculator/
├── CMakeLists.txt                  # CMake构建文件
├── package.xml                     # ROS包配置文件
├── README.md                       # 项目说明文档
├── include/
│   └── LidarPoseHeightCalculator.h # 头文件
├── src/
│   ├── main.cpp                    # 主程序入口
│   └── LidarPoseHeightCalculator.cpp # 实现文件
├── launch/
│   └── lidar_pose_calculator.launch # 启动文件
└── config/
    ├── params.yaml                 # 参数配置文件
    └── visualization.rviz          # RViz配置文件
```

## 依赖要求

### 系统依赖
```bash
# Ubuntu 18.04/20.04
sudo apt-get update
sudo apt-get install -y \
    libpcl-dev \
    libeigen3-dev \
    ros-${ROS_DISTRO}-pcl-ros \
    ros-${ROS_DISTRO}-pcl-conversions \
    ros-${ROS_DISTRO}-tf2-geometry-msgs
```

### ROS包依赖
- roscpp
- sensor_msgs  
- geometry_msgs
- tf2/tf2_ros
- pcl_ros/pcl_conversions

## 编译安装

1. **创建工作空间**（如果没有）
```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
```

2. **克隆或创建包**
```bash
# 方法1：如果是git仓库
git clone <repository_url> lidar_pose_calculator

# 方法2：手动创建
mkdir lidar_pose_calculator
# 然后复制所有源文件到相应目录
```

3. **编译**
```bash
cd ~/catkin_ws
catkin_make
# 或使用catkin build
catkin build lidar_pose_calculator
```

4. **配置环境**
```bash
source ~/catkin_ws/devel/setup.bash
# 建议添加到 ~/.bashrc
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
```

## 使用方法

### 基本运行

```bash
# 启动节点（包含平面可视化）
roslaunch lidar_pose_calculator lidar_pose_calculator.launch

# 或直接运行节点
rosrun lidar_pose_calculator lidar_pose_height_calculator
```

### 自定义话题

```bash
# 指定点云和IMU话题
roslaunch lidar_pose_calculator lidar_pose_calculator.launch \
    pointcloud_topic:="/your_pointcloud_topic" \
    imu_topic:="/your_imu_topic"
```

### 参数调整

编辑 `config/params.yaml` 文件：

```yaml
lidar_pose_height_calculator:
  # 地面分割参数
  ground_distance_threshold: 0.1    # 调小提高精度，调大增强鲁棒性
  ground_angle_threshold: 10.0      # 地面法向量允许偏差角度
  
  # 点云处理参数  
  voxel_size: 0.1                   # 降采样尺寸，影响处理速度
  height_filter_min: -2.0           # 地面点高度范围
  height_filter_max: 1.0
  
  # 传感器融合
  imu_fusion_weight: 0.98           # IMU权重(0-1)
  
  # 可视化参数
  enable_plane_visualization: true   # 是否启用平面可视化
  plane_grid_size: 15               # 平面网格密度
  plane_transparency: 0.3           # 平面透明度
```

## 话题接口

### 订阅话题
- `/velodyne_points` (sensor_msgs/PointCloud2) - 激光雷达点云数据
- `/imu/data` (sensor_msgs/Imu) - IMU数据（可选）

### 发布话题
- `~/lidar_pose` (geometry_msgs/PoseStamped) - 计算得到的位姿
- `~/ground_cloud` (sensor_msgs/PointCloud2) - 检测到的地面点云
- `/tf` - base_link相对map的变换

## 可视化

使用RViz查看结果：

```bash
# 启动RViz
rosrun rviz rviz

# 添加显示项：
# 1. PoseStamped - 显示计算的位姿
# 2. PointCloud2 - 显示地面点云  
# 3. TF - 显示坐标变换
```

推荐的RViz配置：
- Fixed Frame: `map`
- 添加 `/lidar_pose_height_calculator/lidar_pose` 
- 添加 `/lidar_pose_height_calculator/ground_cloud`

## 算法原理

### 地面检测
1. **预处理**：体素滤波降采样 + 高度范围过滤
2. **分割**：RANSAC平面拟合，约束法向量接近垂直
3. **验证**：检查平面合理性和点数

### 姿态计算
1. **法向量提取**：从平面方程获取地面法向量
2. **旋转计算**：计算Z轴到法向量的旋转矩阵
3. **欧拉角转换**：提取Roll、Pitch、Yaw角

### 高度估计
使用点到平面距离公式：`h = |d| / √(a² + b² + c²)`

### 传感器融合
采用球面线性插值(SLERP)融合IMU和激光雷达姿态数据。

## 参数调优指南

### 不同激光雷达类型

**Velodyne VLP-16**:
```yaml
ground_distance_threshold: 0.15
voxel_size: 0.2
```

**Velodyne VLP-32C**:
```yaml  
ground_distance_threshold: 0.1
voxel_size: 0.1
```

**Livox Horizon**:
```yaml
ground_distance_threshold: 0.08
voxel_size: 0.05
```

### 环境适应

**平坦地面**：减小 `ground_distance_threshold`
**崎岖地形**：增大 `ground_angle_threshold`
**高密度点云**：增大 `voxel_size` 提高速度
**低密度点云**：减小 `voxel_size` 保持精度

## 故障排除

### 常见问题

1. **找不到地面平面**
   - 检查 `height_filter_min/max` 范围
   - 调整 `ground_distance_threshold`
   - 确认点云数据质量

2. **姿态计算不稳定**
   - 增大 `imu_fusion_weight` 依赖IMU
   - 调整 `ground_angle_threshold`
   - 检查地面平整度

3. **处理速度慢**
   - 增大 `voxel_size` 降采样
   - 缩小高度过滤范围
   - 减少 `max_iterations`

### 调试信息

```bash
# 查看详细调试信息
rosrun lidar_pose_calculator lidar_pose_height_calculator --ros-args --log-level debug

# 检查话题
rostopic list | grep lidar_pose
rostopic echo /lidar_pose_height_calculator/lidar_pose
```

## 开发指南

### 添加新功能

1. 在 `LidarPoseHeightCalculator.h` 中声明新函数
2. 在 `LidarPoseHeightCalculator.cpp` 中实现
3. 在 `config/params.yaml` 中添加相关参数
4. 更新文档

### 测试

```bash
# 使用rosbag测试
rosbag play your_test_data.bag

# 记录结果用于分析
rostopic echo -p /lidar_pose_height_calculator/lidar_pose > results.csv
```

## 许可证

MIT License

## 贡献

欢迎提交Issue和Pull Request来改进此项目。

## 参考资料

- [PCL官方文档](https://pointclouds.org/documentation/)
- [ROS tf2教程](http://wiki.ros.org/tf2)
- [Eigen3文档](https://eigen.tuxfamily.org/dox/)