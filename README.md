# Multiview Saver

This ROS2 node subscribes data from a RGBD camera and a robot arm periodically, and saves data to files if request received.

The node subscribes messages the following topics:
1. "/camera/color/image_raw" (sensor_msgs/msg/Image)
2. "/camera/depth_registered/points" (sensor_msgs/msg/PointCloud2)
3. "/tcp_pose_broadcaster/pose" (geometry_msgs/msg/PoseStamped)
4. "/joint_states" (sensor_msgs/msg/JointState)


## Dependencies

This ROS2 node cooperates with the following tools:
1. [Universal Robots ROS2 Driver (humble branch) - github.com](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/humble)
2. [OrbbecSDK ROS2 (v2-main branch) - github.com](https://github.com/orbbec/OrbbecSDK_ROS2/tree/v2-main)


## Environment

- Ubuntu 22.04
- Python 3.10
- ROS2 Humble
- g++ (Ubuntu 11.4.0-1ubuntu1~22.04) 11.4.0
- cmake 3.22.1


### C++ packages installation

rclcpp
std_msgs
std_srvs
sensor_msgs
tf2
pcl_conversions
PCL 1.12
yaml-cpp
OpenCV
cv_bridge
Eigen3 3.3


## Build

### 1. Create directories

For my example, all ROS2 package are in ```~/ros2_ws/src``` directory.

```
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Mimamsa/view_saver
```

### 2. Build individual package

```
cd ~/ros2_ws
colcon build --packages-select view_saver --cmake-args -DCMAKE_BUILD_TYPE=Release
```


## Usage

### Launch node

Run the node by launch file
```
ros2 launch view_saver view_saver.launch.py \
topic_pointcloud_in:=/camera/depth_registered/points \
topic_rgb_image_in:=/camera/color/image_raw \
topic_joints_in:=/joint_states \
topic_tcp_pose_in:=/tcp_pose_broadcaster/pose \
hand_eye_calib_file:=`ros2 pkg prefix view_saver`/share/view_saver/cfg/hand_eye_calib_result.yaml
```

Run the node by ros2 run
```
ros2 run view_saver view_saver_node \
--ros-args \
--log-level info \
-p topic_pointcloud_in:=/camera/depth_registered/points \
-p topic_rgb_image_in:=/camera/color/image_raw \
-p topic_joints_in:=/joint_states \
-p topic_tcp_pose_in:=/tcp_pose_broadcaster/pose \
-p hand_eye_calib_file:=`ros2 pkg prefix view_saver`/share/view_saver/cfg/hand_eye_calib_result.yaml
```


### Save data of the view

This will trigger the node to save:
1. RGB image (rgb_img_{save_count}.png)
2. Robot states (robot_state_{save_count}.yaml)
3. Colored point clouds (pcd_{save_count}.glb)

The files will be saved to the working directory where the node launched.

```
ros2 service call /multiview_saver/capture_point std_srvs/srv/Trigger {}
```


### Restart save count

This will trigger the node to reset ```save_count``` to 1. This effects the file name to be used in the next data saving.
```
ros2 service call /multiview_saver/restart_count std_srvs/srv/Trigger {}
```


## Information

- Author: Yu-Hsien Mike Chen
- Latest update: 2025/8/8

