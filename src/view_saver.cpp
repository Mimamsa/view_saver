

#define BOOST_BIND_NO_PLACEHOLDERS

#include <memory>
#include "iostream"
#include <string>
#include <stdio.h>
#include <iterator>
#include <algorithm>
#include <sstream>
#include <cmath>
#include <fstream>

#include "view_saver/view_saver_node.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <opencv2/imgcodecs.hpp>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/quaternion.hpp>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/header.hpp"
#include "yaml-cpp/yaml.h"


using std::placeholders::_1;
using std::placeholders::_2;

ViewSaver::ViewSaver(const rclcpp::NodeOptions& options) : Node("view_saver", options) 
{
    // Create subscriptions
    declare_parameter<std::string>("topic_pointcloud_in", "/camera/depth_registered/points");
    declare_parameter<std::string>("topic_rgb_image_in", "/camera/color/image_raw");
    declare_parameter<std::string>("topic_joints_in", "/joint_states");
    declare_parameter<std::string>("topic_tcp_pose_in", "/tcp_pose_broadcaster/pose");
    declare_parameter<std::string>("hand_eye_calib_file", "");

    param_topic_pointcloud_in = get_parameter("topic_pointcloud_in").as_string();
    param_topic_rgb_image_in = get_parameter("topic_rgb_image_in").as_string();
    param_topic_joints_in = get_parameter("topic_joints_in").as_string();
    param_topic_tcp_pose_in = get_parameter("topic_tcp_pose_in").as_string();
    param_hand_eye_calib_file = get_parameter("hand_eye_calib_file").as_string();

    // Check if topics exist
    //check_topic_publisher(param_topic_pointcloud_in);
    //check_topic_publisher(param_topic_rgb_image_in);
    //check_topic_publisher(param_topic_joints_in);
    //check_topic_publisher(param_topic_tcp_pose_in);

    pointcloud_subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        param_topic_pointcloud_in, 10, std::bind(&ViewSaver::update_colored_pcd, this, _1));

    rgb_image_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
        param_topic_rgb_image_in, 10, std::bind(&ViewSaver::update_rgb_image, this, _1));

    joints_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
        param_topic_joints_in, 10, std::bind(&ViewSaver::update_joints, this, _1));

    tcp_pose_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        param_topic_tcp_pose_in, 10, std::bind(&ViewSaver::update_tcp_pose, this, _1));

    // Create services
    capture_point_service_ = this->create_service<std_srvs::srv::Trigger>(
        "/multiview_saver/capture_point", std::bind(&ViewSaver::capture_point_service_callback, this, _1, _2));

    restart_count_service_ = this->create_service<std_srvs::srv::Trigger>(
        "/multiview_saver/restart_count", std::bind(&ViewSaver::restart_count_service_callback, this, _1, _2));

    // Initialize attributes
    num_saved = 1;
    num_points = 0;
    colored_pcd = pcl::make_shared<pcl::PCLPointCloud2>();
    joints.reserve(6);
    tcp_pose.insert(std::pair<std::string, double>("euler_x", 0.0));
    tcp_pose.insert(std::pair<std::string, double>("euler_y", 0.0));
    tcp_pose.insert(std::pair<std::string, double>("euler_x", 0.0));
    tcp_pose.insert(std::pair<std::string, double>("x", 0.0));
    tcp_pose.insert(std::pair<std::string, double>("y", 0.0));
    tcp_pose.insert(std::pair<std::string, double>("z", 0.0));
    std::copy(tcp_pose.begin(), tcp_pose.end(), std::inserter(camera_pose, camera_pose.end())); 

    // Get hand-eye calibration result from file
    cfg = YAML::LoadFile(param_hand_eye_calib_file);

    // Set hand-eye calibration result
    tx_cam2tcp = get_tx_from_cfg(cfg["R_cam2tcp"], cfg["t_cam2tcp"]);
    tx_cam2base = get_tx_from_cfg(cfg["R_cam2base"], cfg["t_cam2base"]);

    //std::cout << "tx_cam2tcp\n" << tx_cam2tcp << std::endl;
    //std::cout << "tx_cam2base\n" << tx_cam2base << std::endl;
}


void ViewSaver::update_colored_pcd(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    // Check if message empty
    if (msg->data.empty()) {
        RCLCPP_WARN(this->get_logger(), "Message of RGB registered point cloud is empty.");
        return;
    }

    num_points = msg->width;
    RCLCPP_INFO(this->get_logger(), "The number of points in the input pointcloud is %i.", num_points);

    // ROS2 Pointcloud2 to PCL Pointcloud2
    pcl_conversions::toPCL(*msg, *colored_pcd);
}


void ViewSaver::update_rgb_image(const sensor_msgs::msg::Image::SharedPtr msg)
{
    // Check if message empty
    if (msg->data.empty()) {
        RCLCPP_WARN(this->get_logger(), "Message of RGB image is empty.");
        return;
    }

    // Convert ROS image message to OpenCV Mat
    img_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
}


void ViewSaver::update_joints(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // Check if message empty
    if (msg->position.empty()) {
        RCLCPP_WARN(this->get_logger(), "Message of robotarm's joints is empty.");
        return;
    }

    std::vector<std::string> joint_order = {
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
        "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
    std::map<std::string, double> joint_map;

    // Construct map (joint name -> joint value)
    for (size_t i = 0; i < msg->position.size(); ++i) {
        joint_map.insert(std::pair<std::string, double>(msg->name[i], msg->position[i]));
    }

    // Assign `joints` according to `joint_order`    
    for (size_t i = 0; i < joint_order.size(); ++i) {
        std::string key = joint_order[i];
        joints[i] = round_to_5d(joint_map[key]);  // radian
    }

    // Print result
    std::string res = "Joints: " + std::to_string(joints[0]) + 
        ", " + std::to_string(joints[1]) + ", " + std::to_string(joints[2]) +
        ", " + std::to_string(joints[3]) + ", " + std::to_string(joints[4]) +
        ", " + std::to_string(joints[5]);
    RCLCPP_DEBUG(this->get_logger(), res.c_str());
}


void ViewSaver::update_tcp_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    // Check if message empty
    if (msg->header.frame_id.empty()) {
        RCLCPP_WARN(this->get_logger(), "Message of Robotarm's TCP pose is empty.");
        return;
    }

    // Get translation of TCP
    Eigen::Vector3d tvec_tcp(
        round_to_5d(msg->pose.position.x),
        round_to_5d(msg->pose.position.y),
        round_to_5d(msg->pose.position.z)
    );
    tcp_pose["x"] = tvec_tcp(0);
    tcp_pose["y"] = tvec_tcp(1);
    tcp_pose["z"] = tvec_tcp(2);

    // Get orientation of TCP
    Eigen::Quaterniond q(
        msg->pose.orientation.w,
        msg->pose.orientation.x,
        msg->pose.orientation.y,
        msg->pose.orientation.z
    );
    Eigen::Matrix3d rmat_tcp = q.toRotationMatrix();

    // Get orientation (RPY) of TCP pose
    Eigen::Vector3d euler_tcp = rmat_tcp.eulerAngles(0, 1, 2);
    tcp_pose["euler_x"] = round_to_5d(radians_to_degrees(euler_tcp(0)));
    tcp_pose["euler_y"] = round_to_5d(radians_to_degrees(euler_tcp(1)));
    tcp_pose["euler_z"] = round_to_5d(radians_to_degrees(euler_tcp(2)));

    // Debug: Print TCP pose
    std::string res;
    res = "TCP translation: " + std::to_string(tcp_pose["x"]) + ", " +
        std::to_string(tcp_pose["y"]) + ", " +
        std::to_string(tcp_pose["z"]);
    RCLCPP_DEBUG(this->get_logger(), res.c_str());

    res = "TCP orientation: " + std::to_string(tcp_pose["euler_x"]) + ", " +
        std::to_string(tcp_pose["euler_y"]) + ", " +
        std::to_string(tcp_pose["euler_z"]);
    RCLCPP_DEBUG(this->get_logger(), res.c_str());

    // Get camera pose
    Eigen::Matrix4d tx_tcp = Eigen::Matrix4d::Identity();  // base_T_tcp: TCP to base
    tx_tcp.block<3, 3>(0, 0) = rmat_tcp;
    tx_tcp.block<3, 1>(0, 3) = tvec_tcp;
    Eigen::MatrixXd tx_cam = tx_tcp * tx_cam2tcp;  // base_T_cam = base_T_tcp * tcp_T_cam
    
    // Debug
    //std::cout << "tx_tcp:\n" << tx_tcp << std::endl;
    //std::cout << "tx_cam:\n" << tx_cam << std::endl;
    //std::cout << "tx_cam2tcp:\n" << tx_cam2tcp << std::endl;

    // Get camera pose (translation and RPY)
    camera_pose = get_pose_from_homomat(tx_cam);

    // Debug: Print camera pose
    res = "Camera translation: " + std::to_string(camera_pose["x"]) + ", " +
        std::to_string(camera_pose["y"]) + ", " +
        std::to_string(camera_pose["z"]);
    RCLCPP_DEBUG(this->get_logger(), res.c_str());

    res = "Camera orientation: " + std::to_string(camera_pose["euler_x"]) + ", " +
        std::to_string(camera_pose["euler_y"]) + ", " +
        std::to_string(camera_pose["euler_z"]);
    RCLCPP_DEBUG(this->get_logger(), res.c_str());
}


void ViewSaver::capture_point_service_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    // Silence unused parameter warning
    (void) request;

    // Format message string
    std::string res = "Saved pointcloud file.";

    // Save pointcloud to file
    std::string filename = "pcd_" + std::to_string(num_saved) + ".pcd";
    pcl::io::savePCDFile(filename.c_str(), *colored_pcd);

    // Save RGB image
    filename = "rgb_img_" + std::to_string(num_saved) + ".png";
    cv::imwrite(filename, img_ptr->image);

    // Save robot state
    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "camera" << YAML::Value << camera_pose;
    out << YAML::Key << "tcp" << YAML::Value << tcp_pose;
    out << YAML::Key << "joints" << YAML::Value;
    out << YAML::BeginSeq << joints[0] << joints[1] << joints[2] << joints[3] << joints[4] << joints[5] << YAML::EndSeq;
    out << YAML::EndMap;
    //std::cout << "The output YAML:\n" << out.c_str() << std::endl;

    filename = "robot_state_" + std::to_string(num_saved) + ".yaml";
    std::ofstream fout(filename);
    fout << out.c_str();
    fout.close();

    // Increase `num_saved`
    num_saved++;

    // Set response
    response->success = true;
    response->message = res.c_str();
    RCLCPP_INFO(this->get_logger(), res.c_str());
}


void ViewSaver::restart_count_service_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    // Silence unused parameter warning
    (void) request;

    // Format message string
    std::stringstream res_stream;
    res_stream << "Restart save count: " << num_saved << " -> 1";
    std::string res = res_stream.str();

    // Reset `num_saved` to 1
    num_saved = 1;

    // Set response
    response->success = true;
    response->message = res.c_str();
    RCLCPP_INFO(this->get_logger(), res.c_str());
}


void ViewSaver::check_topic_publisher(std::string topic_name)
{
    size_t num_publishers = this->count_publishers(topic_name.c_str());
    std::string res;
    switch (num_publishers) {
        case 0:
            res = "Topic: " + topic_name + ", no publisher.";
            RCLCPP_WARN(this->get_logger(), res.c_str());
            break;
        case 1:
            res = "Topic: " + topic_name + " exists 1 publisher.";
            RCLCPP_INFO(this->get_logger(), res.c_str());
            break;
        default:
            res = "Topic: " + topic_name + " is publishing by more than 1 nodes.";
            RCLCPP_WARN(this->get_logger(), res.c_str());
            break;
    }
}


double radians_to_degrees(double radians)
{
    return radians * (180.0 / M_PI);
}

double round_to_5d(double value)
{
    double precision = 1e-5;
    return std::round(value / precision) * precision;
}

Eigen::Matrix<double, 3, 3, Eigen::RowMajor> get_rmat_from_cfg(YAML::Node node)
{
    // Ref: https://gist.github.com/gauxonz/24b5a4b2ed34f61fdb2c3f98c29baa6d
    std::vector<double> placehoder = node.as<std::vector<double>>();
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> rmat(placehoder.data());
    return rmat;
}

Eigen::Vector3d get_tvec_from_cfg(YAML::Node node)
{
    // Ref: https://gist.github.com/gauxonz/24b5a4b2ed34f61fdb2c3f98c29baa6d
    std::vector<double> placehoder = node.as<std::vector<double>>();
    Eigen::Vector3d tvec(placehoder.data());
    return tvec;
}

Eigen::Matrix4d get_tx_from_cfg(YAML::Node rot, YAML::Node offset)
{
    Eigen::Matrix4d tx = Eigen::Matrix4d::Identity();
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> rmat = get_rmat_from_cfg(rot);
    Eigen::Vector3d tvec = get_tvec_from_cfg(offset);

    tx.block<3, 3>(0, 0) = rmat;
    tx.block<3, 1>(0, 3) = tvec;
    return tx;
}


std::map<std::string, double> get_pose_from_homomat(Eigen::Matrix4d tx)
{
    std::map<std::string, double> pose;

    pose["x"] = round_to_5d(tx(0, 3));
    pose["y"] = round_to_5d(tx(1, 3));
    pose["z"] = round_to_5d(tx(2, 3));

    Eigen::Vector3d euler = tx.block<3, 3>(0, 0).eulerAngles(0, 1, 2);
    pose["euler_x"] = round_to_5d(radians_to_degrees(euler(0)));
    pose["euler_y"] = round_to_5d(radians_to_degrees(euler(1)));
    pose["euler_z"] = round_to_5d(radians_to_degrees(euler(2)));
    
    return pose;
}
