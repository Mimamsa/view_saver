#ifndef VIEW_SAVER__VIEW_SAVER_NODE_HPP_
#define VIEW_SAVER__VIEW_SAVER_NODE_HPP_

#include <pcl/PCLPointCloud2.h>
#include <opencv2/imgcodecs.hpp>
#include <cv_bridge/cv_bridge.h>
#include <Eigen/Dense>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "yaml-cpp/yaml.h"


class ViewSaver : public rclcpp::Node
{
    public:
        explicit ViewSaver(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
        ~ViewSaver() {};
    
    protected:
        void update_colored_pcd(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
        void update_rgb_image(const sensor_msgs::msg::Image::SharedPtr msg);
        void update_joints(const sensor_msgs::msg::JointState::SharedPtr msg);
        void update_tcp_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
        void capture_point_service_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response);
        void restart_count_service_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response);
        void check_topic_publisher(std::string topic_name);

        // ROS2 subscriber and related topic name
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_image_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_subscription_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pose_subscription_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_point_service_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr restart_count_service_;
        std::string param_topic_pointcloud_in;
        std::string param_topic_rgb_image_in;
        std::string param_topic_joints_in;
        std::string param_topic_tcp_pose_in;
        std::string param_hand_eye_calib_file;

    private:
        unsigned int num_saved;
        unsigned int num_points;
        pcl::PCLPointCloud2::Ptr colored_pcd;
        cv_bridge::CvImagePtr img_ptr;
        std::vector<double> joints;
        std::map<std::string, double> tcp_pose, camera_pose;  // 6-D pose
        Eigen::Matrix4d tx_cam2tcp, tx_cam2base;
        YAML::Node cfg;
};

double radians_to_degrees(double radians);
double round_to_5d(double value);

Eigen::Matrix<double, 3, 3, Eigen::RowMajor> get_rmat_from_cfg(YAML::Node node);
Eigen::Vector3d get_tvec_from_cfg(YAML::Node node);
Eigen::Matrix4d get_tx_from_cfg(YAML::Node rot, YAML::Node offset);

std::map<std::string, double> get_pose_from_homomat(Eigen::Matrix4d tx);

#endif  //VIEW_SAVER__VIEW_SAVER_NODE_HPP_
