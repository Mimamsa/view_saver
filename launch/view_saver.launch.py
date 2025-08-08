import launch

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():

    param_topic_pointcloud_in = DeclareLaunchArgument(
        "topic_pointcloud_in",
        default_value="/camera/depth_registered/points",
        description="Input topic of colored point cloud."
    )
    param_topic_rgb_image_in = DeclareLaunchArgument(
        "topic_rgb_image_in",
        default_value="/camera/color/image_raw",
        description="Input topic of RGB images."
    )
    param_topic_joints_in = DeclareLaunchArgument(
        "topic_joints_in",
        default_value="/joint_states",
        description="Input topic of robot arm joints."
    )
    param_topic_tcp_pose_in = DeclareLaunchArgument(
        "topic_tcp_pose_in",
        default_value="/tcp_pose_broadcaster/pose",
        description="Input topic of robot arm TCP pose."
    )
    param_hand_eye_calib_file = DeclareLaunchArgument(
        "hand_eye_calib_file",
        default_value="Input file of hand-eye calibration results",
        description=""
    )

    view_saver_node = Node(
            package='view_saver',
            executable='view_saver_node',
            name='view_saver',
            output='screen',
            ros_arguments=['--log-level', 'debug'],
            parameters=[
                {'topic_pointcloud_in': launch.substitutions.LaunchConfiguration('topic_pointcloud_in')},
                {'topic_rgb_image_in': launch.substitutions.LaunchConfiguration('topic_rgb_image_in')},
                {'topic_joints_in': launch.substitutions.LaunchConfiguration('topic_joints_in')},
                {'topic_tcp_pose_in': launch.substitutions.LaunchConfiguration('topic_tcp_pose_in')},
                {'hand_eye_calib_file': launch.substitutions.LaunchConfiguration('hand_eye_calib_file')},
            ]
    )

    ll = list()
    ll.append(param_topic_pointcloud_in)
    ll.append(param_topic_rgb_image_in)
    ll.append(param_topic_joints_in)
    ll.append(param_topic_tcp_pose_in)
    ll.append(param_hand_eye_calib_file)
    ll.append(view_saver_node)

    return LaunchDescription(ll)
