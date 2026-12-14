from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, PathJoinSubstitution


pkg_name = "camera_follow_pkg"

def generate_launch_description():
    pkg_share = FindPackageShare(pkg_name).find(pkg_name)
    urdf_file = PathJoinSubstitution([pkg_share, "urdf", "myarm_300_pi.urdf"])
    camera_config_file = PathJoinSubstitution([pkg_share, "config", "camera_info.yaml"])
    rviz_config_file = PathJoinSubstitution([pkg_share, "config", "rviz", "follow_aruco.rviz"])

    return LaunchDescription([
        Node(
            package = "robot_state_publisher",
            executable = "robot_state_publisher",
            output = "screen",
            parameters = [{
                "robot_description": ParameterValue(Command(["cat ", urdf_file]), value_type = str)
            }],
        ),

        # Node(
        #     package = "joint_state_publisher_gui",
        #     executable = "joint_state_publisher_gui",
        #     name = "joint_state_publisher_gui",
        #     output = "screen",
        # ),

        Node(
            package = "v4l2_camera",
            executable = "v4l2_camera_node",
            name = "camera",
            output = "screen",
            parameters = [camera_config_file],
        ),

        Node(
            package = "tf2_ros",
            executable = "static_transform_publisher",
            name = "base_aruco_to_myarm_base",
            arguments = [
                "0.0", "0.0", "0.05",
                "0.0", "0.0", "0.0", "1.0",
                "base_aruco_frame",
                "myarm_base_frame",
            ],
        ),

        # Node(
        #     package = pkg_name,
        #     executable = "get_myarm_pose",
        #     name = "get_myarm_pose",
        #     output = "screen",
        #     parameters = [{
        #         "aruco_to_base_translation": [0.0, 0.0, 0.0],
        #         "aruco_to_base_quaternion": [0.0, 0.0, 0.0, 1.0],
        #     }]
        # ),

        Node(
            package = pkg_name,
            executable = "get_aruco_pose",
            name = "get_aruco_pose",
            output = "screen",
            parameters = [{
                "base_aruco_id": 0,
                "target_aruco_id": 1,
                "marker_length": 0.1,
                "smoothing": True,
                "alpha": 0.3
            }]
        ),

        Node(
            package = pkg_name,
            executable = "follow_aruco",
            name = "follow_aruco",
            output = "screen",
        ),

        Node(
            package = "rviz2",
            executable = "rviz2",
            name = "rviz2",
            arguments = ["-d", rviz_config_file],
            output = "screen",
        ),
    ])
