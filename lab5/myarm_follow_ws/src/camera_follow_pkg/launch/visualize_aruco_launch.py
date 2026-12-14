from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, PathJoinSubstitution


pkg_name = "camera_follow_pkg"

def generate_launch_description():
    pkg_share = FindPackageShare(pkg_name).find(pkg_name)
    rviz_config_file = PathJoinSubstitution([pkg_share, "config", "rviz", "visualize_aruco.rviz"])

    return LaunchDescription([
        Node(
            package = pkg_name,
            executable = "aruco_visualizer",
            name = "aruco_visualizer",
            output = "screen",
            parameters=[{
                "marker_length": 0.10,
            }]
        ),

        # RViz2 node
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file]
        ),
    ])
