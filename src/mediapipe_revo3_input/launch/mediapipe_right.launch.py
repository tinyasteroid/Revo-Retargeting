from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_share = get_package_share_directory("mediapipe_revo3_input")
    config_default = PathJoinSubstitution([package_share, "config", "mediapipe_right.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=config_default),
        Node(
            package="mediapipe_revo3_input",
            executable="mediapipe_revo3_input_node.py",
            name="mediapipe_revo3_input",
            parameters=[LaunchConfiguration("config")],
            output="screen",
        ),
    ])
