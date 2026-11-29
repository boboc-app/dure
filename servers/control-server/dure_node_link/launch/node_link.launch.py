"""노드 링크 실행.

    ros2 launch dure_node_link node_link.launch.py                       # 가상 로봇 3대
    ros2 launch dure_node_link node_link.launch.py params:=/path/to.yaml # 다른 구성
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument(
            "params",
            default_value=PathJoinSubstitution(
                [FindPackageShare("dure_node_link"), "config", "virtual_fleet.yaml"]
            ),
        ),
        Node(
            package="dure_node_link",
            executable="node_link_node",
            name="node_link",
            parameters=[params],
            output="screen",
        ),
    ])
