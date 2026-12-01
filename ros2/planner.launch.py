from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(__file__).with_name("planner.yaml"))
    return LaunchDescription(
        [
            Node(
                package="floorfetch_control",
                executable="approach_server",
                output="screen",
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                parameters=[config],
                output="screen",
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="floorfetch_lifecycle_manager",
                output="screen",
                parameters=[{"autostart": True, "node_names": ["planner_server"]}],
            ),
        ]
    )
