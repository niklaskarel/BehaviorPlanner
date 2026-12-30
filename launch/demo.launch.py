"""Starts the simulator, the planner, the visualizer and RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = "behavior_planner"
    parameters = [{"scenario": LaunchConfiguration("scenario")}]
    rviz_settings = PathJoinSubstitution([FindPackageShare(package), "rviz", "demo.rviz"])

    return LaunchDescription([
        DeclareLaunchArgument(
            "scenario",
            default_value="full",
            description="clear, crossing, pushback, blocked, emergency or full",
        ),
        Node(package=package, executable="simulator_node", parameters=parameters, output="screen"),
        Node(package=package, executable="planner_node", parameters=parameters, output="screen"),
        Node(package=package, executable="visualizer_node", parameters=parameters, output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_settings]),
    ])
