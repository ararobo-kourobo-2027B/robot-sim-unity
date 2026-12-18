"""Runs the RL go-to-pose controller on gn10 poses.

    ros2 launch kourobo2027_rl_nav rl_nav.launch.py model:=kourobo_nav_v1 team:=tag1_left use_sim_time:=true
    ros2 launch kourobo2027_rl_nav rl_nav.launch.py model_dir:=/path/to/model_dir
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    share = get_package_share_directory("kourobo2027_rl_nav")
    model_dir = LaunchConfiguration("model_dir").perform(context).strip()
    if not model_dir:
        model_dir = os.path.join(share, "models", LaunchConfiguration("model").perform(context))
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    return [Node(
        package="kourobo2027_rl_nav",
        executable="rl_nav_node",
        name="kourobo2027_rl_nav",
        output="screen",
        parameters=[
            os.path.join(share, "config", "rl_nav.yaml"),
            {
                "model_dir": model_dir,
                "team": LaunchConfiguration("team").perform(context),
                "speed_scale": float(LaunchConfiguration("speed_scale").perform(context)),
                "use_sim_time": use_sim_time,
            },
        ],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="kourobo_nav_v1"),
        DeclareLaunchArgument("model_dir", default_value=""),
        DeclareLaunchArgument("team", default_value="tag1_left"),
        DeclareLaunchArgument("speed_scale", default_value="1.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_node),
    ])
