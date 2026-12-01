import os
from launch_ros.actions import SetParameter
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

ROVER = str(Path(__file__).resolve().parents[2])
COMP_DIR = os.path.join(ROVER, "ros2_ws", "config", "competition")
MAPS_DIR = os.path.join(ROVER, "ros2_ws", "maps", "real")


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    map_file = LaunchConfiguration("map")
    slam_params = LaunchConfiguration("slam_params")
    nav_params_phase_a = LaunchConfiguration("nav_params_phase_a")
    nav_params_phase_b = LaunchConfiguration("nav_params_phase_b")

    slam_toolbox_dir = get_package_share_directory("slam_toolbox")
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")

    is_slam = IfCondition(PythonExpression(["'", mode, "' == 'slam'"]))
    is_amcl = IfCondition(PythonExpression(["'", mode, "' == 'amcl'"]))

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")
        ),
        condition=is_slam,
        launch_arguments={"slam_params_file": slam_params, "use_sim_time": "false"}.items(),
    )

    nav2_phase_a = TimerAction(
        period=4.0,
        condition=is_slam,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")
                ),
                launch_arguments={
                    "params_file": nav_params_phase_a,
                    "use_sim_time": "false",
                    "autostart": "true",
                    "use_composition": "False",
                }.items(),
            )
        ],
    )

    amcl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, "launch", "localization_launch.py")
        ),
        condition=is_amcl,
        launch_arguments={
            "map": map_file,
            "params_file": nav_params_phase_b,
            "use_sim_time": "false",
            "autostart": "true",
            "use_composition": "False",
        }.items(),
    )

    nav2_phase_b = TimerAction(
        period=4.0,
        condition=is_amcl,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")
                ),
                launch_arguments={
                    "params_file": nav_params_phase_b,
                    "use_sim_time": "false",
                    "autostart": "true",
                    "use_composition": "False",
                }.items(),
            )
        ],
    )

    return LaunchDescription([
        SetParameter(name="bond_timeout", value=0.0),
        DeclareLaunchArgument("mode", default_value="amcl", description="amcl (Phase B) or slam (Phase A)"),
        DeclareLaunchArgument("map", default_value=os.path.join(MAPS_DIR, "maze_map_final2.yaml")),
        DeclareLaunchArgument("slam_params", default_value=os.path.join(COMP_DIR, "slam_real_clean.yaml")),
        DeclareLaunchArgument("nav_params_phase_a", default_value=os.path.join(COMP_DIR, "nav2_phase_a_slow.yaml")),
        DeclareLaunchArgument("nav_params_phase_b", default_value=os.path.join(COMP_DIR, "nav2_competition.yaml")),
        slam_launch,
        nav2_phase_a,
        amcl_launch,
        nav2_phase_b,
    ])
