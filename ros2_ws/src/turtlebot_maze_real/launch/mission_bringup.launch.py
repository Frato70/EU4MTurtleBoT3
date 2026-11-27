"""Run on the workstation; robot bringup is already running on hardware."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_directory', default_value='/ros2_ws/src/turtlebot_maze_real/maps/exploration'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(Path(get_package_share_directory('rosbridge_server')) / 'launch/rosbridge_websocket_launch.xml')),
            launch_arguments={'address':'0.0.0.0','port':'9090'}.items()),
        Node(package='turtlebot_maze_real', executable='mission_manager.py', output='screen',
            parameters=[{'use_sim_time':False, 'map_directory':LaunchConfiguration('map_directory'),
                         'enable_motion':ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool)}]),
    ])
