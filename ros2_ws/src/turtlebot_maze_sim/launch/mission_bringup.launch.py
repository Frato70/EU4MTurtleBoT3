from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    root = Path(get_package_share_directory('turtlebot_maze_sim')) / 'launch'
    defaults = dict(scale='1.5', closed_maze='true', gates='false',
                    ground_truth='true', generate_map='false', obstacle='false')
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    args += [DeclareLaunchArgument('map_directory', default_value='/ros2_ws/src/turtlebot_maze_sim/maps/exploration')]
    def include(path, arguments=None):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=(arguments or {}).items())
    return LaunchDescription(args + [
        include(root / 'simulation.launch.py', {k: LaunchConfiguration(k) for k in defaults}),
        Node(package='turtlebot_maze_sim', executable='odom_covariance.py', output='screen'),
        include(root / 'ekf.launch.py'),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(Path(get_package_share_directory('rosbridge_server')) / 'launch' / 'rosbridge_websocket_launch.xml')), launch_arguments={'address':'0.0.0.0','port':'9090'}.items()),
        Node(package='turtlebot_maze_sim', executable='mission_manager.py', output='screen',
             parameters=[{'use_sim_time': True, 'map_directory': LaunchConfiguration('map_directory')}]),
    ])
