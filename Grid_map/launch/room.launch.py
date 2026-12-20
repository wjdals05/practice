"""Launch a small original room in Gazebo Classic with TurtleBot3 Burger."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def include(package, filename, **kwargs):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)),
        launch_arguments=kwargs.items(),
    )


def generate_launch_description():
    world = Path(__file__).resolve().parent.parent / 'worlds' / 'simple_room.world'
    return LaunchDescription([
        include('gazebo_ros', 'gzserver.launch.py', world=str(world)),
        include('gazebo_ros', 'gzclient.launch.py'),
        include('turtlebot3_gazebo', 'robot_state_publisher.launch.py', use_sim_time='true'),
        include('turtlebot3_gazebo', 'spawn_turtlebot3.launch.py', x_pose='-1.4', y_pose='-1.4'),
    ])
