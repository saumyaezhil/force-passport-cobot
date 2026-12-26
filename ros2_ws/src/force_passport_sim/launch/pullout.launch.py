import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('force_passport_sim')
    gz = get_package_share_directory('gazebo_ros')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': os.path.join(pkg, 'worlds', 'pullout.world'),
                          'gui': LaunchConfiguration('gui'), 'verbose': 'false'}.items())
    puller = Node(package='force_passport_sim', executable='puller', output='screen',
                  parameters=[{'limit_mode': LaunchConfiguration('limit_mode'),
                               'trials': LaunchConfiguration('trials'),
                               'out_csv': LaunchConfiguration('out_csv'), 'use_sim_time': True}])
    return LaunchDescription([
        DeclareLaunchArgument('limit_mode', default_value='passport'),
        DeclareLaunchArgument('trials', default_value='40'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('out_csv', default_value=os.path.expanduser('~/results_p2.csv')),
        sim, puller,
        RegisterEventHandler(OnProcessExit(target_action=puller, on_exit=[EmitEvent(event=Shutdown())]))])
