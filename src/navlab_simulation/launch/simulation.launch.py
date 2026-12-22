"""Run the building experiment with optional visualization and motion."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('navlab_simulation'))
    resources = os.pathsep.join(filter(None, [
        str(share / 'models'), os.getenv('GZ_SIM_RESOURCE_PATH')]))
    sim_time = [{'use_sim_time': True}]
    def gazebo(*options):
        return ExecuteProcess(
            cmd=['gz', 'sim', '-r', *options, str(share / 'worlds/building_full.sdf')],
            additional_env={'GZ_SIM_RESOURCE_PATH': resources},
            condition=(IfCondition if options else UnlessCondition)(LaunchConfiguration('headless')),
            on_exit=Shutdown(reason='Gazebo exited'))

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('follow', default_value='false'),
        DeclareLaunchArgument('waypoints', default_value=str(share / 'config/waypoints.yaml')),
        gazebo(),
        gazebo('-s', '--headless-rendering'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(share / 'config/bridge.yaml')}],
             on_exit=Shutdown(reason='Bridge exited')),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/lidar.rviz')],
             parameters=sim_time, condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='navlab_simulation', executable='follow_waypoints',
             arguments=[LaunchConfiguration('waypoints')], parameters=sim_time,
             condition=IfCondition(LaunchConfiguration('follow'))),
    ])
