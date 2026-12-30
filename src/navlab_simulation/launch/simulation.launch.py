"""Run the building experiment with optional visualization and motion."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('navlab_simulation'))
    resources = os.pathsep.join(filter(None, [
        str(share / 'models'), os.getenv('GZ_SIM_RESOURCE_PATH')]))
    plugins = os.pathsep.join(filter(None, [
        str(Path(get_package_prefix('navlab_simulation')) / 'lib'), os.getenv('GZ_SIM_SYSTEM_PLUGIN_PATH')]))
    sim_time = [{'use_sim_time': True}]
    def gazebo(*options):
        return ExecuteProcess(
            cmd=['gz', 'sim', '-r', *options, str(share / 'worlds/building_full.sdf')],
            additional_env={'GZ_SIM_RESOURCE_PATH': resources,
                            'GZ_SIM_SYSTEM_PLUGIN_PATH': plugins,
                            'NAVLAB_IMU_PROFILE': LaunchConfiguration('imu_profile')},
            condition=(IfCondition if options else UnlessCondition)(LaunchConfiguration('headless')),
            on_exit=Shutdown(reason='Gazebo exited'))

    def start_bridge(context):
        delay = float(LaunchConfiguration('stage_delay').perform(context))
        if not delay:
            return [mount, bridge, follower]
        return [TimerAction(period=delay, actions=[
            mount, bridge,
            TimerAction(period=delay, actions=[follower],
                        condition=IfCondition(LaunchConfiguration('follow'))),
        ])]

    # Delayed actions retain launch configurations but not the enclosing group's environment.
    partition = {'GZ_PARTITION': os.environ['GZ_PARTITION']} if 'GZ_PARTITION' in os.environ else {}
    mount = Node(
        package='navlab_simulation', executable='lidar_mount',
        on_exit=Shutdown(reason='LiDAR frame conversion exited'))
    bridge = Node(
        additional_env=partition,
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': str(share / 'config/bridge.yaml')}],
        on_exit=Shutdown(reason='Bridge exited'))
    follower = Node(
        package='navlab_simulation', executable='follow_waypoints',
        arguments=[LaunchConfiguration('waypoints')], parameters=sim_time,
        condition=IfCondition(LaunchConfiguration('follow')))
    return LaunchDescription([
        DeclareLaunchArgument('imu_profile', default_value='noisy', choices=['ideal', 'noisy']),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('follow', default_value='false'),
        DeclareLaunchArgument('waypoints', default_value=str(share / 'config/waypoints.yaml')),
        DeclareLaunchArgument('stage_delay', default_value='0.0'),
        gazebo(),
        gazebo('-s', '--headless-rendering'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/lidar.rviz')],
             parameters=sim_time, condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=start_bridge),
    ])
