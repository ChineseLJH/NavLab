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
                            'NAVLAB_SIM_CONTROL': LaunchConfiguration('control'),
                            'NAVLAB_IMU_PROFILE': LaunchConfiguration('imu_profile')},
            condition=(IfCondition if options else UnlessCondition)(LaunchConfiguration('headless')),
            on_exit=Shutdown(reason='Gazebo exited'))

    def start(context):
        platform = LaunchConfiguration('control').perform(context) == 'platform'
        if platform and IfCondition(LaunchConfiguration('follow')).evaluate(context):
            raise ValueError('control:=platform requires follow:=false')
        actions = [gazebo(), gazebo('-s', '--headless-rendering')]
        bridges = [mount, bridge]
        if platform:
            bridges.append(Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name='platform_bridge', additional_env=partition,
                parameters=[{'config_file': str(share / 'config/platform.yaml')}],
                on_exit=Shutdown(reason='Platform bridge exited')))
        delay = float(LaunchConfiguration('stage_delay').perform(context))
        if not delay:
            return [*actions, *bridges, follower]
        return [*actions, TimerAction(period=delay, actions=[
            *bridges,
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
        DeclareLaunchArgument('control', default_value='direct', choices=['direct', 'platform']),
        DeclareLaunchArgument('waypoints', default_value=str(share / 'config/waypoints.yaml')),
        DeclareLaunchArgument('stage_delay', default_value='0.0'),
        OpaqueFunction(function=start),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/lidar.rviz')],
             parameters=sim_time, condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
