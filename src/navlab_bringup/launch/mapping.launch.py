"""Select a recorded scan stream or start one isolated Gazebo simulation."""
import atexit
from datetime import datetime
import math
import os
import tempfile
import yaml
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from navlab_localization.frontends import FRONTENDS
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable, Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def mapping_view(template, saved=None, namespace=None):
    # Extend the simulation view for this launch only, keeping its Orbit camera.
    config = yaml.safe_load(template.read_text())
    manager = config['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = 'odom'
    displays = manager['Displays']
    cloud = next(d for d in displays if d.get('Class') == 'rviz_default_plugins/PointCloud2')
    cloud.update(Name='Recent scans', Alpha=0.7)
    cloud['Decay Time'] = 5.0
    cloud['Topic'].update(Value='/lio/cloud_body', Depth=2)
    cloud['Topic']['Reliability Policy'] = 'Reliable'

    def topic(name):
        return {'Value': name, 'Depth': 1, 'Durability Policy': 'Transient Local'}

    displays.append({'Class': 'rviz_default_plugins/PointCloud2', 'Name': 'Accumulated map',
                     'Enabled': True, 'Value': True, 'Topic': topic('/mapping/preview'),
                     'Style': 'Points', 'Size (Pixels)': 2, 'Decay Time': 0,
                     'Position Transformer': 'XYZ', 'Color Transformer': 'AxisColor', 'Axis': 'Z'})
    for frame, length in [('odom', 0.5), ('base_link', 1.2)]:
        displays.append({'Class': 'rviz_default_plugins/Axes', 'Name': frame, 'Enabled': True,
                         'Reference Frame': frame, 'Length': length, 'Radius': length * 0.05})
    displays.append({'Class': 'rviz_default_plugins/PointCloud2', 'Name': 'Current Scan',
                     'Enabled': True, 'Topic': cloud['Topic'].copy(), 'Style': 'Points',
                     'Size (Pixels)': 4, 'Decay Time': 0, 'Position Transformer': 'XYZ',
                     'Color Transformer': 'FlatColor', 'Color': '255; 55; 45'})
    for name, path, color, enabled in [
        ('Estimated Path', '/lio/path', '40; 255; 90', True),
        ('Ground Truth', '/ground_truth/path', '255; 220; 0', False),
    ]:
        displays.append({'Class': 'rviz_default_plugins/Path', 'Name': name, 'Enabled': enabled,
                         'Topic': topic(path), 'Line Style': 'Billboards', 'Line Width': 0.08,
                         'Color': color, 'Buffer Length': 1})
    if saved:
        from navlab_mapping.saved import read_map, saved_frame
        manager['Global Options']['Fixed Frame'] = saved_frame(saved)
        xyz = read_map(saved)
        low, high = xyz.min(axis=0), xyz.max(axis=0)
        orbit = manager['Views']['Current']
        orbit['Focal Point'] = dict(zip('XYZ', ((low+high)/2).tolist()))
        orbit['Distance'] = max(5., float(max(high-low))*1.35)
        orbit['Yaw'] = 1.5708
        orbit['Pitch'] = 1.15
        keep = {'Accumulated map': 'map'}
        if any((saved / name).is_file() for name in ('frontend.tum', 'optimized.tum')):
            keep['Estimated Path'] = 'path'
        displays[:] = [d for d in displays if d['Name'] in keep]
        for display in displays:
            display['Topic'] = topic(f"{namespace}/{keep[display['Name']]}")
    with tempfile.NamedTemporaryFile(mode='w', suffix='.rviz', delete=False) as view:
        atexit.register(Path(view.name).unlink, missing_ok=True)
        yaml.safe_dump(config, view, sort_keys=False)
    return [Node(package='rviz2', executable='rviz2', arguments=['-d', view.name],
                 parameters=[{'use_sim_time': saved is None}], on_exit=Shutdown(reason='RViz closed'))]


def generate_launch_description():
    sim = Path(get_package_share_directory('navlab_simulation'))
    cfg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('frontend', default_value='kiss_icp', choices=list(FRONTENDS)),
        DeclareLaunchArgument('view_folder', default_value='', description='Open saved results without starting SLAM'),
        DeclareLaunchArgument('source', default_value='bag', choices=['bag', 'sim']),
        DeclareLaunchArgument('mode', default_value='offline', choices=['offline', 'realtime']),
        DeclareLaunchArgument('bag', default_value='bags/building_full_01'),
        DeclareLaunchArgument('output', default_value=''),
        DeclareLaunchArgument('frames', default_value='0', description='0 = no frame limit'),
        DeclareLaunchArgument('icp_voxel', default_value=str(FRONTENDS['kiss_icp'].voxel)),
        DeclareLaunchArgument('archive_stride', default_value='0', description='Save every Nth paired body cloud, 0 disables'),
        DeclareLaunchArgument('map_voxel', default_value='0.05'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('startup_delay', default_value='2.0',
                              description='Wall seconds between stages, 0 disables delays'),
        DeclareLaunchArgument('imu_profile', default_value='ideal', choices=['ideal', 'noisy']),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('follow', default_value='false'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=start_mapping, args=[sim])])


def start_mapping(context, sim):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    profile = Path(get_package_share_directory('navlab_bringup')) / 'config/fastdds.xml'
    env = []
    if not any(os.getenv(k) for k in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')):
        env.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(profile)))
    if get('view_folder'):
        saved = Path(get('view_folder')).resolve()
        namespace = f'/navlab_saved_{os.getpid()}'
        return [*env, *mapping_view(sim / 'rviz/lidar.rviz', saved, namespace),
                Node(package='navlab_mapping', executable='saved_map', namespace=namespace,
                     parameters=[{'folder': str(saved)}], output='screen',
                     on_exit=Shutdown(reason='Saved map publisher exited'))]

    delay = float(get('startup_delay'))
    limit = int(get('frames'))
    icp, voxel = float(get('icp_voxel')), float(get('map_voxel'))
    if not (math.isfinite(delay) and delay >= 0 and limit >= 0 and
            all(0 < v < math.inf for v in (icp, voxel))):
        raise ValueError('Invalid startup_delay, frames or voxel size')
    bag = get('source') == 'bag'
    mode = get('mode') if bag else 'realtime'
    rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
    name = get('frontend')
    use_imu = FRONTENDS[name].use_imu
    folder = str(Path(get('output') or f'data/{name}').resolve() / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    expected = 0
    if bag:
        meta = yaml.safe_load((Path(get('bag')) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
        expected = sum(t['message_count'] for t in meta['topics_with_message_count']
                       if t['topic_metadata']['name'] == '/lidar/points')
        if use_imu and not any(t['topic_metadata']['name'] == '/lidar/imu' and t['message_count']
                               for t in meta['topics_with_message_count']):
            raise ValueError(f'{name} requires /lidar/imu in the input MCAP')
        if not expected or meta['storage_identifier'] != 'mcap':
            raise ValueError('Expected an MCAP bag containing /lidar/points')
        if limit:
            expected = min(expected, limit)
    from navlab_evaluation.performance import summarize
    Path(folder).mkdir(parents=True)
    atexit.register(summarize, folder)
    common = dict(folder=folder, expected=expected, mode=mode, bag=get('bag') if bag else '')

    def process(package, executable, config=None, **params):
        return Node(package=package, executable=executable, output='screen',
                    parameters=([str(config)] if config else []) + ([params] if params else []),
                    sigterm_timeout='30', sigkill_timeout='10',
                    on_exit=Shutdown(reason=f'{executable} exited'))

    recorder = process('navlab_mapping', 'map_recorder', **common, source=get('source'),
                       frames=limit, map_voxel=voxel, frontend=name, keep_view=rviz,
                       archive_stride=int(get('archive_stride')))
    config = Path(get_package_share_directory('navlab_localization')) / 'config' / f'{name}.yaml'
    options = {'config': config, 'live': not bag} if use_imu else {'icp_voxel': icp}
    frontend = process('navlab_localization', 'frontend_node', folder=folder, frontend=name, **options)
    if bag:
        source = process('navlab_bringup', 'bag_source', **common, keep_view=rviz, use_imu=use_imu)
    else:
        source = GroupAction(actions=[
            SetEnvironmentVariable('GZ_PARTITION', f'navlab_mapping_{os.getpid()}'),
            SetRemap(src='/tf', dst='/ground_truth/tf'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(sim / 'launch/simulation.launch.py')),
                launch_arguments={'rviz': 'false', 'headless': get('headless'),
                                  'follow': get('follow'), 'imu_profile': get('imu_profile'), 'stage_delay': str(delay)}.items()),
        ])
    stages = [recorder, TimerAction(period=delay, actions=[
        frontend, TimerAction(period=delay, actions=[source])])]
    if rviz:
        stages = [*mapping_view(sim / 'rviz/lidar.rviz'),
                  process('navlab_evaluation', 'trajectory_view'),
                  TimerAction(period=delay, actions=stages)]
    return [*env, LogInfo(msg=f'{mode} | {folder}'), *stages]
