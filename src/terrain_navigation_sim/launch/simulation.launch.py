"""Launch the Aerostack2 Gazebo simulation and optional keyboard control."""

import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


PACKAGE = 'terrain_navigation_sim'


def camera_config(world, settings, pitch, actions):
    """Tilt the camera mount about +Y, preserving explicit world poses in auto mode."""
    degrees = 15.0 if pitch == 'auto' else float(pitch)
    if not -90 <= degrees <= 90:
        raise ValueError('camera_pitch must be between -90 and 90 degrees.')
    changed = False
    for drone in settings['drones']:
        for mount in drone.get('payload', []):
            if mount.get('model_type') not in ('gimbal_speed', 'gimbal_position'):
                continue
            sensor = mount.get('payload') or {}
            if not sensor.get('model_type', '').endswith('_camera'):
                continue
            if pitch == 'auto' and 'rpy' in mount:
                continue
            roll, _, yaw = mount.get('rpy', [0, 0, 0])
            mount['rpy'] = [roll, math.radians(degrees), yaw]
            changed = True
    if not changed:
        return world

    # Keep the original world directory on Gazebo's resource path.
    tmp = TemporaryDirectory(prefix='terrain_camera_')
    config = Path(tmp.name) / 'world.yaml'
    config.write_text(yaml.safe_dump(settings, sort_keys=False), encoding='utf-8')
    actions.append(RegisterEventHandler(OnShutdown(
        on_shutdown=lambda event, context: tmp.cleanup())))
    actions.append(LogInfo(msg=f'Camera mount pitch: {degrees:g} degrees (+ down).'))
    return config


def nvidia_offload():
    """Request the NVIDIA GPU for rendering in the server, GUI and RViz."""
    if Path('/sys/module/nvidia').is_dir():
        return [
            LogInfo(msg='NVIDIA PRIME render offload requested.'),
            SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
            SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
        ]
    for device in sorted(Path('/sys/bus/pci/drivers/nouveau').glob('????:??:??.?')):
        pci = device.name.replace(':', '_').replace('.', '_')
        return [
            LogInfo(msg=f'Mesa PRIME render offload requested for NVIDIA {device.name}.'),
            SetEnvironmentVariable('DRI_PRIME', f'pci-{pci}'),
        ]
    raise RuntimeError('No NVIDIA driver detected. Check the driver or use gpu:=auto.')


def include_launch(package, filename, **arguments):
    """Isolate launch arguments for each component and drone."""
    path = get_package_share_path(package) / 'launch' / filename
    return GroupAction(actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(),
        ),
    ])


def launch_simulation(context, config_dir):
    """Create the simulator and the flight stack for each drone in the world."""
    world = Path(LaunchConfiguration('world').perform(context)).expanduser().resolve()
    with world.open(encoding='utf-8') as stream:
        settings = yaml.safe_load(stream)
    namespaces = [drone['model_name'] for drone in settings['drones']]
    map_file = world.with_name('map.yaml')
    mapped = map_file.is_file() and world.with_name('surface.tif').is_file()
    gps = LaunchConfiguration('gps_ground_truth').perform(context)
    if gps == 'true' and not mapped:
        raise ValueError('GPS ground truth requires map.yaml and surface.tif next to world.yaml.')

    humble = os.environ.get('ROS_DISTRO') == 'humble'
    actions = nvidia_offload() if LaunchConfiguration('gpu').perform(context) == 'nvidia' else []
    if (world.parent / f"{settings['world_name']}.sdf").is_file():
        # Aerostack2 searches GZ_SIM_RESOURCE_PATH even on Fortress.
        for key in ('GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH'):
            paths = [str(world.parent), context.environment.get(key, '')]
            actions.append(SetEnvironmentVariable(key, os.pathsep.join(filter(None, paths))))
    world = camera_config(world, settings, LaunchConfiguration('camera_pitch').perform(context),
                          actions)
    actions.append(include_launch(
        'as2_gazebo_assets', 'launch_simulation.py',
        simulation_config_file=str(world), use_sim_time='true', headless='true',
    ))
    if LaunchConfiguration('gui').perform(context) == 'true':
        fortress = humble or os.environ.get('GZ_VERSION', '').lower() == 'fortress'
        actions.append(ExecuteProcess(
            cmd=['ign', 'gazebo', '-g'] if fortress else ['gz', 'sim', '-g'],
            output='screen',
        ))

    for namespace in namespaces:
        drone = {'namespace': namespace, 'use_sim_time': 'true'}
        if mapped and gps != 'false':
            actions.append(Node(
                package='terrain_navigation_evaluation', executable='gps_ground_truth',
                namespace=namespace,
                parameters=[{'map_file': str(map_file), 'use_sim_time': True}],
                output='screen',
            ))
        config = dict(drone, config_file=str(config_dir / 'config.yaml'))
        estimator = dict(config)
        if humble:
            estimator['plugin_config_file'] = str(config_dir / 'ground_truth_fortress.yaml')
        controller_file = (
            'pid_speed_controller_humble.yaml' if humble else 'pid_speed_controller.yaml'
        )
        actions.extend([
            include_launch(
                'as2_platform_gazebo', 'platform_gazebo_launch.py', **drone,
                platform_config_file=config['config_file'], simulation_config_file=str(world),
            ),
            include_launch('as2_state_estimator', 'state_estimator_launch.py', **estimator),
            include_launch(
                'as2_motion_controller', 'controller_launch.py', **config,
                plugin_name='pid_speed_controller',
                plugin_config_file=str(config_dir / controller_file),
            ),
            include_launch('as2_behaviors_motion', 'motion_behaviors_launch.py', **config),
            include_launch(
                'as2_behaviors_trajectory_generation',
                'generate_polynomial_trajectory_behavior_launch.py', **config,
            ),
        ])

    if LaunchConfiguration('rviz').perform(context) == 'true':
        camera = 'sensor_measurements/gimbal/camera/image_raw'
        projection = 'ground_truth/ground_point'
        actions.append(ExecuteProcess(
            cmd=['rviz2', '-d', str(config_dir / 'uav.rviz'), '--ros-args',
                 '-p', 'use_sim_time:=true',
                 '-r', f'/drone0/{camera}:=/{namespaces[0]}/{camera}',
                 '-r', f'/drone0/{projection}:=/{namespaces[0]}/{projection}'],
            output='screen',
        ))

    if LaunchConfiguration('teleop').perform(context) == 'true':
        namespace_list = ','.join(namespaces)
        speeds = {
            'speed_value': LaunchConfiguration('teleop_speed').perform(context),
            'altitude_speed_value': LaunchConfiguration('teleop_vertical_speed').perform(context),
        }
        for value in speeds.values():
            if not math.isfinite(float(value)) or float(value) <= 0:
                raise ValueError('Teleoperation speeds must be positive finite values in m/s.')
        mode = LaunchConfiguration('teleop_mode').perform(context)
        if humble:
            height = LaunchConfiguration('teleop_takeoff_height').perform(context)
            if height == 'auto':
                height = '30' if mapped else '1'
            climb = LaunchConfiguration('teleop_takeoff_speed').perform(context)
            if climb == 'auto':
                climb = '3' if mapped else '1'
            if not all(math.isfinite(float(v)) and float(v) > 0 for v in (height, climb)):
                raise ValueError('Takeoff height and speed must be positive finite values.')
            executable = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE
            actions.append(ExecuteProcess(
                cmd=[sys.executable, str(executable / 'keyboard_teleoperation.py'),
                     namespace_list, '--initial_mode', mode,
                     '--takeoff-height', height, '--takeoff-speed', climb,
                     *(f'--{key}={value}' for key, value in speeds.items())],
                output='screen',
            ))
        else:
            actions.append(include_launch(
                'as2_keyboard_teleoperation', 'as2_keyboard_teleoperation_launch.py',
                namespace=namespace_list, use_sim_time='true', initial_mode=mode, **speeds,
            ))
    return actions


def generate_launch_description():
    """Declare the ROS 2 launch arguments."""
    config_dir = get_package_share_path(PACKAGE) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument(
            'gps_ground_truth', default_value='auto', choices=['auto', 'true', 'false'],
            description='Publish map-based GPS reference data when a terrain map is available.',
        ),
        DeclareLaunchArgument(
            'teleop_takeoff_height', default_value='auto',
            description='Humble keyboard takeoff height in metres (30 on terrain, 1 otherwise).',
        ),
        DeclareLaunchArgument(
            'teleop_takeoff_speed', default_value='auto',
            description='Humble keyboard takeoff speed in m/s (3 on terrain, 1 otherwise).',
        ),
        DeclareLaunchArgument(
            'camera_pitch', default_value='auto',
            description='Camera mount pitch in degrees (+ down). Auto uses YAML rpy or 15° down.',
        ),
        DeclareLaunchArgument(
            'gpu', default_value='auto', choices=['auto', 'nvidia'],
            description='Use the system default or request NVIDIA PRIME rendering.',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='false', choices=['true', 'false'],
            description='Open RViz with TF and the first UAV gimbal camera.',
        ),
        DeclareLaunchArgument(
            'teleop', default_value='false', choices=['true', 'false'],
            description='Open the keyboard teleoperation window.',
        ),
        DeclareLaunchArgument(
            'teleop_mode', default_value='speed', choices=['speed', 'pose'],
            description='Initial keyboard control mode.',
        ),
        DeclareLaunchArgument(
            'teleop_speed', default_value='3.0',
            description='Horizontal keyboard speed in m/s in speed mode.',
        ),
        DeclareLaunchArgument(
            'teleop_vertical_speed', default_value='1.5',
            description='Vertical keyboard speed in m/s in speed mode.',
        ),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Open the Gazebo client.',
        ),
        DeclareLaunchArgument(
            'world', default_value=str(config_dir / 'world.yaml'),
            description='Path to the Aerostack2 Gazebo world YAML.',
        ),
        OpaqueFunction(function=launch_simulation, args=[config_dir]),
    ])
