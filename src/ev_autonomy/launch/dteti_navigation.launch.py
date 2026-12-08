"""Start Jetson Nav2 with RViz goal preview and opt-in measured drive settings."""

from pathlib import Path
import math
import json
import os
import sys
from hashlib import sha256

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from ev_autonomy.map_assets import is_lingkar_teknik_manual_v2
from ev_autonomy.navigation_goal import checked_curve
from ev_autonomy.recorded_route import (
    load_route_parameters, loop_parameters, sglc_controller_overlays, sglc_drive_parameters,
)


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('ev_autonomy'))
    destination = Path(arg('map_directory')).expanduser().resolve()
    profile = yaml.safe_load((destination / 'location.yaml').read_text())
    navigation = str(share / 'config/navigation.yaml')
    controller_mode = arg('controller')
    controller_params = [navigation]
    mppi_file = share / 'config/mppi.yaml'
    if controller_mode == 'mppi':
        nav = yaml.safe_load(Path(navigation).read_text())
        server = nav['controller_server']['ros__parameters']
        follow = server['FollowPath']
        inflation = nav['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
        controller_params.extend([str(mppi_file), {
            'FollowPath.model_dt': 1.0 / server['controller_frequency'],
            'FollowPath.vx_max': float(follow['desired_linear_vel']),
            'FollowPath.wz_max': float(follow['rotate_to_heading_angular_vel']),
            'FollowPath.transform_tolerance': float(follow['transform_tolerance']),
            'FollowPath.ObstaclesCritic.cost_scaling_factor': float(inflation['cost_scaling_factor']),
            'FollowPath.ObstaclesCritic.inflation_radius': float(inflation['inflation_radius']),
        }])
    drive_config = arg('drive_calibration')
    narrow_passages = arg('narrow_passages') == 'true'
    collision_params = [navigation]
    if arg('approach_preview') == 'true':
        if drive_config:
            raise ValueError('Pratinjau APPROACH tidak mengaktifkan CAN')
        collision_params.append(str(share / 'config/collision_approach_preview.yaml'))
    elif drive_config or narrow_passages:
        collision_params.append(str(share / 'config/collision_approach.yaml'))
    planner_params = [navigation]
    sglc_preview = arg('sglc_preview') == 'true'
    sglc_test_route = arg('sglc_test_route')
    sglc_drive = bool(sglc_test_route and drive_config)
    sglc_config = share / 'config/sglc_preview.yaml'
    sglc_routes = share / 'config/rute_uji_sglc.json'
    if narrow_passages and (controller_mode != 'rpp' or sglc_preview or sglc_test_route
                            or arg('with_map') != 'true' or arg('reverse_preview') == 'true'
                            or arg('approach_preview') == 'true'):
        raise ValueError('Profil celah memakai peta dan RPP untuk rute tujuan atau waypoint biasa')
    speed_profile = 'dalam' if narrow_passages else sglc_test_route if sglc_drive else ''
    controller_overlays = sglc_controller_overlays(sglc_config.parent, speed_profile) if speed_profile else ()
    if sglc_test_route and not (sglc_preview or sglc_drive):
        raise ValueError('Pilih mode SGLC dengan pratinjau atau kalibrasi gerak')
    if arg('reverse_preview') == 'true' or sglc_preview:
        if drive_config:
            raise ValueError('Pratinjau mundur tidak mengaktifkan CAN')
        planner_params.append({'GridBased.motion_model_for_search': 'REEDS_SHEPP'})
        if controller_mode == 'mppi':
            controller_params.append({'FollowPath.vx_min': -0.15,
                                      'FollowPath.PreferForwardCritic.enabled': False,
                                      'FollowPath.PathAngleCritic.forward_preference': False,
                                      'FollowPath.VelocityDeadbandCritic.enabled': False})
        else:
            controller_params.append({'FollowPath.allow_reversing': True,
                                      'FollowPath.use_rotate_to_heading': False})
            if not sglc_preview:
                controller_params.append({'FollowPath.desired_linear_vel': 0.15,
                                          'FollowPath.min_approach_linear_velocity': 0.08,
                                          'FollowPath.regulated_linear_scaling_min_speed': 0.10})
    localization = arg('localization') or 'lidar'
    if localization not in ('gps', 'lidar'):
        raise ValueError('localization must be gps or lidar')
    gps_primary = localization == 'gps'
    glim_profile = arg('glim_odom_profile')
    if glim_profile and gps_primary:
        raise ValueError('Profil GLIM dengan koreksi NDT memerlukan lokalisasi LiDAR')
    if drive_config and not gps_primary and not glim_profile:
        raise ValueError('AUTO LiDAR memerlukan profil odometri GLIM')
    if gps_primary and not arg('gps_alignment'):
        raise ValueError('GPS localization requires an alignment for the selected map')
    recorder = arg('autonomy_recorder')
    recorded_route = arg('recorded_route_file')
    floor_reference = arg('recorded_floor_map')
    loop = arg('lingkar_teknik_loop').lower() == 'true'
    if sglc_drive and (loop or recorded_route or gps_primary or controller_mode != 'rpp'):
        raise ValueError('AUTO SGLC memakai rute sendiri, odometri GLIM dan RPP')
    if loop and (recorded_route or arg('with_map').lower() != 'true'):
        raise ValueError('Putaran Teknik memerlukan sesi peta Manual V2 sendiri')
    if recorder and (not drive_config or not Path(recorder).is_file()):
        raise ValueError('Perekam otonom memerlukan skrip perekam dan sesi dengan kendali gerak')
    if floor_reference and not recorded_route:
        raise ValueError('A floor verification map requires an audited short route')
    if sglc_preview:
        if loop or recorded_route or arg('with_map') != 'true':
            raise ValueError('Pratinjau SGLC menggunakan tujuan RViz pada peta Manual V2')
        if not is_lingkar_teknik_manual_v2(destination, profile):
            raise ValueError('Pratinjau SGLC memerlukan Manual V2 Lingkar Teknik')
        planner_params.append(str(sglc_config))
        if controller_mode == 'mppi':
            preview_follow = yaml.safe_load(sglc_config.read_text())[
                'controller_server']['ros__parameters']['FollowPath']
            controller_params.append({'FollowPath.vx_max': preview_follow['desired_linear_vel']})
        else:
            controller_params.append(str(sglc_config))
    if drive_config and (arg('with_map').lower() != 'true'
                         or not is_lingkar_teknik_manual_v2(destination, profile)):
        raise ValueError('Physical navigation requires the verified Manual V2 static map')
    mount = profile.get('lidar_mount') or {}
    xyz = mount.get('translation_m', {})
    rpy = yaml.safe_load(arg('preview_mount_rpy_deg'))
    gate = {'drive': bool(drive_config), 'gps_primary': gps_primary,
            'require_lidar_tracking': bool(drive_config and not gps_primary)}
    loop_file = destination / 'rute_keliling_nav2/rute_keliling_nav2.json'
    if loop:
        gate.update(loop_parameters(destination))
    elif loop_file.is_file() and not drive_config and not recorded_route:
        preview_loop = json.loads(loop_file.read_text())
        if (preview_loop.get('closed_loop') is True and preview_loop.get('map_sha256') ==
                sha256((destination / 'map.pgm').read_bytes()).hexdigest()):
            gate['preview_entries'] = [float(v) for wp in preview_loop['waypoints']
                                       for v in (*wp['xy_m'], math.radians(wp['yaw_deg']))]
    if recorded_route:
        gate.update(load_route_parameters(recorded_route, int(arg('recorded_route_id')),
                                          destination, navigation, floor_reference))
    if sglc_drive:
        gate.update(sglc_drive_parameters(sglc_routes, sglc_test_route, destination, navigation))
    if controller_overlays:
        controller_params.extend(map(str, controller_overlays))
        collision_params.append(str(sglc_config))
    if narrow_passages:
        planner_params.append(str(sglc_config))
    base = Path(get_package_share_directory('canbus_cmd_vel'))
    bridge_yaml = base / 'config/joystick_shanwan.yaml'
    if drive_config:
        gate['static_map_directory'] = str(destination)
        measured = yaml.safe_load(Path(drive_config).expanduser().read_text())
        xyz = measured['mount_translation_m']
        rpy = measured['mount_rpy_deg']
        if measured['bridge_config_sha256'] != sha256(bridge_yaml.read_bytes()).hexdigest():
            raise ValueError('Drive calibration must match the installed bridge profile')
        for name in ('forward', 'left', 'right'):
            curve = checked_curve(measured[name])
            gate[name + '_calibration'] = list(map(float, curve.ravel()))
        controller = yaml.safe_load(Path(navigation).read_text())['controller_server']
        follow = dict(controller['ros__parameters']['FollowPath'])
        for overlay in controller_overlays:
            follow.update(yaml.safe_load(overlay.read_text())['controller_server']['ros__parameters']['FollowPath'])
        gate['forward_limit_mps'] = float(follow['desired_linear_vel'])
        gate['turn_limit_rad_s'] = float(follow['rotate_to_heading_angular_vel'])
    if not isinstance(rpy, list) or len(rpy) != 3 or not all(
            type(v) in (float, int) and math.isfinite(v) for v in rpy):
        raise ValueError('Expected three finite roll, pitch and yaw angles in degrees')

    actions = []
    if drive_config:
        # This launch validates CAN before creating its nodes. Run it first so
        # a CAN setup failure cannot leave LiDAR, RViz or Nav2 processes behind.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base / 'launch/joystick_modes.launch.py')),
            launch_arguments={'with_can': 'true', 'enable_motion': 'true',
                              'allow_autonomy': 'true'}.items()))
    if arg('with_lidar').lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base/'launch/imu_mid360.launch.py'))))
    if arg('gps_port'):
        actions.append(Node(package='gps_m100_reader', executable='gps_reader', output='screen',
                            parameters=[{'port': arg('gps_port'), 'baud': 115200}]))
    if arg('with_map').lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/dteti_map.launch.py')),
            launch_arguments={'map_directory': str(destination),
                              'with_localization': 'false' if gps_primary else 'true',
                              'with_gps_pose': 'true' if gps_primary else 'false',
                              'validated_pose': 'true', 'select_goals': 'false',
                              'gps_alignment': arg('gps_alignment'), 'rviz': arg('rviz')}.items()))
    pose_params = {'mount_translation': [float(xyz[axis]) for axis in ('x', 'y', 'z')],
                   'mount_rpy_deg': list(map(float, rpy))}
    if gps_primary:
        pose_params.update(map_directory=str(destination), gps_alignment=arg('gps_alignment'),
                           gps_antenna_offset_xy=arg('gps_antenna_offset_xy'))
    else:
        pose_params.update(terrain_directory=str(destination), match_frame=profile['saved_map_frame'],
                           recover_short_pose_gap=bool(drive_config), require_seed=True,
                           recovery_gps_alignment=(arg('gps_alignment')
                                                   if drive_config and arg('gps_port') else ''))
    if glim_profile:
        folder = Path(glim_profile)
        sensor = json.loads((folder / 'config_sensors.json').read_text())['sensors']
        pose_params.update(glim_odometry=True, lidar_to_imu=list(map(float, sensor['T_lidar_imu'])))
        actions.append(Node(package='glim_ros', executable='glim_rosnode', name='navigation_glim',
                            parameters=[{'config_path': str(folder),
                                         'dump_path': str(folder.parent / 'dump')}],
                            remappings=[('/tf', '/navigation/glim_raw_tf'),
                                        ('/tf_static', '/navigation/glim_raw_tf_static')],
                            additional_env={
                                'OMP_NUM_THREADS': '2',
                                'LD_LIBRARY_PATH': '/usr/local/lib:' + os.environ.get('LD_LIBRARY_PATH', ''),
                            }, output='screen'))
    actions.append(Node(
        package='ev_autonomy', executable='gps_navigation' if gps_primary else 'navigation_pose',
        parameters=[pose_params], output='screen'))
    local_costmap = yaml.safe_load(Path(navigation).read_text())['local_costmap']
    marking = local_costmap['local_costmap']['ros__parameters']['obstacle_layer']['livox_marking']
    actions.extend([
        Node(package='ev_autonomy', executable='navigation_cloud', output='screen',
             parameters=[{'marking_min_height': marking['min_obstacle_height'],
                          'marking_max_height': marking['max_obstacle_height'],
                          'marking_range': marking['obstacle_max_range']}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=planner_params, output='screen'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=controller_params, remappings=[('cmd_vel', '/navigation/controller_velocity')],
             output='screen'),
    ])
    navigation_nodes = ['planner_server', 'controller_server', 'collision_monitor']
    if not (recorded_route or sglc_drive):
        actions.append(Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[navigation, {
                 'default_nav_to_pose_bt_xml': str(share / 'config/navigation.xml'),
                 'default_nav_through_poses_bt_xml':
                     str(share / 'config' / ('navigation_loop.xml' if loop else
                                            'navigation_through_disabled.xml'))}],
             remappings=[('goal_pose', '/navigation/internal_goal_pose')], output='screen'))
        navigation_nodes.insert(2, 'bt_navigator')
    actions.extend([
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', parameters=collision_params, output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='navigation_lifecycle', output='screen',
             parameters=[{'autostart': True, 'node_names': navigation_nodes}]),
        Node(package='ev_autonomy', executable='navigation_goal', parameters=[gate], output='screen'),
    ])
    if sglc_test_route and not sglc_drive:
        actions.append(Node(
            package='ev_autonomy', executable='sglc_test_path', output='screen',
            parameters=[{'route': sglc_test_route, 'map_directory': str(destination)}]))
    if recorder:
        inputs = [*collision_params, str(bridge_yaml), drive_config, destination / 'location.yaml',
                  destination / 'map.yaml', destination / 'map.pgm', destination / 'reference_trajectory.txt']
        if glim_profile:
            inputs.extend(folder / name for name in (
                'config.json', 'config_ros.json', 'config_sensors.json', 'config_preprocess.json',
                'config_odometry_cpu.json'))
        if controller_mode == 'mppi':
            inputs.append(mppi_file)
        if loop:
            inputs.extend([loop_file, share / 'config/navigation_loop.xml'])
        if recorded_route:
            inputs.append(recorded_route)
        elif not sglc_drive:
            inputs.append(share / 'config/navigation.xml')
        if sglc_drive:
            inputs.append(sglc_routes)
        inputs.extend(controller_overlays[1:])
        if floor_reference:
            floor = Path(floor_reference)
            inputs.extend([floor / 'map.yaml', floor / 'map.pgm'])
        if arg('gps_alignment'):
            inputs.append(arg('gps_alignment'))
        context_json = json.dumps(dict(controller=controller_mode, map_directory=str(destination), pose_parameters=pose_params,
                                       sglc_route=sglc_test_route or None, narrow_passages=narrow_passages,
                                       loop=loop, recorded_route_id=arg('recorded_route_id') if recorded_route else None))
        actions.append(ExecuteProcess(
            cmd=[sys.executable, recorder, '--trial', 'otonom', '--localization', localization,
                 '--launch-context', context_json, '--launch-files', *map(str, inputs)],
            name='rekam_otonom',
            output='screen', sigterm_timeout='35'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_directory'),
        DeclareLaunchArgument('reverse_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('approach_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('glim_odom_profile', default_value=''),
        DeclareLaunchArgument('sglc_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('narrow_passages', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sglc_test_route', default_value='', choices=['', 'putar', 'tangga', 'dalam']),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi']),
        DeclareLaunchArgument('with_map', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('with_lidar', default_value='false'),
        DeclareLaunchArgument('gps_port', default_value=''),
        DeclareLaunchArgument('preview_mount_rpy_deg', default_value='[0., 12.5, 0.]'),
        DeclareLaunchArgument('gps_alignment', default_value=''),
        DeclareLaunchArgument('localization', default_value=''),
        DeclareLaunchArgument('gps_antenna_offset_xy', default_value='[]'),
        DeclareLaunchArgument('drive_calibration', default_value=''),
        DeclareLaunchArgument('recorded_route_file', default_value=''),
        DeclareLaunchArgument('recorded_route_id', default_value='1'),
        DeclareLaunchArgument('recorded_floor_map', default_value=''),
        DeclareLaunchArgument('lingkar_teknik_loop', default_value='false'),
        DeclareLaunchArgument('autonomy_recorder', default_value=''),
        OpaqueFunction(function=start),
    ])
