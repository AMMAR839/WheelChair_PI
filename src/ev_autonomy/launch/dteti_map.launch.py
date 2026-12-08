"""Load the DTETI reference map and optional joystick and localization previews."""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    folder = Path(LaunchConfiguration('map_directory').perform(context)).expanduser().resolve()
    for name in ('map.yaml','map.pgm','map.pcd','reference_trajectory.txt','location.yaml'):
        if not (folder/name).is_file():
            raise RuntimeError('DTETI asset missing: '+str(folder/name))
    with_localization = LaunchConfiguration('with_localization').perform(context).lower() == 'true'
    validated_pose = LaunchConfiguration('validated_pose').perform(context).lower() == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    actions = []
    if with_localization:
        profile = yaml.safe_load((folder / 'location.yaml').read_text())
        config = Path(get_package_share_directory('lidar_localization_ros2')) / 'param/localization.yaml'
        # Keep scan matching within the pose freshness budget during Nav2.
        nav2_scan_filter = {'voxel_leaf_size': .30, 'scan_max_range': 45.,
                            'publish_path': False} if validated_pose else {}
        actions.append(LifecycleNode(
            package='lidar_localization_ros2', executable='lidar_localization_node',
            namespace='dteti_localization', name='lidar_localization', output='screen',
            parameters=[str(config), {
                'map_path': str(folder / 'map.pcd'), 'use_pcd_map': True,
                'global_frame_id': profile['saved_map_frame'],
                'base_frame_id': 'dteti_live_lidar',
                'set_initial_pose': False, 'use_odom': False, 'use_imu': False,
                'enable_debug': False, 'require_scan_match': True, 'use_sim_time': use_sim_time,
                **nav2_scan_filter,
            }], remappings=[('cloud', LaunchConfiguration('cloud_topic'))]))
        # This stock lifecycle node does not provide the Nav2 bond protocol.
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='dteti_localization_lifecycle', output='screen',
            parameters=[{'autostart': True, 'bond_timeout': 0.0,
                         'node_names': ['/dteti_localization/lidar_localization'],
                         'use_sim_time': use_sim_time}]))
    actions.extend([
        Node(package='nav2_map_server', executable='map_server', name='dteti_map_server',
             parameters=[{'yaml_filename':str(folder/'map.yaml'), 'frame_id':'map',
                          'topic_name':'map', 'use_sim_time':use_sim_time}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='dteti_map_lifecycle', parameters=[{'autostart':True,
                 'node_names':['dteti_map_server'], 'use_sim_time':use_sim_time}], output='screen'),
    ])
    map_view = Node(package='ev_autonomy', executable='dteti_map_view', name='dteti_map_view',
             parameters=[{'map_directory':str(folder), 'with_localization':with_localization,
                          'select_goals': ParameterValue(
                              LaunchConfiguration('select_goals'), value_type=bool),
                          'validated_pose': validated_pose,
                          'with_gps_pose': ParameterValue(
                              LaunchConfiguration('with_gps_pose'), value_type=bool),
                          'gps_alignment': ParameterValue(
                              LaunchConfiguration('gps_alignment'), value_type=str),
                          'use_sim_time':use_sim_time}], output='screen')
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        config = str(Path(get_package_share_directory('ev_autonomy'))/'config/dteti.rviz')
        display = {'QT_QPA_PLATFORM': 'xcb', 'QT_X11_NO_MITSHM': '1',
                   'QT_ENABLE_HIGHDPI_SCALING': '0'} if os.environ.get('DISPLAY') else {}
        rviz_node = Node(package='rviz2', executable='rviz2', arguments=['-d',config],
                         parameters=[{'use_sim_time':use_sim_time}], additional_env=display,
                         output='screen')
        # The 2D map can arrive before its reference TF. Open RViz only after
        # MapView has published the static transforms and the reference path.
        ready_marker = b'DTETI reference map loaded.'
        tail = b''
        opened = False

        def open_rviz(event):
            nonlocal tail, opened
            if opened:
                return None
            chunk = tail + event.text
            if ready_marker in chunk:
                opened = True
                return [rviz_node]
            tail = chunk[-(len(ready_marker) - 1):]
            return None

        actions.append(RegisterEventHandler(OnProcessIO(
            target_action=map_view, on_stdout=open_rviz, on_stderr=open_rviz)))
    actions.append(map_view)
    if LaunchConfiguration('with_joystick').perform(context).lower() == 'true':
        launch = Path(get_package_share_directory('canbus_cmd_vel'))/'launch/joystick_modes.launch.py'
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
            launch_arguments={'with_can':'false','enable_motion':'false',
                              'allow_autonomy':'false'}.items()))
    return actions


def generate_launch_description():
    assets = str(Path(get_package_share_directory('ev_autonomy'))/'maps/dteti')
    return LaunchDescription([
        DeclareLaunchArgument('map_directory', default_value=assets),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('with_joystick', default_value='false'),
        DeclareLaunchArgument('with_localization', default_value='false'),
        DeclareLaunchArgument('with_gps_pose', default_value='false'),
        DeclareLaunchArgument('cloud_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('validated_pose', default_value='false'),
        DeclareLaunchArgument('select_goals', default_value='true'),
        DeclareLaunchArgument('gps_alignment', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
