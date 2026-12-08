"""CSV and passive-CAN formats for later motion analysis; no motor commands."""

import csv
import json
import math
from pathlib import Path

COMMAND_ID, STATUS_ID = 0x0CF11E00, 0x18F11000
TYPES = {
    'sensor_msgs/msg/Imu', 'sensor_msgs/msg/Joy', 'nav_msgs/msg/Odometry',
    'geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped', 'std_msgs/msg/Bool',
    'std_msgs/msg/String', 'rcl_interfaces/msg/Log',
    'sensor_msgs/msg/PointCloud2', 'sensor_msgs/msg/NavSatFix', 'geometry_msgs/msg/PointStamped',
}
TOPICS = ('/livox/lidar', '/livox/imu', '/joy', '/cmd_vel_joystick',
          '/joystick_manual/enabled', '/joystick_preview/cmd_vel',
          '/joystick_preview/enabled', '/cmd_vel_manual', '/tf', '/tf_static',
          '/glim_ros/odom', '/glim_ros/pose', '/rosout', '/diagnostics', '/parameter_events')
SENSOR_CORE = ('/livox/imu', '/livox/lidar', '/glim_ros/odom')
AUTONOMY_CORE = ('/navigation/odom',)
AUTONOMY_BAG_CORE = (*AUTONOMY_CORE, '/livox/lidar', '/livox/imu', '/tf')
POSE_TOPICS = {
    'lidar': ('/dteti_localization/pcl_pose', '/navigation/validated_lidar_pose'),
    'gps': ('/gps/fix', '/navigation/local_odometry_enu', '/navigation/validated_gps_pose'),
}
AUTONOMY_STATUS = ('/navigation/start_status', '/navigation/localization_status')
STEERING_TOPICS = ('/received_global_plan', '/lookahead_point', '/navigation/controller_velocity',
                   '/navigation/collision_checked', '/autonomy/normalized_demand', '/cmd_vel_selected')
GPS_TOPICS = ('/gps/fix', '/gps/heading', '/gps/raw')
AUTONOMY_TOPICS = (*AUTONOMY_BAG_CORE, *AUTONOMY_STATUS, '/joy', '/tf_static',
                   '/navigation/gps_position_xy', '/navigation/preview_path', '/plan', *STEERING_TOPICS,
                   '/lookahead_collision_arc', '/goal_pose', '/initialpose', '/navigation/jenis_permukaan',
                   '/control/selected_enabled', '/autonomy/requested',
                   '/autonomy/ready', '/control/mode', '/control/mode_reason',
                   '/navigation/confirmed_obstacles', '/navigation/stop_zone', '/navigation/approach_footprint',
                   '/local_costmap/costmap', '/local_costmap/costmap_updates',
                   '/parameter_events', '/rosout')
COMMON = ('receipt_ros_ns', 'receipt_monotonic_ns', 'topic', 'sensor_stamp_ns', 'frame_id')
SCHEMAS = {
    'imu': ('ax_raw', 'ay_raw', 'az_raw', 'gx_raw', 'gy_raw', 'gz_raw'),
    'joy': ('axes_json', 'buttons_json'),
    'commands': ('linear_x', 'linear_y', 'angular_z', 'enabled'),
    'events': ('value',),
    'odometry': ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'vx', 'vy', 'vz',
                 'speed_3d_mps', 'angular_x', 'angular_y', 'angular_z', 'child_frame_id'),
    'rosout': ('level', 'node', 'text'),
    'sensor_metadata': ('type', 'width', 'height', 'payload_bytes'),
}
GPS_FIELDS = ('latitude_deg', 'longitude_deg', 'altitude_m', 'fix_status', 'fix_valid',
              'covariance_type', 'position_covariance_m2_json')


def sensor_stamp(msg):
    header = getattr(msg, 'header', None)
    return (header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
            if header is not None else None)


def passive_frame(frame, ros_ns, monotonic_ns, unix_ns):
    data = bytes(frame.data)
    row = {'receipt_ros_ns': ros_ns, 'receipt_monotonic_ns': monotonic_ns,
           'receipt_unix_ns': unix_ns, 'kernel_timestamp_s': frame.timestamp,
           'id': frame.arbitration_id, 'data': data.hex(), 'dlc': frame.dlc,
           'extended': frame.is_extended_id, 'error': frame.is_error_frame,
           'remote': frame.is_remote_frame}
    if (frame.is_extended_id and not frame.is_error_frame and not frame.is_remote_frame
            and frame.dlc == 8 and len(data) == 8 and frame.arbitration_id in (COMMAND_ID, STATUS_ID)):
        a, b = (int.from_bytes(data[i:i+2], 'little') for i in (0, 2))
        row.update(a_hex=f'0x{a:04X}', b_hex=f'0x{b:04X}')
        if frame.arbitration_id == STATUS_ID:
            row.update(status=data[4], result_a=data[5], result_b=data[6], version=data[7],
                       healthy_v1=(a <= 4095 and b <= 4095 and data[4:] == bytes((0, 0, 0, 1))))
    return row


def completeness(topic_counts, trial, can_counts, localization='lidar'):
    """Check availability, never infer mechanical smoothness or safety."""
    required = ([*AUTONOMY_BAG_CORE, *POSE_TOPICS[localization],
                 *STEERING_TOPICS, '/control/mode', '/joy', '/control/selected_enabled']
                if trial == 'otonom' else list(SENSOR_CORE))
    if trial in ('joystick', 'hex-joystick'):
        required.append('/joy')
    if trial == 'joystick':
        required += ['/cmd_vel_joystick', '/joystick_manual/enabled']
    missing = [topic for topic in required if topic_counts.get(topic, {}).get('count', 0) < 2]
    if trial == 'otonom':
        for topic in (*AUTONOMY_STATUS, '/tf_static'):
            if not topic_counts.get(topic, {}).get('count', 0):
                missing.append(topic)
        if can_counts.get('replies', 0) >= 2 and can_counts.get('healthy_replies', 0) < 2:
            missing.append('Healthy CAN reply frames')
    if trial != 'sensors':
        if can_counts.get('commands', 0) < 2:
            missing.append('CAN command frames')
        if can_counts.get('replies', 0) < 2:
            missing.append('CAN reply frames')
    return missing


def metadata_counts(bag):
    import yaml
    raw = yaml.safe_load((Path(bag) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    return {item['topic_metadata']['name']: {
        'type': item['topic_metadata']['type'], 'count': item['message_count']}
        for item in raw['topics_with_message_count']}


class TrialCSV:
    """Preserve raw units, frames and both sensor/receipt clocks in CSV."""

    def __init__(self, folder, *, gps=False, autonomous=False):
        self.handles, self.writers, self.stats = [], {}, {}
        schemas = dict(SCHEMAS)
        if gps:
            schemas['gps'] = GPS_FIELDS
        if autonomous:
            schemas['lookahead'] = ('x_m', 'y_m', 'z_m')
        for name, fields in schemas.items():
            handle = (Path(folder) / (name + '.csv')).open('w', newline='')
            self.handles.append(handle)
            writer = csv.writer(handle)
            writer.writerow((*COMMON, *fields))
            self.writers[name] = writer

    def receive(self, topic, kind, msg, ros_ns, monotonic_ns):
        stamp = sensor_stamp(msg)
        stats = self.stats.setdefault(topic, {'count': 0, 'max_gap_seconds': 0.,
                                              'nonincreasing_stamps': 0, 'invalid_values': 0})
        stats['count'] += 1
        if stamp is not None:
            if stats.get('last_stamp_ns') is not None:
                gap = (stamp - stats['last_stamp_ns']) * 1e-9
                stats['max_gap_seconds'] = max(stats['max_gap_seconds'], gap)
                stats['nonincreasing_stamps'] += int(gap <= 0)
            stats.setdefault('first_stamp_ns', stamp)
            stats['last_stamp_ns'] = stamp
            stats['last_sensor_age_seconds'] = (ros_ns - stamp) * 1e-9
        stats['last_receipt_monotonic_ns'] = monotonic_ns
        common = (ros_ns, monotonic_ns, topic, stamp, getattr(getattr(msg, 'header', None), 'frame_id', ''))
        if kind == 'sensor_msgs/msg/Imu':
            a, g = msg.linear_acceleration, msg.angular_velocity
            values = (a.x, a.y, a.z, g.x, g.y, g.z)
            stats['invalid_values'] += int(not all(math.isfinite(v) for v in values))
            stats['last_values_finite'] = all(math.isfinite(v) for v in values)
            key = 'imu'
        elif kind == 'sensor_msgs/msg/Joy':
            key, values = 'joy', (json.dumps(list(msg.axes)), json.dumps(list(msg.buttons)))
        elif kind in ('geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped'):
            twist = getattr(msg, 'twist', msg)
            key, values = 'commands', (twist.linear.x, twist.linear.y, twist.angular.z, '')
        elif kind == 'std_msgs/msg/Bool':
            key, values = 'commands', ('', '', '', msg.data)
        elif kind == 'std_msgs/msg/String':
            key, values = 'events', (msg.data,)
            if topic == '/control/mode' and msg.data == 'AUTO':
                stats['auto_samples'] = stats.get('auto_samples', 0) + 1
        elif kind == 'sensor_msgs/msg/NavSatFix':
            numeric = math.isfinite(msg.latitude) and math.isfinite(msg.longitude)
            fix = (msg.status.status >= 0 and numeric and abs(msg.latitude) <= 90.
                   and abs(msg.longitude) <= 180.)
            stats['numeric_coordinates'] = stats.get('numeric_coordinates', 0) + int(numeric)
            stats['valid_fix_samples'] = stats.get('valid_fix_samples', 0) + int(fix)
            key, values = 'gps', (
                msg.latitude if math.isfinite(msg.latitude) else '',
                msg.longitude if math.isfinite(msg.longitude) else '',
                msg.altitude if math.isfinite(msg.altitude) else '', msg.status.status, fix,
                msg.position_covariance_type, json.dumps(list(msg.position_covariance)),
            )
        elif kind == 'geometry_msgs/msg/PointStamped':
            key, values = 'lookahead', (msg.point.x, msg.point.y, msg.point.z)
        elif kind == 'nav_msgs/msg/Odometry':
            p, q, v, w = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear, msg.twist.twist.angular
            key = 'odometry'
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z,
                      math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z), w.x, w.y, w.z, msg.child_frame_id)
            stats['last_values_finite'] = all(math.isfinite(v) for v in values[:-1])
            stats['invalid_values'] += int(not stats['last_values_finite'])
        elif kind == 'rcl_interfaces/msg/Log':
            key, values = 'rosout', (msg.level, msg.name, msg.msg)
        elif kind.startswith('sensor_msgs/msg/'):
            key, values = 'sensor_metadata', (kind, getattr(msg, 'width', ''),
                getattr(msg, 'height', ''), len(msg.data))
        else:
            raise ValueError('Unsupported CSV type: ' + kind)
        self.writers[key].writerow((*common, *values))

    def flush(self):
        for handle in self.handles:
            handle.flush()

    def close(self):
        for handle in self.handles:
            handle.close()
