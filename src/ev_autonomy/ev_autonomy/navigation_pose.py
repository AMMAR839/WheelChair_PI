"""Validate scan matches and publish planar navigation pose and odometry."""

import hashlib
import math
import os
from pathlib import Path
from collections import deque

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .gps_alignment import GpsAlignment, GpsSearchWindow


CONTROL_TOPICS = ('/control/selected_enabled', '/autonomy/requested')
GLIM_ODOMETRY_TOPIC = '/navigation_glim/odom'
SCAN_STAMP_TOLERANCE_NS = 1_000_000  # Match the same scan despite GLIM's floating-point round trip.


def stamp_nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def exact_scan_stamp(stamp, scan_stamps):
    target = stamp_nanoseconds(stamp)
    nearest = min(scan_stamps, key=lambda candidate: abs(stamp_nanoseconds(candidate) - target),
                  default=stamp)
    return nearest if abs(stamp_nanoseconds(nearest) - target) <= SCAN_STAMP_TOLERANCE_NS else stamp


def transform(stamp, parent, child, xyz, quat):
    result = TransformStamped()
    result.header.stamp, result.header.frame_id, result.child_frame_id = stamp, parent, child
    t, q = result.transform.translation, result.transform.rotation
    t.x, t.y, t.z = map(float, xyz)
    q.x, q.y, q.z, q.w = map(float, quat)
    return result


def angle_delta(value, reference):
    delta = value - reference
    return math.atan2(math.sin(delta), math.cos(delta))


def pose_values(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    xyz, quat = np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(xyz).all() or not .99 <= np.linalg.norm(quat) <= 1.01:
        return None
    return xyz, Rotation.from_quat(quat)


def odom_alignment(global_pose, local_pose):
    x, y, yaw = global_pose
    local_x, local_y, local_yaw = local_pose
    heading = angle_delta(yaw, local_yaw)
    c, s = math.cos(heading), math.sin(heading)
    return x - c * local_x + s * local_y, y - s * local_x - c * local_y, heading


class NavigationPose(Node):
    def __init__(self):
        super().__init__('navigation_pose')
        self.trace_pose = os.environ.get('EV_TRACE_POSE') == '1'
        self.match_frame = self.declare_parameter('match_frame', 'dteti_saved_map').value
        self.translation = np.asarray(self.declare_parameter(
            'mount_translation', [-.20, 0., 1.53]).value, dtype=float)
        rpy = self.declare_parameter('mount_rpy_deg', [0., 0., 0.]).value
        if self.translation.shape != (3,) or not np.isfinite(self.translation).all():
            raise ValueError('Invalid translation from base_link to LiDAR')
        self.mount = Rotation.from_euler('xyz', rpy, degrees=True)
        self.glim_odometry = self.declare_parameter('glim_odometry', False).value
        self.local_samples = deque(maxlen=24)
        self.scan_stamps = deque(maxlen=12)
        self.map_correction = None
        self.pending_match = None
        if self.glim_odometry:
            extrinsic = np.asarray(self.declare_parameter(
                'lidar_to_imu', [.011, .02329, -.04412, 0., 0., 0., 1.]).value)
            if (extrinsic.shape != (7,) or not np.isfinite(extrinsic).all()
                    or not .99 <= np.linalg.norm(extrinsic[3:]) <= 1.01):
                raise ValueError('Invalid GLIM LiDAR-to-IMU extrinsic')
            self.imu_translation = self.translation + self.mount.apply(extrinsic[:3])
            self.imu_mount = self.mount * Rotation.from_quat(extrinsic[3:])
            self.create_subscription(Odometry, GLIM_ODOMETRY_TOPIC, self.receive_local_odom, 5)
            self.create_subscription(Header, '/navigation/lidar_stamp', self.receive_lidar_stamp,
                                     qos_profile_sensor_data)
        self.preview_reacquire = self.declare_parameter('preview_reacquire', False).value
        self.require_seed = self.declare_parameter('require_seed', False).value
        self.seed = None
        self.origin = None
        self.previous = None
        self.last_match = None
        self.recovery = None
        self.anchor_samples = deque(maxlen=4)
        self.anchor_after = 0.
        self.velocity = np.zeros(3)
        self.tf = TransformBroadcaster(self)
        self.fixed = StaticTransformBroadcaster(self)
        self.fixed.sendTransform(transform(self.get_clock().now().to_msg(), 'base_link',
                                           'livox_frame', self.translation, self.mount.as_quat()))
        self.odom = self.create_publisher(Odometry, '/navigation/odom', 5)
        self.validated = self.create_publisher(PoseWithCovarianceStamped,
                                               '/navigation/validated_lidar_pose', 5)
        self.create_subscription(PoseWithCovarianceStamped, '/dteti_localization/pcl_pose',
                                 self.pose, 1 if self.require_seed else 5)
        if self.require_seed:
            self.create_subscription(PoseWithCovarianceStamped,
                                     '/dteti_localization/initialpose', self.reset, 5)
        else:
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reset, 5)
        self.status = self.create_publisher(
            String, '/navigation/localization_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.terrain = None
        folder = self.declare_parameter('terrain_directory', '').value
        self.gps_window = None
        self.control = {}
        recover_short_gap = self.declare_parameter('recover_short_pose_gap', False).value
        alignment_path = self.declare_parameter('recovery_gps_alignment', '').value
        if self.require_seed and alignment_path:
            alignment = GpsAlignment.load(alignment_path, Path(folder) / 'reference_trajectory.txt')
            if not 0. < alignment.p95_residual_m <= 6.:
                raise ValueError('GPS alignment is too uncertain for localization recovery')
            self.gps_window = GpsSearchWindow(alignment)
            self.create_subscription(NavSatFix, '/gps/fix', self.receive_gps, qos_profile_sensor_data)
        self.can_recover = self.require_seed and (recover_short_gap or self.gps_window is not None)
        if self.can_recover:
            for topic in CONTROL_TOPICS:
                self.create_subscription(Bool, topic, lambda msg, t=topic: self.receive_control(t, msg), 1)
        if folder and (Path(folder) / 'terrain_labels.npz').is_file():
            try:
                with np.load(Path(folder) / 'terrain_labels.npz') as data:
                    checksum = hashlib.sha256((Path(folder) / 'map.pgm').read_bytes()).hexdigest()
                    labels, origin, res = data['labels'], data['origin'], float(data['resolution'])
                    if (str(data['map_hash']) != checksum or labels.ndim != 2
                            or labels.size == 0 or not np.isin(labels, [0, 1, 2]).all()
                            or origin.shape != (2,) or not np.isfinite(origin).all()
                            or not math.isfinite(res) or res <= 0):
                        raise ValueError('Invalid terrain layer or map checksum')
                    self.terrain = labels, origin, res
            except (OSError, ValueError, KeyError) as error:
                self.get_logger().warning(f'Terrain labels unavailable: {error}')
        self.surface = self.create_publisher(String, '/navigation/jenis_permukaan', 1)
        self.state = None
        self.set_status('WAITING_FOR_SEED' if self.require_seed else 'MATCHING')
        self.create_timer(.2, self.check_tracking)

    def set_status(self, state):
        if self.state != state:
            if state != 'TRACKING':
                self.surface.publish(String(data='belum_diketahui'))
            self.state = state
            self.status.publish(String(data=state))
            hints = {
                'WAITING_FOR_SEED': 'Klik posisi LiDAR dan tarik panah searah kursi di RViz.',
                'MATCHING': 'Tahan kursi diam sebentar agar beberapa scan dapat dicocokkan.',
                'NO_MATCH': 'Belum ada kecocokan stabil. Periksa scan LiDAR dan posisi awal.',
                'SEED_MISMATCH': 'Scan terlalu jauh dari perkiraan. Cocokkan posisi dan arah dengan patokan fisik.',
                'LOST': ('Tunggu pemulihan pose LiDAR saat kendali netral, '
                         'atau ulangi 2D Pose Estimate.' if self.can_recover else
                         'Periksa aliran LiDAR lalu ulangi 2D Pose Estimate.'),
                'TRACKING': 'Posisi diterima. Lihat status Nav2 start untuk kesiapan rute.',
            }
            self.get_logger().info(f'Localization: {state}. {hints.get(state, "")}')

    def check_tracking(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.previous is None:
            if self.require_seed and self.state == 'MATCHING' and now - self.anchor_after > 5.:
                self.set_status('NO_MATCH')
            return
        if (now - self.previous[0] > .7 or self.glim_odometry and (
                not self.local_samples or now - self.local_samples[-1][0] > .35)):
            self.lose_tracking()

    def lose_tracking(self):
        self.map_correction = None
        self.pending_match = None
        self.set_status('LOST')
        if self.require_seed:
            if self.can_recover and self.last_match is not None:
                self.recovery = self.previous[0], self.last_match, self.origin
            self.seed = None
            self.origin = self.previous = None
            self.last_match = None
            self.anchor_samples.clear()
            self.velocity.fill(0.)

    def reset(self, msg):
        if self.require_seed:
            values = pose_values(msg)
            if msg.header.frame_id != self.match_frame or values is None:
                return
            self.seed = values
        self.origin = self.previous = None
        self.map_correction = None
        self.pending_match = None
        self.last_match = self.recovery = None
        self.velocity.fill(0.)
        self.anchor_samples.clear()
        # Allow the localization node to consume the seed before using its
        # output, including scan updates that were already in flight.
        self.anchor_after = self.get_clock().now().nanoseconds * 1e-9 + .30
        self.set_status('MATCHING')

    def settle_anchor(self, timestamp, x, y, yaw):
        if timestamp < self.anchor_after:
            return False
        if self.anchor_samples and timestamp <= self.anchor_samples[-1][0]:
            return False
        self.anchor_samples.append((timestamp, x, y, yaw))
        if len(self.anchor_samples) < self.anchor_samples.maxlen:
            return False
        if timestamp - self.anchor_samples[0][0] > 1.25:
            return False
        return all(math.hypot(x - prev_x, y - prev_y) <= .27
                   and abs(angle_delta(yaw, prev_yaw)) <= .12
                   for _, prev_x, prev_y, prev_yaw in self.anchor_samples)

    def receive_gps(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.gps_window.receive(msg, now, self.count_publishers('/gps/fix') == 1)

    def receive_control(self, topic, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.control[topic] = msg.data, now
        if msg.data and self.recovery is not None:
            self.anchor_samples.clear()

    def recovery_source(self, now, xyz, lidar_rotation):
        if self.recovery is None:
            return None
        last_stamp, (last_xyz, last_rotation), _ = self.recovery
        gap = now - last_stamp
        if not 0. <= gap <= 10.:
            return None
        for topic in CONTROL_TOPICS:
            enabled, stamp = self.control.get(topic, (True, now))
            if enabled or not 0. <= now - stamp <= .25 or self.count_publishers(topic) != 1:
                return None
        delta = xyz - last_xyz
        xy_shift = math.hypot(*delta[:2])
        rotation_shift = (last_rotation.inv() * lidar_rotation).magnitude()
        if xy_shift > .60 or abs(delta[2]) > .25 or rotation_shift > .26:
            return None
        gps_publishers = self.count_publishers('/gps/fix') if self.gps_window is not None else 0
        if gps_publishers > 1:
            return None
        estimate = self.gps_window.estimate(now) if gps_publishers == 1 else None
        if estimate is None:
            # Allow only a short interruption near the last validated scan match.
            if gap <= 1.6 and xy_shift <= .18 and abs(delta[2]) <= .12 and rotation_shift <= .10:
                return 'scan konsisten dekat pose terakhir'
            return None
        center, scatter = estimate
        limit = self.gps_window.alignment.p95_residual_m + scatter
        if scatter <= 3. and math.hypot(*(xyz[:2] - center)) <= limit:
            return 'diperiksa dengan GPS'
        return None

    def receive_lidar_stamp(self, msg):
        if msg.frame_id == 'livox_frame':
            self.scan_stamps.append(msg.stamp)

    def receive_local_odom(self, msg):
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'mid360_imu'
                or self.count_publishers(GLIM_ODOMETRY_TOPIC) != 1):
            return
        # TF interpolates at the original LiDAR stamp. A rounded stamp even a
        # few nanoseconds earlier can require waiting for the following scan.
        stamp = exact_scan_stamp(msg.header.stamp, self.scan_stamps)
        timestamp = stamp.sec + stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        values = pose_values(msg)
        if values is None or not -.05 <= now - timestamp <= .35:
            return
        xyz, imu_rotation = values
        rotation = imu_rotation * self.imu_mount.inv()
        x, y, _ = xyz - rotation.apply(self.imu_translation)
        heading = rotation.apply([1., 0., 0.])
        yaw = math.atan2(heading[1], heading[0])
        speed = (0., 0., 0.)
        if self.local_samples:
            previous_time, (previous_x, previous_y, previous_yaw) = self.local_samples[-1]
            dt = timestamp - previous_time
            if dt <= 0.:
                return
            dx, dy = x - previous_x, y - previous_y
            turn = angle_delta(yaw, previous_yaw)
            if dt > .45 or math.hypot(dx, dy) > .14 + 1.2 * dt or abs(turn) > .16 + dt:
                self.local_samples.clear()
                if self.previous is not None:
                    self.lose_tracking()
            else:
                c, s = math.cos(yaw), math.sin(yaw)
                speed = ((dx * c + dy * s) / dt, (-dx * s + dy * c) / dt, turn / dt)
        self.local_samples.append((timestamp, (x, y, yaw)))
        if self.pending_match is not None:
            pending, self.pending_match = self.pending_match, None
            self.pose(pending)
        correction = None
        if self.map_correction is not None:
            if now - self.previous[0] > .7:
                self.lose_tracking()
            else:
                correction = self.map_correction
        self.publish_odometry(stamp, (x, y, 0.), yaw, speed, correction)

    def publish_odometry(self, stamp, position, yaw, speed, alignment):
        orientation = Rotation.from_euler('z', yaw).as_quat()
        transforms = [transform(stamp, 'odom', 'base_link', position, orientation)]
        if alignment is not None:
            ox, oy, oyaw = alignment
            transforms.append(transform(stamp, 'map', 'odom', (ox, oy, 0.),
                                        Rotation.from_euler('z', oyaw).as_quat()))
        self.tf.sendTransform(transforms)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_link'
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y, p.z = map(float, position)
        q.x, q.y, q.z, q.w = map(float, orientation)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = map(float, speed)
        self.odom.publish(odom)

    def pose(self, msg):
        stamp = msg.header.stamp
        timestamp = stamp.sec + stamp.nanosec * 1e-9
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns * 1e-9
        if self.trace_pose:
            scan_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            self.get_logger().info(f'POSE_TRACE stage=validator_receive scan_ns={scan_ns} ros_ns={now_ns}')
        age = now - timestamp
        if msg.header.frame_id != self.match_frame:
            return
        if self.require_seed and self.seed is not None and self.origin is None:
            # Results from scans already in flight can still arrive after an
            # RViz pose reset. They belong to the previous match window.
            if timestamp < self.anchor_after:
                return
        if not -.05 <= age <= .45:
            self.get_logger().warning(f'Pose LiDAR ditolak karena umur timestamp {age:.3f} s',
                                      throttle_duration_sec=2.)
            return
        values = pose_values(msg)
        if values is None:
            return
        xyz, lidar_rotation = values
        recovering = self.require_seed and self.seed is None
        if recovering:
            recovery_source = self.recovery_source(now, xyz, lidar_rotation)
            if recovery_source is None:
                self.anchor_samples.clear()
                return
        elif self.require_seed and self.origin is None:
            seed_xyz, seed_rotation = self.seed
            delta = xyz - seed_xyz
            xy_error = math.hypot(*delta[:2])
            rotation_error = (seed_rotation.inv() * lidar_rotation).magnitude()
            if (xy_error > 1.5 or abs(delta[2]) > .55
                    or rotation_error > math.radians(30.)):
                self.anchor_samples.clear()
                self.get_logger().warning(
                    f'Pose awal LiDAR berbeda dari estimasi RViz: XY {xy_error:.2f} m, '
                    f'Z {delta[2]:+.2f} m, orientasi {math.degrees(rotation_error):.1f} derajat',
                    throttle_duration_sec=2.)
                self.set_status('SEED_MISMATCH')
                return
        rotation = lidar_rotation * self.mount.inv()
        x, y, _ = xyz - rotation.apply(self.translation)
        heading = rotation.apply([1., 0., 0.])
        yaw = math.atan2(heading[1], heading[0])
        if self.glim_odometry:
            sample_time, local_pose = min(self.local_samples, key=lambda entry: abs(entry[0] - timestamp),
                                          default=(math.inf, None))
            # GLIM and NDT consume the same scan. Allow stamp rounding from GLIM's floating-point time.
            if abs(sample_time - timestamp) > .001:
                if not self.local_samples or self.local_samples[-1][0] < timestamp:
                    self.pending_match = msg
                return
            if now - self.local_samples[-1][0] > .35:
                return
        if self.previous is not None:
            t0, x0, y0, yaw0 = self.previous
            dt = timestamp - t0
            if dt <= 0.:
                return
            if self.require_seed and dt > .7:
                self.lose_tracking()
                return
            dx, dy, turn = x - x0, y - y0, angle_delta(yaw, yaw0)
            if math.hypot(dx, dy) > .14 + 1.2 * min(dt, .45) or abs(turn) > .16 + min(dt, .45):
                if self.preview_reacquire and dt > .7:
                    self.origin = self.previous = None
                    self.velocity.fill(0.)
                    self.anchor_samples.clear()
                    self.get_logger().warning('Preview pose lost; waiting for stable scan matches')
                    return
                self.get_logger().warning('Scan pose rejected due to position/heading jump',
                                          throttle_duration_sec=2.)
                return
            if dt <= .5:
                speed = np.array([(dx * math.cos(yaw) + dy * math.sin(yaw)) / dt,
                                  (-dx * math.sin(yaw) + dy * math.cos(yaw)) / dt,
                                  turn / dt])
                self.velocity += .3 * (speed - self.velocity)
            else:
                self.velocity.fill(0.)
        if self.origin is None:
            if not self.settle_anchor(timestamp, x, y, yaw):
                return
            if recovering:
                self.origin = self.recovery[2]
                self.seed, self.recovery = values, None
                self.get_logger().info(
                    f'Pose LiDAR pulih ({recovery_source}). Tunggu Nav2 siap, lalu tekan Y lagi.')
            else:
                self.origin = x, y, yaw
                self.get_logger().info('Navigation anchor set from stable scan matches')
        self.previous = timestamp, x, y, yaw
        self.last_match = values
        if self.glim_odometry:
            self.map_correction = odom_alignment((x, y, yaw), local_pose)
        else:
            ox, oy, oyaw = self.origin
            dx, dy = x - ox, y - oy
            delta = (dx * math.cos(oyaw) + dy * math.sin(oyaw),
                     -dx * math.sin(oyaw) + dy * math.cos(oyaw), 0.)
            self.publish_odometry(stamp, delta, angle_delta(yaw, oyaw), self.velocity, self.origin)
        self.validated.publish(msg)
        self.set_status('TRACKING')
        label = 'belum_diketahui'
        if self.terrain is not None:
            labels, origin, res = self.terrain
            col, row = math.floor((x-origin[0])/res), math.floor((y-origin[1])/res)
            if 0 <= row < labels.shape[0] and 0 <= col < labels.shape[1]:
                label = ('belum_diketahui', 'indikasi_datar', 'variasi_tinggi')[labels[row, col]]
        self.surface.publish(String(data=label))


def main():
    rclpy.init()
    node = NavigationPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
