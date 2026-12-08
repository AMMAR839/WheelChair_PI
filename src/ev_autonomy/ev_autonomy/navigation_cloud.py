"""Publish direct MID360 returns and confirmed markings for navigation."""

from collections import deque
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


MARKING_NEIGHBOR_RADIUS_M = .15
MARKING_MIN_NEIGHBORS = 3  # Includes the return being checked.
MARKING_MATCH_RADIUS_M = .12
MARKING_TF_WAIT_S = .35
MARKING_MAX_SCAN_AGE_S = .40


def point_records(message):
    fields = {field.name: field for field in message.fields}
    xyz = [fields.get(axis) for axis in ('x', 'y', 'z')]
    step = message.point_step
    if any(field is None or field.datatype != PointField.FLOAT32 or field.count != 1
           or field.offset + 4 > step for field in xyz):
        raise ValueError('Expected x, y, z as float32 fields')
    shape = (message.height, message.width)
    strides = (message.row_step, step)
    if message.row_step < message.width * step or len(message.data) < message.height * message.row_step:
        raise ValueError('Invalid point cloud dimensions')
    fmt = '>f4' if message.is_bigendian else '<f4'
    layout = np.dtype(dict(names=['x', 'y', 'z'], formats=[fmt] * 3,
                           offsets=[field.offset for field in xyz], itemsize=step))
    return np.ndarray(shape, dtype=layout, buffer=message.data, strides=strides)


def select_returns(message, mask):
    step = message.point_step
    width = int(mask.sum())
    raw = np.ndarray((message.height, message.width), dtype=f'V{step}',
                     buffer=message.data, strides=(message.row_step, step))
    return PointCloud2(
        header=message.header, height=1, width=width, fields=message.fields,
        is_bigendian=message.is_bigendian, point_step=step, row_step=width * step,
        data=raw[mask.reshape(raw.shape)].tobytes(), is_dense=True,
    )


def valid_returns(message):
    """Remove missing measurements before TF moves the origin into the stop zone."""
    if message.header.frame_id != 'livox_frame':
        raise ValueError('Expected the MID360 point cloud in livox_frame')
    if not message.width or not message.height:
        return None
    points = point_records(message)
    valid = (np.isfinite(points['x']) & np.isfinite(points['y']) & np.isfinite(points['z']) &
             ((points['x'] != 0.) | (points['y'] != 0.) | (points['z'] != 0.)))
    return select_returns(message, valid) if valid.any() else None


def clustered_returns(points):
    """Select returns supported by distinct nearby positions on the costmap plane."""
    xy, inverse = np.unique(points[:, :2], axis=0, return_inverse=True)
    if len(xy) < MARKING_MIN_NEIGHBORS:
        return np.zeros(len(points), dtype=bool)
    distances, _ = cKDTree(xy).query(
        xy, k=[MARKING_MIN_NEIGHBORS], distance_upper_bound=MARKING_NEIGHBOR_RADIUS_M)
    return np.isfinite(distances[:, 0])[inverse.ravel()]


def confirmed_returns(points, previous):
    """Require spatial support in the overlapping portions of both scans."""
    distances, _ = cKDTree(points).query(previous, distance_upper_bound=MARKING_MATCH_RADIUS_M)
    overlap = previous[np.isfinite(distances)]
    support = overlap[clustered_returns(overlap)]
    distances, _ = cKDTree(support).query(points, distance_upper_bound=MARKING_MATCH_RADIUS_M)
    matched = np.flatnonzero(np.isfinite(distances))
    return matched[clustered_returns(points[matched])]


class NavigationCloud(Node):
    def __init__(self):
        super().__init__('navigation_cloud')
        self.output = self.create_publisher(
            PointCloud2, '/navigation/lidar_returns', qos_profile_sensor_data)
        self.marking = self.create_publisher(
            PointCloud2, '/navigation/confirmed_obstacles', qos_profile_sensor_data)
        self.scan_stamp = self.create_publisher(Header, '/navigation/lidar_stamp', qos_profile_sensor_data)
        self.minimum_height = self.declare_parameter('marking_min_height', .14).value
        self.maximum_height = self.declare_parameter('marking_max_height', 1.9).value
        self.marking_range = self.declare_parameter('marking_range', 4.0).value
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pending = deque(maxlen=4)
        self.previous = None
        self.create_timer(.025, self.publish_confirmed)
        self.create_subscription(
            PointCloud2, '/livox/lidar', self.receive, qos_profile_sensor_data)

    def receive(self, message):
        try:
            filtered = valid_returns(message)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)
            return
        if filtered is not None:
            self.scan_stamp.publish(filtered.header)
            self.output.publish(filtered)
            self.pending.append(filtered)
        else:
            self.get_logger().warning('MID360 cloud has no valid returns', throttle_duration_sec=2.)

    def publish_confirmed(self):
        if not self.pending:
            return
        cloud = self.pending[0]
        timestamp = Time.from_msg(cloud.header.stamp)
        age = (self.get_clock().now() - timestamp).nanoseconds * 1e-9
        if not -.05 <= age < MARKING_MAX_SCAN_AGE_S:
            self.pending.popleft()
            return
        try:
            transform = self.tf.lookup_transform('odom', cloud.header.frame_id, timestamp)
        except TransformException:
            # Localization publishes odom slightly after the scan. Never hold
            # up the direct collision-monitor stream while waiting for TF.
            if age >= MARKING_TF_WAIT_S:
                self.pending.popleft()
                self.previous = None
                self.get_logger().warning(
                    'Dropping costmap marking scan without timestamped odom TF',
                    throttle_duration_sec=2.)
            return
        self.pending.popleft()
        records = point_records(cloud)
        xyz = np.column_stack([records[axis].ravel() for axis in 'xyz'])
        q, t = transform.transform.rotation, transform.transform.translation
        world = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(xyz)
        world += [t.x, t.y, t.z]
        height = world[:, 2]
        candidates = np.flatnonzero(
            (height >= self.minimum_height) & (height <= self.maximum_height)
            & (np.einsum('ij,ij->i', xyz, xyz) <= self.marking_range**2))
        hits = world[candidates]
        clustered = clustered_returns(hits)
        hits, candidates = hits[clustered], candidates[clustered]
        previous = self.previous
        self.previous = timestamp, hits
        if (previous is None or not len(hits) or not len(previous[1])
                or not 0. < (timestamp - previous[0]).nanoseconds * 1e-9 <= .25):
            return
        # Confirm in odom coordinates so driving and turning do not shift a
        # stationary object between the two scans. Keep original sensor data.
        selected = np.zeros(cloud.width, dtype=bool)
        selected[candidates[confirmed_returns(hits, previous[1])]] = True
        if selected.any():
            self.marking.publish(select_returns(cloud, selected))


def main():
    rclpy.init()
    node = NavigationCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
