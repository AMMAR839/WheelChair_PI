from collections import deque
import struct
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip('rclpy')

from geometry_msgs.msg import TransformStamped
from rclpy.clock import ClockType
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformException

from ev_autonomy.navigation_cloud import NavigationCloud, clustered_returns, confirmed_returns, valid_returns
from ev_autonomy.navigation_pose import exact_scan_stamp


def test_malformed_returns_do_not_enter_stop_zone():
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate(('x', 'y', 'z'))]
    fields.append(PointField(name='tag', offset=12, datatype=PointField.UINT32, count=1))
    missing = struct.pack('<fffI', 0., 0., 0., 17)
    invalid = struct.pack('<fffI', 1., float('nan'), 0., 18)
    floor = struct.pack('<fffI', 1., 0., -.2, 19)
    close_obstacle = struct.pack('<fffI', .18, 0., 0., 20)
    message = PointCloud2(width=2, height=2, fields=fields, point_step=16, row_step=36,
                          data=missing + floor + b'pad!' + invalid + close_obstacle + b'pad!')
    message.header.frame_id = 'livox_frame'
    message.header.stamp.sec = 42

    result = valid_returns(message)

    assert (result.height, result.width, result.row_step) == (1, 2, 32)
    assert result.header == message.header
    assert result.fields == message.fields
    assert bytes(result.data) == floor + close_obstacle
    assert bytes(message.data).startswith(missing)


def test_cloud_without_returns_does_not_refresh_navigation():
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate(('x', 'y', 'z'))]
    message = PointCloud2(width=1, height=1, fields=fields,
                          point_step=12, row_step=12, data=b'\0' * 12)
    message.header.frame_id = 'livox_frame'
    assert valid_returns(message) is None


def test_scan_without_odom_tf_reaches_monitor_but_never_marks_costmap():
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate('xyz')]
    message = PointCloud2(width=1, height=1, fields=fields, point_step=12, row_step=12,
                          data=struct.pack('<fff', 1.5, 0., .4))
    message.header.frame_id = 'livox_frame'
    message.header.stamp.sec = 10
    clock = Mock()
    clock.now.side_effect = [Time(nanoseconds=10_240_000_000, clock_type=ClockType.ROS_TIME),
                             Time(nanoseconds=10_360_000_000, clock_type=ClockType.ROS_TIME)]
    node = SimpleNamespace(pending=deque(), previous=object(), marking=Mock(), output=Mock(),
                           scan_stamp=Mock(),
                           tf=Mock(), get_logger=Mock(), get_clock=lambda: clock)
    node.tf.lookup_transform.side_effect = TransformException('odom TF delayed')

    NavigationCloud.receive(node, message)
    node.output.publish.assert_called_once()
    node.scan_stamp.publish.assert_called_once_with(message.header)
    NavigationCloud.publish_confirmed(node)
    assert len(node.pending) == 1
    NavigationCloud.publish_confirmed(node)

    assert not node.pending
    assert node.previous is None
    node.marking.publish.assert_not_called()


def test_glim_transform_uses_exact_stamp_without_snapping_to_another_scan():
    scan = Time(nanoseconds=1_796_566_000_100_000_025).to_msg()
    rounded = Time(nanoseconds=1_796_566_000_099_999_924).to_msg()
    previous = Time(nanoseconds=1_796_566_000_000_000_025).to_msg()
    assert exact_scan_stamp(rounded, [previous, scan]) == scan
    assert exact_scan_stamp(rounded, [previous]) == rounded


def test_marking_requires_spatial_support_even_for_many_repeated_returns():
    scattered = [(float(i) * .3, 0., .4) for i in range(11)]
    duplicate = [(1.8, 1., .4)] * 4
    compact = [(1.2, .5, .4), (1.24, .52, .5), (1.27, .5, .6)]
    assert clustered_returns(np.array(scattered + duplicate + compact)).tolist() == (
        [False] * (len(scattered) + len(duplicate)) + [True] * len(compact))


def test_marking_does_not_expand_one_overlapping_return_into_an_obstacle():
    previous = np.array([(1., 0., .4), (.91, -.04, .4), (.91, .04, .4)])
    points = np.array([(1.09, -.02, .4), (1.09, 0., .4), (1.09, .02, .4)])
    assert clustered_returns(previous).all() and clustered_returns(points).all()
    assert confirmed_returns(points, previous).size == 0
    assert confirmed_returns(previous, previous).tolist() == [0, 1, 2]


def test_marking_filters_an_isolated_return_and_tracks_world_position():
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate(('x', 'y', 'z'))]
    first = struct.pack('<12f', 2., 0., .4, 2., .04, .4, 2., .08, .4, 1., 0., .4)
    first += struct.pack('<9f', 2.5, .5, .4, 2.54, .5, .4, 2.58, .5, .4)
    repeated = struct.pack('<9f', 1.8, 0., .4, 1.8, .04, .4, 1.8, .08, .4)
    isolated = struct.pack('<3f', .8, 0., .4)
    # In odom, only the first point in this cluster has a previous match.
    partially_matched = struct.pack('<9f', 2.48, .5, .4, 2.51, .5, .4, 2.55, .5, .4)
    second = repeated + isolated + partially_matched
    clouds = [PointCloud2(width=len(data) // 12, height=1, fields=fields, point_step=12,
                          row_step=len(data), data=data) for data in (first, second)]
    transforms = [TransformStamped(), TransformStamped()]
    for i, (cloud, transform) in enumerate(zip(clouds, transforms)):
        cloud.header.frame_id = 'livox_frame'
        cloud.header.stamp.sec = 10
        cloud.header.stamp.nanosec = i * 100_000_000
        transform.transform.translation.x = i * .2
        transform.transform.rotation.w = 1.
    publisher = Mock()
    clock = Mock()
    clock.now.side_effect = [Time(nanoseconds=ns, clock_type=ClockType.ROS_TIME)
                             for ns in (10_240_000_000, 10_280_000_000, 10_380_000_000)]
    node = SimpleNamespace(pending=deque(clouds), previous=None, marking=publisher,
                           marking_range=4., minimum_height=.14, maximum_height=1.9,
                           tf=Mock(), get_clock=lambda: clock)
    node.tf.lookup_transform.side_effect = [TransformException('odom TF delayed'), *transforms]
    NavigationCloud.publish_confirmed(node)
    assert len(node.pending) == 2
    NavigationCloud.publish_confirmed(node)
    publisher.publish.assert_not_called()
    NavigationCloud.publish_confirmed(node)
    publisher.publish.assert_called_once()
    marked = publisher.publish.call_args.args[0]
    assert marked.header == clouds[1].header
    assert bytes(marked.data) == repeated
