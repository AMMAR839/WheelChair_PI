import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix

from ev_autonomy.gps_alignment import route_digest
from ev_autonomy.gps_navigation import GpsNavigation


def test_gps_anchor_uses_enu_odometry_and_expires(tmp_path, monkeypatch):
    route = tmp_path / 'reference_trajectory.txt'
    route.write_text('0 0 0 0 0 0 0 1\n')
    (tmp_path / 'location.yaml').write_text('map_from_saved_map_translation: [10, -2, 0]\n')
    alignment = tmp_path / 'gps.json'
    alignment.write_text(json.dumps({
        'reference': [110., -7.], 'meters_per_degree': [100000., 100000.],
        'rotation': [[0., 1.], [-1., 0.]], 'shift': [0., 0.],
        'map_bounds': [[-50., -50.], [50., 50.]], 'search_radius': 10.,
        'trajectory_sha256': route_digest(route), 'p95_residual_m': .08, 'moving_samples': 50,
    }))
    rclpy.init(args=['--ros-args', '-p', f'map_directory:={tmp_path}',
                     '-p', f'gps_alignment:={alignment}',
                     '-p', "gps_antenna_offset_xy:='[0.20, 0.0]'"])
    node = GpsNavigation()
    try:
        time_ns = 10_000_000_000
        monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(
            now=lambda: Time(nanoseconds=time_ns + 10_000_000)))
        monkeypatch.setattr(node, 'count_publishers', lambda _: 1)
        monkeypatch.setattr(node, 'tf', Mock())
        monkeypatch.setattr(node, 'pose', Mock())

        def odom(east=0.):
            msg = Odometry()
            msg.header.stamp = Time(nanoseconds=time_ns).to_msg()
            msg.header.frame_id, msg.child_frame_id = 'local_enu', 'base_link'
            msg.pose.pose.position.x = east
            msg.pose.pose.orientation.w = 1.
            msg.pose.covariance[35] = .0025
            node.receive_odom(msg)

        def fix(east=.20, known_accuracy=True):
            msg = NavSatFix()
            msg.header.stamp = Time(nanoseconds=time_ns).to_msg()
            msg.header.frame_id = 'gps_antenna'
            msg.status.status = msg.status.STATUS_FIX
            msg.latitude, msg.longitude = -7., 110. + east / 100000.
            if known_accuracy:
                msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                msg.position_covariance[0] = msg.position_covariance[4] = .0004
            node.receive_fix(msg)

        odom()
        fix(known_accuracy=False)
        assert node.state == 'GPS_FIX_ACCURACY'
        assert not node.tf.sendTransform.called
        for _ in range(3):
            time_ns += 200_000_000
            fix()
            odom()
        assert node.state == 'GPS_TRACKING'
        position = node.pose.publish.call_args.args[0].pose.pose.position
        assert (position.x, position.y) == pytest.approx((10., -2.))
        time_ns += 100_000_000
        odom(east=.1)
        position = node.pose.publish.call_args.args[0].pose.pose.position
        assert (position.x, position.y) == pytest.approx((10., -1.9))

        # A shifted GPS fix must not change either transform or emit another pose.
        published = node.tf.sendTransform.call_count
        time_ns += 100_000_000
        odom(east=.1)
        fix(east=5.)
        assert node.state == 'GPS_POSITION_JUMP'
        assert node.tf.sendTransform.call_count == published + 1
        time_ns += 100_000_000
        odom(east=.1)
        assert node.tf.sendTransform.call_count == published + 1

        for _ in range(3):
            time_ns += 200_000_000
            odom(east=.1)
            fix(east=.30)
        assert node.state == 'GPS_TRACKING' or node.check_health()
        for _ in range(16):
            time_ns += 100_000_000
            odom(east=.1)
        assert node.state == 'GPS_FIX_STALE'
    finally:
        node.destroy_node()
        rclpy.shutdown()
