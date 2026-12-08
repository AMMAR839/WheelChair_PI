"""Verify that pose recovery requires stable new LiDAR matches while neutral."""
from dataclasses import asdict
import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker

from ev_autonomy.gps_alignment import GpsAlignment, route_digest
from ev_autonomy.map_view import MapView
from ev_autonomy.navigation_pose import CONTROL_TOPICS, NavigationPose


@pytest.mark.parametrize('with_gps', [True, False])
def test_recovery_requires_recent_scans_and_neutral(tmp_path, monkeypatch, with_gps):
    trajectory = tmp_path / 'reference_trajectory.txt'
    trajectory.write_text('0 0 0 0 0 0 0 1\n')
    alignment_path = tmp_path / 'gps_alignment.json'
    alignment_path.write_text(json.dumps(asdict(GpsAlignment(
        [110., -7.], [110000., 110000.], [[1., 0.], [0., 1.]], [0., 0.],
        [[-10., -10.], [10., 10.]], 10., route_digest(trajectory), 4.5, 1044))))
    monkeypatch.setenv('ROS_DOMAIN_ID', '219')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    args = ['--ros-args', '-p', 'require_seed:=true', '-p', f'terrain_directory:={tmp_path}',
            '-p', 'recover_short_pose_gap:=true']
    if with_gps:
        args.extend(['-p', f'recovery_gps_alignment:={alignment_path}'])
    rclpy.init(args=args)
    node = NavigationPose()
    current = [100.]
    monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=round(current[0] * 1e9))))
    monkeypatch.setattr(node, 'count_publishers', lambda topic: int(with_gps or topic != '/gps/fix'))

    def scan(x=0., z=1.53, yaw=0., age=.08):
        msg = PoseWithCovarianceStamped()
        seconds = round((current[0] - age) * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(seconds, 10**9)
        msg.header.frame_id = 'dteti_saved_map'
        msg.pose.pose.position.x, msg.pose.pose.position.z = x, z
        msg.pose.pose.orientation.z = yaw
        msg.pose.pose.orientation.w = (1. - yaw**2)**.5
        return msg

    def match(step=.10, **kwargs):
        current[0] += step
        for topic in CONTROL_TOPICS:
            node.receive_control(topic, Bool(data=False))
        node.pose(scan(**kwargs))

    def gps(offset_m=0., status=0):
        if not with_gps:
            return
        for index in range(5):
            seconds = round((current[0] - .20 + index * .04) * 1e9)
            sec, nanosec = divmod(seconds, 10**9)
            node.receive_gps(SimpleNamespace(
                header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
                status=SimpleNamespace(status=status), latitude=-7.,
                longitude=110. + offset_m / 110000.))

    try:
        gps()
        match()
        assert node.state == 'WAITING_FOR_SEED'
        assert node.previous is None
        node.reset(scan())
        # A result from before the RViz reset can arrive with low latency.
        # Even a large mismatch belongs to the previous seed in that case.
        match(x=3., step=.05, age=.15)
        assert node.state == 'MATCHING'
        assert not node.anchor_samples
        match(x=3., step=.4)
        assert node.state == 'SEED_MISMATCH'
        assert node.origin is None
        if with_gps:
            gps(status=-1)
            gps(offset_m=14.)
            center, scatter = node.gps_window.estimate(current[0])
            assert center[0] > node.gps_window.alignment.search_radius + scatter
        for _ in range(4):
            match()
        assert node.state == 'TRACKING'
        origin = node.origin
        current[0] += .74
        node.check_tracking()
        assert node.state == 'LOST'
        assert node.previous is None

        gps(status=-1)
        match(x=.3, step=.03)
        assert not node.anchor_samples
        if with_gps:
            gps(offset_m=8.)
            match()
            assert not node.anchor_samples
            gps(status=-1)
            gps()
        match(x=.8, step=.03)
        match(z=1.9, step=.03)
        match(yaw=.2, step=.03)
        match(age=.8, step=.03)
        assert not node.anchor_samples
        node.receive_control('/autonomy/requested', Bool(data=True))
        node.pose(scan())
        assert not node.anchor_samples
        x = .2 if with_gps else .1
        for _ in range(3):
            match(x=x)
        assert node.state == 'LOST'
        match(x=x)
        assert node.state == 'TRACKING'
        assert node.origin == origin
        assert node.recovery is None
        assert node.previous[1] == pytest.approx(x + .2)

        current[0] += .74
        node.check_tracking()
        assert node.state == 'LOST'
        gps(status=-1)
        match(x=.2)
        assert len(node.anchor_samples) == 1
        for _ in range(3):
            match(x=.21)
        assert node.state == 'TRACKING'
        assert node.origin == origin

        current[0] += 1.7
        node.check_tracking()
        assert node.state == 'LOST'
        for _ in range(4):
            match(x=.21)
        assert not node.anchor_samples
        assert node.state == 'LOST'
        node.reset(scan())
        assert node.recovery is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_rviz_seed_preserves_clicked_position_and_heading():
    reference = PoseWithCovarianceStamped()
    reference.pose.pose.position.z = 1.4
    reference.pose.pose.orientation.w = 1.
    view = SimpleNamespace(
        map_translation=[4., -3., 0.],
        path=SimpleNamespace(header=SimpleNamespace(frame_id='saved_map'),
                             poses=[reference.pose]),
        seed_pub=Mock(), get_logger=Mock(),
        is_map_pose=MapView.is_map_pose, yaw=MapView.yaw,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=1_000_000_000, to_msg=lambda: reference.header.stamp)),
    )
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = 6., -2.
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = .6, .8
    MapView.seed_localization(view, msg)
    sent = view.seed_pub.publish.call_args.args[0]
    assert sent.header.frame_id == 'saved_map'
    assert sent.pose.pose.position.x == 2.
    assert sent.pose.pose.position.y == 1.
    assert sent.pose.pose.position.z == pytest.approx(1.4)
    assert sent.pose.pose.orientation.z == pytest.approx(.6)
    assert sent.pose.pose.orientation.w == pytest.approx(.8)


def test_gps_marker_displays_filtered_position_as_single_point():
    view = SimpleNamespace(
        map_translation=[4., -3., 0.], gps_track=Mock(), gps_pub=Mock(), gps_xy=Mock(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        count_publishers=lambda _: 1,
    )
    gps = NavSatFix()
    gps.header.stamp.sec = 1
    view.gps_track.update.return_value = None
    MapView.show_gps_hint(view, gps)
    view.gps_pub.publish.assert_not_called()
    view.gps_xy.publish.assert_not_called()

    view.gps_track.update.return_value = np.array([2., 1.])
    MapView.show_gps_hint(view, gps)
    marker = view.gps_pub.publish.call_args.args[0]
    point = view.gps_xy.publish.call_args.args[0]
    assert marker.type == Marker.SPHERE
    assert marker.header == point.header
    assert marker.header.frame_id == 'map'
    assert (marker.pose.position.x, marker.pose.position.y) == (point.point.x, point.point.y) == (6., -2.)
    assert marker.lifetime.sec == 2
