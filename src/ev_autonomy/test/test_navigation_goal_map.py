from hashlib import sha256
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Bool

from ev_autonomy import navigation_goal
from ev_autonomy.navigation_goal import NavigationGoal


def test_drive_requires_exact_static_grid_from_one_publisher():
    node = SimpleNamespace(drive=True, gps_primary=False, require_lidar_tracking=False,
                           recorded=None, odom=None, occupancy=None,
                           static_map_ok=False, static_geometry=[2., 2., .2, 0., 0.],
                           static_hash=sha256(bytes(4)).hexdigest(),
                           checked_map_grid=NavigationGoal.checked_map_grid,
                           count_publishers=Mock(return_value=1))
    assert NavigationGoal.start_cell(node, 0.) == ('WAITING_FOR_MANUAL_V2', None)

    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.height = msg.info.width = 2
    msg.info.resolution = .2
    msg.info.origin.orientation.w = 1.
    msg.data = [0, 0, 0, 0]
    NavigationGoal.receive_map(node, msg)
    assert NavigationGoal.start_cell(node, 0.) == ('WAITING_FOR_POSE', None)

    node.count_publishers.return_value = 2
    assert NavigationGoal.start_cell(node, 0.) == ('MANUAL_V2_MAP_MISMATCH', None)
    node.count_publishers.return_value = 1
    msg.data = [0, 100, 0, 0]
    NavigationGoal.receive_map(node, msg)
    assert NavigationGoal.start_cell(node, 0.) == ('MANUAL_V2_MAP_MISMATCH', None)


@pytest.mark.parametrize('static, costmap_cost, expected', [
    (0, 0, 'FREE'),
    (0, 253, 'MANUAL_V2_FREE_COSTMAP_MARGIN'),
    (0, 254, 'MANUAL_V2_FREE_COSTMAP_OBSTACLE'),
    (0, 255, 'MANUAL_V2_FREE_COSTMAP_NO_DATA'),
    (-1, 254, 'MANUAL_V2_UNKNOWN'),
    (100, 0, 'MANUAL_V2_OCCUPIED'),
])
def test_auto_reports_manual_v2_cell_separately_from_costmap(static, costmap_cost, expected):
    occupancy = OccupancyGrid(data=[static])
    grid = Costmap(data=[costmap_cost])
    grid.header.frame_id = 'map'
    grid.metadata.size_x = grid.metadata.size_y = 1
    grid.metadata.resolution = .2
    position = SimpleNamespace(x=.1, y=.1)
    pose = SimpleNamespace(header=SimpleNamespace(stamp=None),
                           transform=SimpleNamespace(translation=position))
    node = SimpleNamespace(drive=True, gps_primary=False, require_lidar_tracking=False,
                           static_map_ok=True, occupancy=occupancy,
                           odom=0., costmap=(grid, 0.), static_geometry=[1., 1., .2, 0., 0.],
                           count_publishers=Mock(return_value=1), fresh_stamp=Mock(return_value=True),
                           tf=SimpleNamespace(lookup_transform=Mock(return_value=pose)))

    assert NavigationGoal.start_cell(node, 0.)[0] == expected


def test_glim_cannot_keep_physical_auto_ready_after_ndt_loses_tracking():
    node = SimpleNamespace(drive=True, gps_primary=False, require_lidar_tracking=True,
                           localization_state='LOST', odom=10., count_publishers=Mock(return_value=1))
    assert NavigationGoal.start_cell(node, 10.05) == ('LOST', None)
    node.localization_state = 'TRACKING'
    node.count_publishers.return_value = 0
    assert NavigationGoal.start_cell(node, 10.05) == ('WAITING_FOR_POSE', None)


@pytest.mark.parametrize('status, retries', [
    (GoalStatus.STATUS_CANCELED, True),
    (GoalStatus.STATUS_SUCCEEDED, False),
])
def test_rviz_goal_retry_requires_new_operator_request(status, retries):
    navigate = Mock()
    node = SimpleNamespace(loop=None, recorded=None, revision=2, nav_revision=2,
                           completed_goal_revision=None, used=True, authorization=False,
                           planned=True, goal=PoseStamped(), navigate=navigate,
                           nav_future=None, nav_handle=None,
                           nav_result=Mock(result=Mock(return_value=SimpleNamespace(status=status))),
                           count_publishers=Mock(return_value=1))

    NavigationGoal.update_navigation(node, True, 1.)
    navigate.send_goal_async.assert_not_called()

    NavigationGoal.authorize(node, Bool(data=True))
    NavigationGoal.update_navigation(node, True, 2.)
    assert navigate.send_goal_async.call_count == int(retries)


def test_brief_pose_gap_holds_goal_and_publishes_only_neutral(monkeypatch):
    clock = Mock(return_value=10.0)
    monkeypatch.setattr(navigation_goal.time, 'monotonic', clock)
    active = Mock()
    node = SimpleNamespace(
        drive=True, loop=None, recorded=None, planned=False, gps_primary=False,
        localization_state='TRACKING', request_time=9.99, cloud=9.99, odom=9.60,
        nav_handle=active, nav_result=Mock(done=Mock(return_value=False)),
        revision=2, nav_revision=2, nav_future=None, pose_pause_since=None,
        velocity=(.4, .2, 9.99), count_publishers=Mock(return_value=1),
        start_cell=Mock(return_value=('WAITING_FOR_POSE', None)),
        update_plan=Mock(), update_navigation=Mock(return_value=False),
        demand=Mock(), ready=Mock(), get_logger=Mock(),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=12)),
    )
    for name in ('hold_for_pose', 'publish_demand', 'cancel'):
        setattr(node, name, getattr(NavigationGoal, name).__get__(node))

    NavigationGoal.tick(node)
    assert node.pose_pause_since == 10.0
    assert node.velocity is None
    assert node.ready.publish.call_args.args[0].data
    command = node.demand.publish.call_args.args[0]
    assert command.twist.linear.x == command.twist.angular.z == 0.
    active.cancel_goal_async.assert_not_called()
    node.update_navigation.assert_not_called()

    node.start_cell.return_value = ('FREE', (0, 0))
    node.odom = 10.08
    node.velocity = (.4, .2, 10.05)
    clock.return_value = 10.10
    NavigationGoal.tick(node)
    node.update_navigation.assert_not_called()
    assert node.demand.publish.call_args.args[0].twist.linear.x == 0.

    node.velocity = (.4, .2, 10.12)
    clock.return_value = 10.13
    NavigationGoal.tick(node)
    assert node.pose_pause_since is None
    node.update_navigation.assert_called_once_with(True, 10.13)
    active.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('status, track, allow, now', [
    ('WAITING_FOR_POSE', 'TRACKING', True, 10.25),
    ('WAITING_FOR_POSE', 'LOST', True, 10.10),
    ('WAITING_FOR_POSE', 'TRACKING', False, 10.10),
    ('MANUAL_V2_FREE_COSTMAP_OBSTACLE', 'TRACKING', True, 10.10),
])
def test_pose_hold_cancels_when_tracking_cannot_resume(status, track, allow, now):
    active = Mock()
    node = SimpleNamespace(
        localization_state=track, gps_primary=False, pose_pause_since=10.,
        nav_handle=active, nav_future=None, nav_result=Mock(done=Mock(return_value=False)),
        revision=2, nav_revision=2, velocity=(.4, .2, 10.05),
        count_publishers=Mock(return_value=1), get_logger=Mock(),
    )
    node.cancel = NavigationGoal.cancel.__get__(node)
    assert not NavigationGoal.hold_for_pose(node, now, allow, status)
    active.cancel_goal_async.assert_called_once()
    assert node.velocity is None
    assert node.pose_pause_since is None


def test_runtime_turn_limit_changes_normalized_output_within_configured_cap():
    rclpy.init(args=['--ros-args', '-p', 'turn_limit_rad_s:=0.45'])
    node = None
    try:
        node = NavigationGoal()
        node.curves['left'] = np.array([[.10, .05], [.40, .30]])
        assert node.normalized('left', .50) == pytest.approx(.30)

        result, = node.set_parameters([Parameter('turn_limit_rad_s', value=.30)])
        assert result.successful
        reduced = node.normalized('left', .50)
        assert reduced < .30

        for invalid in (0., .46, float('nan')):
            result, = node.set_parameters([Parameter('turn_limit_rad_s', value=invalid)])
            assert not result.successful
            assert node.normalized('left', .50) == pytest.approx(reduced)

        result, = node.set_parameters([Parameter('turn_limit_rad_s', value=.45)])
        assert result.successful
        assert node.normalized('left', .50) == pytest.approx(.30)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
