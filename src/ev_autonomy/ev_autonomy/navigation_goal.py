"""Plan for RViz goals and gate Nav2 velocity behind the existing selector."""

from copy import deepcopy
from hashlib import sha256
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from nav2_msgs.action import (
    ComputePathThroughPoses, ComputePathToPose, FollowPath, NavigateThroughPoses, NavigateToPose,
)
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from .goal_cells import costmap_cell, nearby_goal
from .recorded_route import footprint_is_free, near_route, next_loop_goal, recorded_occupancy


MAX_GOAL_SNAP_RADIUS_M = 0.30
POSE_PAUSE_S = .25


def checked_curve(values):
    """Validate measured pairs of SI speed and normalized demand."""
    samples = np.asarray(values, dtype=float)
    if samples.ndim != 2 or samples.shape[1] != 2 or len(samples) < 2:
        raise ValueError('Provide at least two measured (speed, demand) pairs per direction')
    if (not np.isfinite(samples).all() or np.any(samples <= 0.)
            or np.any(np.diff(samples, axis=0) <= 0.) or samples[-1, 1] > .5):
        raise ValueError('Measured speeds and demands must strictly increase')
    return samples


class NavigationGoal(Node):
    def __init__(self):
        super().__init__('navigation_goal')
        self.drive = self.declare_parameter('drive', False).value
        self.gps_primary = self.declare_parameter('gps_primary', False).value
        self.require_lidar_tracking = self.declare_parameter('require_lidar_tracking', False).value
        self.localization_state = ('WAITING_FOR_GPS_LOCALIZATION' if self.gps_primary
                                   else 'WAITING_FOR_SEED')
        self.static_map_ok = False
        self.curves = {}
        self.forward_limit_mps = self.declare_parameter('forward_limit_mps', .25).value
        self.configured_turn_limit_rad_s = self.declare_parameter('turn_limit_rad_s', .22).value
        self.add_on_set_parameters_callback(self.validate_turn_limit)
        self.goal_snap_radius = self.declare_parameter(
            'goal_snap_radius_m', MAX_GOAL_SNAP_RADIUS_M).value
        if not (math.isfinite(self.goal_snap_radius)
                and 0. <= self.goal_snap_radius <= MAX_GOAL_SNAP_RADIUS_M):
            raise ValueError(f'Goal snap radius must be between 0 and {MAX_GOAL_SNAP_RADIUS_M:.2f} m')
        if self.drive:
            directory = self.declare_parameter('static_map_directory', '').value
            if not directory:
                raise ValueError('Physical navigation requires the Manual V2 static map')
            static_grid, self.static_geometry, _ = recorded_occupancy(directory)
            self.static_hash = sha256(static_grid.tobytes()).hexdigest()
            if not all(math.isfinite(value) and value > 0. for value in
                       (self.forward_limit_mps, self.configured_turn_limit_rad_s)):
                raise ValueError('Expected positive finite calibrated speed limits')
            for name in ('forward', 'left', 'right'):
                pairs = self.declare_parameter(name + '_calibration', [0.]).value
                self.curves[name] = checked_curve(np.reshape(pairs, (-1, 2)))
        entries = self.declare_parameter('preview_entries', [0.]).value
        self.preview_entries = [] if self.drive or len(entries) < 3 else np.asarray(entries).reshape(-1, 3)
        self.entries_tried = set()
        self.automatic_preview = False
        self.plan = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        recorded = np.asarray(self.declare_parameter('recorded_poses', [0.]).value)
        self.recorded = None if np.array_equal(recorded, [0.]) else recorded.reshape(-1, 3)
        loop = self.declare_parameter('loop_path_poses', [0.]).value
        self.loop = None if len(loop) == 1 else np.asarray(loop).reshape(-1, 3)
        self.loop_complete = False
        self.recorded_grid = None
        self.recorded_floor = None
        if self.loop is not None:
            goals = self.declare_parameter('loop_goal_poses', [0.]).value
            self.loop_goals = np.asarray(goals).reshape(-1, 3)
            if (self.recorded is not None or not np.isfinite(self.loop).all()
                    or not np.isfinite(self.loop_goals).all()):
                raise ValueError('Invalid Lingkar Teknik route')
            self.loop_plan = ActionClient(self, ComputePathThroughPoses, '/compute_path_through_poses')
            self.loop_plan_start = None
            self.loop_goal_start = None
            self.loop_waiting_alignment = False
            self.loop_retry_at = 0.
            self.navigate = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        elif self.recorded is None:
            self.navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        else:
            self.recorded_hash = self.declare_parameter('recorded_grid_sha256', '').value
            self.recorded_geometry = np.asarray(
                self.declare_parameter('recorded_grid_geometry', [0.]).value)
            self.recorded_bounds = np.asarray(
                self.declare_parameter('recorded_footprint_bounds', [0.]).value).reshape(2, 2)
            if (len(self.recorded) < 3 or not np.isfinite(self.recorded).all()
                    or len(self.recorded_hash) != 64 or self.recorded_geometry.shape != (5,)
                    or not np.isfinite(self.recorded_geometry).all()
                    or not np.isfinite(self.recorded_bounds).all()):
                raise ValueError('Incomplete recorded route configuration')
            floor_map = self.declare_parameter('recorded_floor_map_directory', '').value
            floor_hash = self.declare_parameter('recorded_floor_grid_sha256', '').value
            if floor_map:
                floor, geometry, _ = recorded_occupancy(floor_map)
                if (not np.array_equal(geometry, self.recorded_geometry)
                        or sha256(floor.tobytes()).hexdigest() != floor_hash):
                    raise ValueError('Floor map changed after route validation')
                self.recorded_floor = floor
            self.navigate = ActionClient(self, FollowPath, '/follow_path')
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path = self.create_publisher(Path, '/navigation/preview_path', retained)
        self.goal_pub = self.create_publisher(PoseStamped, '/dteti/selected_goal', retained)
        self.ready = self.create_publisher(Bool, '/autonomy/ready', 1)
        self.demand = self.create_publisher(TwistStamped, '/autonomy/normalized_demand', 1)
        self.start_status_pub = self.create_publisher(
            String, '/navigation/start_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_start_status = None
        self.requested_goal = self.goal = None
        self.plan_future = None
        self.plan_handle = None
        self.plan_result = None
        self.plan_revision = None
        self.planned = False
        self.revision = 0
        self.authorization = False
        self.request_time = None
        self.odom = self.cloud = self.velocity = None
        self.costmap = self.occupancy = None
        self.nav_future = self.nav_handle = self.nav_result = None
        self.nav_revision = None
        self.completed_goal_revision = None
        self.nav_cancel_pending = False
        self.nav_started = None
        self.pose_pause_since = None
        self.used = True
        self.create_subscription(PoseStamped, '/goal_pose', self.select, 1)
        self.create_subscription(String, '/navigation/localization_status', self.receive_localization,
                                 retained)
        if not self.gps_primary:
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reseed, 1)
        self.create_subscription(Odometry, '/navigation/odom', self.receive_odom, 1)
        self.create_subscription(PointCloud2, '/navigation/lidar_returns', self.receive_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/autonomy/requested', self.authorize, 1)
        self.create_subscription(Twist, '/navigation/collision_checked', self.receive_velocity, 1)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(
            Costmap, '/global_costmap/costmap_raw', self.receive_costmap,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/map', self.receive_map, retained)
        self.create_timer(.05, self.tick)
        self.create_timer(1., self.publish_start_status)
        if self.loop is not None:
            self.publish_loop_preview()
            self.get_logger().info('Rute keliling Teknik siap direncanakan dari pose kursi. Tunggu LOOP_READY sebelum Y.')
        elif self.recorded is not None:
            self.get_logger().info('Sejajarkan kursi dengan awal jalur dan tunggu REPLAY_START_READY.')
        else:
            self.get_logger().info('Ready to preview RViz goals' if not self.drive else
                                   'Select a new goal in RViz, then request AUTO with Y')

    def fresh_stamp(self, stamp, max_age):
        age = self.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9)
        return -.05 <= age <= max_age

    def select(self, goal):
        self.automatic_preview = False
        if self.recorded is not None or self.loop is not None:
            self.get_logger().warning('Sesi memakai rute tersimpan. Tujuan bebas RViz dinonaktifkan.')
            return
        p, q = goal.pose.position, goal.pose.orientation
        if (goal.header.frame_id != 'map'
                or not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))
                or not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
            self.get_logger().warning('Goal rejected: use map frame and a finite unit orientation.')
            return
        self.revision += 1
        self.requested_goal, self.goal, self.planned = goal, None, False
        self.clear_preview_path()
        self.cancel()

    def reseed(self, _):
        self.entries_tried.clear()
        self.automatic_preview = False
        self.odom = None
        self.revision += 1
        self.requested_goal = self.goal = None
        self.planned = False
        if self.loop is None:
            self.clear_preview_path()
        self.cancel()

    def clear_preview_path(self):
        self.path.publish(Path(header=Header(
            frame_id='map', stamp=self.get_clock().now().to_msg())))

    def cancel(self):
        self.used, self.velocity = True, None
        self.pose_pause_since = None
        if self.nav_future is not None:
            self.nav_cancel_pending = True
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    def authorize(self, msg):
        valid = msg.data and self.count_publishers('/autonomy/requested') == 1
        if valid and not self.authorization:
            if self.loop is not None:
                finished = self.loop_complete
            elif self.recorded is not None:
                finished = self.nav_revision == self.revision
            else:
                # A new operator request can retry a canceled goal after recovery.
                finished = self.completed_goal_revision == self.revision
            self.used = not self.planned or finished
        if not valid:
            self.cancel()
        self.authorization = valid
        self.request_time = time.monotonic() if valid else None

    def receive_odom(self, msg):
        if msg.child_frame_id == 'base_link' and self.fresh_stamp(msg.header.stamp, .45):
            self.odom = time.monotonic()

    def receive_localization(self, msg):
        tracking = 'GPS_TRACKING' if self.gps_primary else 'TRACKING'
        self.localization_state = msg.data or (
            'WAITING_FOR_GPS_LOCALIZATION' if self.gps_primary else 'WAITING_FOR_SEED')
        if msg.data != tracking:
            self.odom = None

    def receive_cloud(self, msg):
        if (msg.width * msg.height > 100 and msg.header.frame_id == 'livox_frame'
                and self.fresh_stamp(msg.header.stamp, .4)):
            self.cloud = time.monotonic()

    def receive_velocity(self, msg):
        values = msg.linear.x, msg.angular.z
        other = msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y
        valid = (all(map(math.isfinite, values)) and all(v == 0. for v in other)
                 and values[0] >= 0. and self.count_publishers('/navigation/collision_checked') == 1)
        self.velocity = (*values, time.monotonic()) if valid else None

    def receive_costmap(self, msg):
        self.costmap = msg, time.monotonic()

    def receive_map(self, msg):
        self.occupancy = msg
        if self.drive:
            grid = self.checked_map_grid(msg, self.static_geometry, self.static_hash)
            self.static_map_ok = grid is not None
        if self.recorded is not None:
            self.recorded_grid = self.checked_map_grid(msg, self.recorded_geometry, self.recorded_hash)
            if self.recorded_grid is not None and self.recorded_floor is not None:
                self.recorded_grid = np.where(self.recorded_floor == 0, self.recorded_grid, -1)

    @staticmethod
    def checked_map_grid(msg, geometry, expected_hash):
        info = msg.info
        values = np.asarray(msg.data, dtype=np.int8)
        o = info.origin
        if (msg.header.frame_id == 'map' and len(values) == info.width * info.height
                and np.allclose([info.width, info.height, info.resolution, o.position.x, o.position.y],
                                geometry, rtol=0., atol=1e-6)
                and abs(o.orientation.w) > .99999
                and sha256(values.tobytes()).hexdigest() == expected_hash):
            return values.reshape(info.height, info.width)
        return None

    def recorded_pose_is_clear(self, now, starting):
        if self.recorded_grid is None or not self.start_is_free(now):
            return False
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return False
        if not self.fresh_stamp(transform.header.stamp, .45):
            return False
        pose, q = transform.transform.translation, transform.transform.rotation
        if not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01:
            return False
        xy = np.array([pose.x, pose.y])
        yaw = math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y*q.y + q.z*q.z))
        if not np.isfinite([*xy, yaw]).all():
            return False
        if not near_route(self.recorded, xy, yaw, starting):
            if starting:
                distance = float(np.linalg.norm(self.recorded[0, :2] - xy))
                angle = self.recorded[0, 2] - yaw
                heading_error = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
                self.get_logger().info(
                    f'Pose tersedia. Awal ruas rekaman berjarak {distance:.2f} m '
                    f'dengan selisih arah {heading_error:+.0f} derajat.',
                    throttle_duration_sec=5.)
            return False
        _, _, resolution, ox, oy = self.recorded_geometry
        origin = np.array([ox, oy])
        if starting:
            grid = self.costmap[0]
            m = grid.metadata
            if not np.allclose([m.size_x, m.size_y, m.resolution, m.origin.position.x,
                                m.origin.position.y], self.recorded_geometry, rtol=0., atol=1e-6):
                return False
            path_cells = np.floor((self.recorded[:, :2] - origin) / resolution).astype(int)
            if any(not (0 <= col < m.size_x and 0 <= row < m.size_y)
                   or grid.data[row * m.size_x + col] >= 253 for col, row in path_cells):
                return False
        return footprint_is_free(self.recorded_grid, origin, resolution, xy, yaw,
                                 self.recorded_bounds)

    def path_from_poses(self, points):
        path = Path(header=Header(frame_id='map', stamp=self.get_clock().now().to_msg()))
        for x, y, yaw in points:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.)
            pose.pose.orientation.w = math.cos(yaw / 2.)
            path.poses.append(pose)
        return path

    def update_recorded_preview(self, now):
        if self.nav_handle is not None or self.nav_future is not None or self.nav_result is not None:
            return
        ready = self.recorded_pose_is_clear(now, starting=True)
        if ready and not self.planned:
            path = self.path_from_poses(self.recorded)
            self.path.publish(path)
            self.goal_pub.publish(path.poses[-1])
        elif not ready and self.planned:
            self.clear_preview_path()
        self.planned = ready

    def loop_start_pose(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        if not self.fresh_stamp(tf.header.stamp, .45):
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        pose = (p.x, p.y, yaw)
        return pose if all(map(math.isfinite, pose)) else None

    def update_loop_preview(self, now):
        if (self.loop_complete or self.nav_handle is not None or self.nav_future is not None
                or self.nav_result is not None):
            return
        current = self.loop_start_pose() if self.start_is_free(now) else None
        same_start = False
        if current is not None and self.loop_plan_start is not None:
            x, y, yaw = self.loop_plan_start
            same_start = (math.hypot(current[0] - x, current[1] - y) <= .30
                          and abs(math.remainder(current[2] - yaw, 2 * math.pi)) <= .25)
        if self.planned and not same_start:
            self.planned = False
            self.clear_preview_path()

        if self.plan_future is not None and self.plan_future.done():
            handle = self.plan_future.result()
            self.plan_future = None
            if handle.accepted:
                self.plan_result = handle.get_result_async()
            else:
                self.loop_retry_at = now + 4.
        if self.plan_result is not None and self.plan_result.done():
            result = self.plan_result.result()
            self.plan_result = None
            if same_start and self.plan_revision == self.revision:
                path = result.result.path
                if result.status == GoalStatus.STATUS_SUCCEEDED and len(path.poses) >= 2:
                    self.planned = True
                    self.path.publish(path)
                    next_waypoint = self.loop_goals[self.loop_goal_start]
                    self.goal_pub.publish(self.path_from_poses([next_waypoint]).poses[0])
                    self.get_logger().info(
                        f'Nav2 melanjutkan dari waypoint {self.loop_goal_start + 2} '
                        f'({len(path.poses)} pose).')
                else:
                    self.loop_retry_at = now + 4.
                    self.get_logger().warning('Nav2 belum menemukan sambungan ke rute keliling.')

        if (current is not None and not self.planned and self.plan_future is None
                and self.plan_result is None and now >= self.loop_retry_at
                and self.loop_plan.server_is_ready()):
            index = next_loop_goal(self.loop, self.loop_goals, current)
            self.loop_waiting_alignment = index is None
            if index is None:
                return
            self.loop_goal_start = index
            self.loop_plan_start, self.plan_revision = current, self.revision
            start = self.path_from_poses([current]).poses[0]
            goals = self.path_from_poses(self.loop_goals[index:]).poses
            self.plan_future = self.loop_plan.send_goal_async(ComputePathThroughPoses.Goal(
                start=start, goals=goals, use_start=True, planner_id='GridBased'))

    def publish_loop_preview(self):
        path = self.path_from_poses(self.loop)
        self.path.publish(path)
        self.goal_pub.publish(path.poses[0])

    def start_cell(self, now):
        if self.gps_primary:
            if self.count_publishers('/navigation/localization_status') != 1:
                return 'WAITING_FOR_GPS_LOCALIZATION', None
            if self.localization_state != 'GPS_TRACKING':
                return self.localization_state, None
        elif self.drive and self.require_lidar_tracking:
            if self.count_publishers('/navigation/localization_status') != 1:
                return 'WAITING_FOR_POSE', None
            if self.localization_state != 'TRACKING':
                return self.localization_state, None
        if self.drive:
            if self.occupancy is None:
                return 'WAITING_FOR_MANUAL_V2', None
            if not self.static_map_ok or self.count_publishers('/map') != 1:
                return 'MANUAL_V2_MAP_MISMATCH', None
        if self.odom is None or now - self.odom >= .45:
            return 'WAITING_FOR_POSE', None
        if self.costmap is None or now - self.costmap[1] > 2.:
            return 'WAITING_FOR_COSTMAP', None
        grid = self.costmap[0]
        info = grid.metadata
        if (grid.header.frame_id != 'map' or not math.isfinite(info.resolution)
                or info.resolution <= 0. or len(grid.data) != info.size_x * info.size_y
                or not all(map(math.isfinite, (info.origin.position.x, info.origin.position.y)))):
            return 'INVALID_COSTMAP', None
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return 'WAITING_FOR_POSE', None
        if not self.fresh_stamp(transform.header.stamp, .45):
            return 'WAITING_FOR_POSE', None
        start = transform.transform.translation
        if not math.isfinite(start.x) or not math.isfinite(start.y):
            return 'WAITING_FOR_POSE', None
        y, x = costmap_cell(start.x, start.y, info.origin.position, info.resolution)
        if not (0 <= x < info.size_x and 0 <= y < info.size_y):
            return 'OUTSIDE_MAP', None
        index = y * info.size_x + x
        cost = grid.data[index]
        if self.drive:
            o = info.origin
            if not np.allclose([info.size_x, info.size_y, info.resolution, o.position.x, o.position.y],
                               self.static_geometry, rtol=0., atol=1e-6):
                return 'COSTMAP_GEOMETRY_MISMATCH', None
            static_cost = self.occupancy.data[index]
            if static_cost == -1:
                return 'MANUAL_V2_UNKNOWN', None
            if static_cost == 100:
                return 'MANUAL_V2_OCCUPIED', None
            if cost == 255:
                return 'MANUAL_V2_FREE_COSTMAP_NO_DATA', None
            if cost == 254:
                return 'MANUAL_V2_FREE_COSTMAP_OBSTACLE', None
            if cost == 253:
                return 'MANUAL_V2_FREE_COSTMAP_MARGIN', None
        if cost == 255:
            return 'UNKNOWN', None
        if cost >= 253:
            return 'BLOCKED', None
        return 'FREE', (y, x)

    def start_is_free(self, now):
        return self.start_cell(now)[0] == 'FREE'

    def publish_start_status(self):
        now = time.monotonic()
        status, _ = self.start_cell(now)
        if self.loop is not None and self.loop_complete:
            status = 'LOOP_DONE'
        elif self.loop is not None and status == 'FREE':
            if self.nav_handle is not None:
                status = 'LOOP_ACTIVE'
            elif self.planned:
                status = 'LOOP_READY'
            elif self.loop_waiting_alignment:
                status = 'LOOP_ALIGN_FORWARD'
            elif now < self.loop_retry_at:
                status = 'LOOP_NO_ROUTE'
            else:
                status = 'LOOP_PLANNING'
        elif self.recorded is not None and status == 'FREE' and self.nav_handle is None:
            status = ('REPLAY_START_READY' if self.recorded_pose_is_clear(now, starting=True)
                      else 'REPLAY_WAITING_START')
        if status != self.last_start_status:
            self.start_status_pub.publish(String(data=status))
            self.get_logger().info(f'Nav2 start: {status}')
            self.last_start_status = status

    def choose_entry(self):
        if (not len(self.preview_entries) or self.planned or
                (self.requested_goal is not None and not self.automatic_preview) or
                self.plan_future is not None or self.plan_result is not None or
                (self.automatic_preview and self.plan_revision != self.revision) or
                not self.can_plan_from_current_pose(time.monotonic())):
            return
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return
        q = tf.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        candidates = []
        for i, (x, y, heading) in enumerate(self.preview_entries):
            if i not in self.entries_tried:
                distance = math.hypot(x-tf.translation.x, y-tf.translation.y)
                angle = abs(math.remainder(heading-yaw, 2*math.pi))
                candidates.append((distance + 1.55*angle, i))
        if candidates:
            _, i = min(candidates)
            x, y, heading = self.preview_entries[i]
            goal = PoseStamped(header=Header(frame_id='map'))
            goal.pose.position.x, goal.pose.position.y = float(x), float(y)
            goal.pose.orientation.z = math.sin(heading/2)
            goal.pose.orientation.w = math.cos(heading/2)
            self.select(goal)
            self.entries_tried.add(i)
            self.automatic_preview = True
            self.get_logger().info(f'Pratinjau akses ke waypoint {i+1}')

    def update_plan(self):
        self.choose_entry()
        if self.plan_future is not None and self.plan_future.done():
            self.plan_handle = self.plan_future.result()
            self.plan_future = None
            if self.plan_handle.accepted:
                self.plan_result = self.plan_handle.get_result_async()
            else:
                self.get_logger().warning('Nav2 rejected the plan request')
        if self.plan_result is not None and self.plan_result.done():
            result = self.plan_result.result()
            self.plan_handle = self.plan_result = None
            if self.plan_revision == self.revision:
                if not self.can_plan_from_current_pose(time.monotonic()):
                    self.plan_revision = None
                elif result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
                    self.planned = True
                    self.path.publish(result.result.path)
                    self.goal_pub.publish(self.goal)
                    self.get_logger().info('Nav2 planned %d poses' % len(result.result.path.poses))
                else:
                    self.get_logger().warning('Nav2 could not find a route on the free map cells')
        if (self.requested_goal is not None and self.occupancy is not None
                and self.odom is not None
                and time.monotonic() - self.odom < .45
                and self.plan_revision != self.revision and self.plan_future is None
                and self.plan_result is None and self.plan.server_is_ready()):
            status, cell = self.start_cell(time.monotonic())
            if status != 'FREE':
                self.get_logger().warning(f'Nav2 belum bisa merencanakan dari pose ini ({status}).',
                                          throttle_duration_sec=5.)
                return
            grid = self.costmap[0]
            info = grid.metadata
            occupancy = self.occupancy
            raw = occupancy.info
            origin = info.origin.position
            if (occupancy.header.frame_id != 'map'
                    or (raw.width, raw.height) != (info.size_x, info.size_y)
                    or len(occupancy.data) != len(grid.data)
                    or not math.isclose(raw.resolution, info.resolution, abs_tol=1e-7)
                    or not math.hypot(raw.origin.position.x - origin.x,
                                      raw.origin.position.y - origin.y) <= 1e-6):
                self.get_logger().warning('Waiting for the occupancy map to match the global costmap.',
                                          throttle_duration_sec=5.)
                return
            self.plan_revision = self.revision
            shape = (info.size_y, info.size_x)
            costs = np.asarray(grid.data).reshape(shape)
            measured = np.asarray(occupancy.data).reshape(shape)
            p = self.requested_goal.pose.position
            clicked = (p.x, p.y)
            target = nearby_goal(costs, measured, origin, info.resolution,
                                 cell, clicked, self.goal_snap_radius)
            if target is None:
                self.get_logger().warning('Goal rejected: choose a reachable cell near the route.')
                return
            self.goal = deepcopy(self.requested_goal)
            self.goal.pose.position.x, self.goal.pose.position.y = target
            self.goal.header.stamp = self.get_clock().now().to_msg()
            if target != clicked:
                self.get_logger().info('Goal snapped (%.2f, %.2f) -> (%.2f, %.2f)' %
                                       (*clicked, *target))
            self.plan_future = self.plan.send_goal_async(
                ComputePathToPose.Goal(goal=self.goal, planner_id='GridBased'))

    def update_navigation(self, healthy, now):
        if self.nav_future is not None and self.nav_future.done():
            handle = self.nav_future.result()
            self.nav_future = None
            if handle.accepted:
                self.nav_result = handle.get_result_async()
                if healthy and self.nav_revision == self.revision and not self.nav_cancel_pending:
                    self.nav_handle = handle
                else:
                    handle.cancel_goal_async()
        if self.nav_result is not None and self.nav_result.done():
            succeeded = self.nav_result.result().status == GoalStatus.STATUS_SUCCEEDED
            if self.loop is not None and self.nav_handle is not None:
                self.loop_complete = succeeded
                if self.loop_complete:
                    self.get_logger().info('Satu putaran Teknik selesai.')
            elif (self.loop is None and self.recorded is None and succeeded
                  and self.nav_revision == self.revision):
                self.completed_goal_revision = self.revision
                self.used = True
            self.nav_handle = self.nav_result = None
        if not healthy:
            self.cancel()
        elif (not self.used and self.planned and self.nav_future is None
              and self.nav_result is None and self.navigate.server_is_ready()):
            self.nav_revision, self.nav_started, self.used = self.revision, now, True
            self.nav_cancel_pending = False
            self.velocity = None
            if self.loop is not None:
                goals = self.path_from_poses(self.loop_goals[self.loop_goal_start:]).poses
                request = NavigateThroughPoses.Goal(poses=goals)
            elif self.recorded is not None:
                request = FollowPath.Goal(path=self.path_from_poses(self.recorded),
                                          controller_id='FollowPath', goal_checker_id='goal_checker')
            else:
                request = NavigateToPose.Goal(pose=self.goal)
            self.nav_future = self.navigate.send_goal_async(request)
        if self.nav_handle is not None:
            if self.velocity is None or now - self.velocity[2] >= .18:
                if now - self.nav_started > 1.:
                    self.cancel()
            else:
                return True
        return False

    def hold_for_pose(self, now, allow_hold, status):
        started = self.pose_pause_since
        if started is None and status != 'WAITING_FOR_POSE':
            return False
        allowed = (allow_hold and not self.gps_primary and self.localization_state == 'TRACKING'
                   and self.nav_handle is not None and self.nav_revision == self.revision
                   and self.nav_result is not None and not self.nav_result.done()
                   and self.count_publishers('/navigation/localization_status') == 1)
        if not allowed or (started is not None and (
                now - started >= POSE_PAUSE_S or status not in ('WAITING_FOR_POSE', 'FREE'))):
            if started is not None:
                self.get_logger().warning('AUTO dibatalkan. Pose atau kendali belum pulih selama jeda netral.')
                self.cancel()
            return False
        if status == 'WAITING_FOR_POSE':
            if started is None:
                if self.velocity is None or now - self.velocity[2] >= .18:
                    return False
                self.pose_pause_since = now
                self.get_logger().info('AUTO netral sementara menunggu pembaruan pose LiDAR.')
            self.velocity = None
            return True
        if (self.velocity is not None and self.odom is not None
                and self.odom <= self.velocity[2] <= now and now - self.velocity[2] < .18):
            self.pose_pause_since = None
            return False
        return True

    def publish_demand(self, forward, turn):
        total = max(1., (forward + abs(turn)) / .5)
        msg = TwistStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = forward / total, turn / total
        self.demand.publish(msg)

    def tick(self):
        now = time.monotonic()
        if self.drive and (self.nav_handle is not None or self.pose_pause_since is not None):
            requested = self.request_time is not None and now - self.request_time < .2
            cloud_fresh = self.cloud is not None and now - self.cloud < .35
            start_status, _ = self.start_cell(now)
            if self.hold_for_pose(now, requested and cloud_fresh, start_status):
                self.publish_demand(0., 0.)
                self.ready.publish(Bool(data=True))
                return
        if self.loop is not None:
            self.update_loop_preview(now)
        elif self.recorded is None:
            if self.planned and not self.can_plan_from_current_pose(now):
                self.clear_preview_path()
                self.planned, self.plan_revision = False, None
            self.update_plan()
        else:
            self.update_recorded_preview(now)
        if not self.drive:
            return
        now = time.monotonic()
        requested = self.request_time is not None and now - self.request_time < .2
        cloud_fresh = self.cloud is not None and now - self.cloud < .35
        start_status, _ = self.start_cell(now)
        healthy = requested and cloud_fresh and start_status == 'FREE'
        if requested and (self.nav_handle is not None or self.nav_future is not None):
            if start_status != 'FREE':
                self.get_logger().warning(f'AUTO mencabut perintah pada posisi kursi ({start_status}).',
                                          throttle_duration_sec=2.)
            elif not cloud_fresh:
                self.get_logger().warning('AUTO mencabut perintah karena data LiDAR tidak segar.',
                                          throttle_duration_sec=2.)
        if healthy and self.recorded is not None:
            healthy = self.recorded_pose_is_clear(now, starting=self.nav_handle is None)
        if healthy and self.loop is not None and self.nav_future is None and self.nav_result is None:
            healthy = self.planned and not self.loop_complete
        active = self.update_navigation(healthy, now)
        self.ready.publish(Bool(data=active))
        if active:
            linear, angular, _ = self.velocity
            forward = self.normalized('forward', linear)
            turn = math.copysign(self.normalized('left' if angular >= 0 else 'right',
                                                 abs(angular)), angular)
            self.publish_demand(forward, turn)

    def can_plan_from_current_pose(self, now):
        return self.start_is_free(now)

    def validate_turn_limit(self, parameters):
        for parameter in parameters:
            if (parameter.name == 'turn_limit_rad_s'
                    and not (isinstance(parameter.value, float)
                             and 0. < parameter.value <= self.configured_turn_limit_rad_s)):
                return SetParametersResult(
                    successful=False,
                    reason=f'turn_limit_rad_s must be greater than 0 and at most '
                           f'{self.configured_turn_limit_rad_s:g} rad/s',
                )
        return SetParametersResult(successful=True)

    def normalized(self, name, speed):
        samples = self.curves[name]
        limit = (self.forward_limit_mps if name == 'forward'
                 else self.get_parameter('turn_limit_rad_s').value)
        return float(np.interp(min(speed, limit), samples[:, 0], samples[:, 1], left=0.))


def main():
    rclpy.init()
    node = NavigationGoal()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.ready.publish(Bool(data=False))
            node.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
