# Localisation test, headless, once per backend and scenario.
#
# pilsbot_simulation's sim.launch.py in citysim_block with a fixed GNSS/IMU
# error seed, and localization.launch.py: backend:=rtabmap with the cameras
# (rtabmap maps their images; a new database per run), backend:=ekf without.
# The robot drives the scenario's route (localization_scenarios.py, one
# list for both backends; straight only: turns run away,
# pilsbot/pilsbot_simulation#22) while the test compares map ->
# base_footprint with Gazebo's ground truth. The tolerances were agreed
# after the M3 spike (pilsbot/pilsbot_navigation#8, #9): heading <= 10 deg
# and position <= 6 m, checked from 25 m driven on (ekf; rtabmap from 20
# m); with start_heading (ekf only), from the start. There must be an
# estimate from there on. Gazebo's world frame is east-north at the site
# origin (Bremen Marktplatz) like map, so the ground truth needs no
# conversion.
#
# backend:=rtabmap runs also start the ekf backend beside rtabmap, under
# the namespace /ekf_reference with publish_tf:=false, on the same sensor
# data: from 25 m on (and after the reference's reset) the two estimates
# must agree within 3 m and 12 deg (the spike's rtabmap - EKF: 0.67 m mean,
# 2.25 m max) over at least 5 m. Its navsat_transform takes the antenna's
# lever arm (0.3 m) from tf's map -> base_footprint, which is rtabmap's:
# its GNSS input, and so its heading initialiser, starts once rtabmap_map
# is placed.
#
# Then: fromLL of points 100 m east and north of the origin within 0.1 m
# (map has the UTM scale, 4 cm per 100 m short), toLL -> fromLL round trips
# within 1 mm, /gps/filtered on the robot, and one publisher gives odom its
# parent: the EKF (map -> odom), or rtabmap (rtabmap_map -> odom) below
# rtabmap_map_offset's static map -> rtabmap_map, which is fromLL of
# rtabmap's node 1's fix and appears only once rtabmap's fixes span 5 m.
#
# After the shutdown, the package's own nodes must have exited with 0.
#
# Needs Gazebo Fortress (ign), ros_gz, gz_ros2_control, pilsbot_simulation,
# citysim, robot_localization and (backend:=rtabmap) rtabmap. About a
# minute per ekf run; with the cameras the sim runs slower than real time,
# so an rtabmap run takes about 3 minutes. Skipped where those are
# missing, or
# with PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo`
# leaves it out as well. PILSBOT_LOCALIZATION_BACKENDS and
# PILSBOT_LOCALIZATION_SCENARIOS (comma-separated) run a part of it.
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseWithCovarianceStamped
from collections import deque

from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace
import launch_testing
import launch_testing.actions
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from robot_localization.srv import FromLL, ToLL
from rtabmap_msgs.srv import GetMap
from sensor_msgs.msg import NavSatFix
import tf2_ros
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from localization_scenarios import AGREEMENT_FROM, AGREEMENT_HEADING, AGREEMENT_POSITION, \
    AGREEMENT_SPAN, check_from, FROM_LL_TOLERANCE, HEADING_TOLERANCE, MIN_TRACK, \
    POSITION_TOLERANCE, ROUND_TRIP_TOLERANCE, runs, SCENARIOS  # noqa: E402, I100
from sim_test_support import gazebo_unavailable, ground_truth_bridge, GroundTruth, \
    launch_file, NothingLeftBehind, partition_actions  # noqa: E402
from wgs84 import enu_to_lat_lon, lat_lon_to_enu  # noqa: E402

WORLD = 'citysim_block'
MODEL = 'pilsbot'
# The relay's error seed: every run of a scenario gets the same GNSS and
# IMU errors.
SENSOR_SEED = 0
# Bremen Marktplatz (config/sites/bremen_marktplatz.yaml), citysim's
# <spherical_coordinates>.
ORIGIN = (53.0758, 8.8072)
# gps: 0.30 m ahead of base_footprint (URDF placeholder).
ANTENNA_AHEAD = 0.3

COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
STEERING_AUTHORITY = 1.0
SPEED = 1.0

# The reference EKF beside rtabmap: its namespace and output.
REFERENCE = 'ekf_reference'
REFERENCE_ESTIMATE = f'/{REFERENCE}/odometry/global'
# A reference estimate matches rtabmap's when stamped this close (s; the
# EKF publishes at 30 Hz).
MATCH = 0.05
# The package's own nodes (scripts/), whose exit codes are checked.
OWN_NODES = ['rtabmap_map_offset.py', 'heading_initialiser.py', 'gnss_odometry_guard.py',
             'first_fix_datum.py']
# The map frames and what publishes them, per backend.
MAP_LINKS = {
    'ekf': {'/tf': {('map', 'odom')}, '/tf_static': set()},
    'rtabmap': {'/tf': {('rtabmap_map', 'odom')}, '/tf_static': {('map', 'rtabmap_map')}},
}
ODOM_PARENT_PUBLISHER = {'ekf': '/ekf_filter_node', 'rtabmap': '/rtabmap/rtabmap'}
# The robot's pose in map as nav_msgs/Odometry.
ROBOT_IN_MAP = {'ekf': '/odometry/global', 'rtabmap': '/odometry/filtered'}

# Wall-clock limits. Without cameras citysim_block runs at about real time,
# with them (rtabmap) at about 0.2: a 40 m straight takes some 200 s.
TIMEOUTS = {
    'ekf': {'odom': 180.0, 'phase': 240.0},
    'rtabmap': {'odom': 400.0, 'phase': 600.0},
}
SERVICE_TIMEOUT = 30.0

# rtabmap's databases, one per run, removed with the test process.
DATABASES = []


def localization_unavailable():
    for package in ['robot_localization', 'citysim', 'rtabmap_slam', 'rtabmap_sync']:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            return f'{package} is not installed'
    return None


def unavailable():
    return gazebo_unavailable() or localization_unavailable()


@launch_testing.parametrize('backend, scenario', runs())
@unittest.skipIf(unavailable() is not None, unavailable())
@pytest.mark.launch_test
def generate_test_description(backend, scenario):
    settings = SCENARIOS[scenario]
    localization_arguments = {'backend': backend, 'use_sim_time': 'true'}
    if settings['start_heading'] is not None:
        localization_arguments['start_heading'] = settings['start_heading']
    localization = str(launch_file('pilsbot_navigation', 'localization.launch.py'))
    # Each include scoped: Humble's includes share their launch arguments,
    # and localization.launch.py refuses mapping.launch.py's gps and
    # map_frame, which the rtabmap include sets.
    reference = []
    if backend == 'rtabmap':
        database = tempfile.TemporaryDirectory(prefix='pilsbot_localization_test_')
        DATABASES.append(database)
        localization_arguments.update(delete_db_on_start='true',
                                      database_path=str(Path(database.name) / 'rtabmap.db'))
        reference = [GroupAction([
            PushRosNamespace(REFERENCE),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(localization),
                launch_arguments={'backend': 'ekf', 'publish_tf': 'false',
                                  'use_sim_time': 'true'}.items()),
        ])]
    return LaunchDescription(partition_actions() + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file('pilsbot_simulation', 'sim.launch.py'))),
            launch_arguments={'gui': 'false', 'foxglove': 'false',
                              'cameras': 'true' if backend == 'rtabmap' else 'false',
                              'world': WORLD, 'sensor_seed': str(SENSOR_SEED),
                              **settings['spawn']}.items()),
        ground_truth_bridge(WORLD),
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization),
            launch_arguments=localization_arguments.items())]),
    ] + reference + [
        launch_testing.actions.ReadyToTest(),
    ]), {'backend': backend, 'scenario': scenario}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class TestLocalization(unittest.TestCase):
    """Runs in name order: the drive first, then the services and frames."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'localization_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer, cls.node)
        cls.ground_truth = GroundTruth(cls.node)
        cls.odom = None
        cls.driven = 0.0
        cls.last_odom_position = None
        cls.set_poses = []
        cls.fixes = []
        cls.robot_in_map = {topic: 0 for topic in set(ROBOT_IN_MAP.values())}
        # /gps/filtered: (driven, stamp, latitude, longitude).
        cls.filtered_fixes = []
        # Every (parent, child) seen on /tf and /tf_static that involves map
        # or rtabmap_map or has odom as child, and the odometry driven when
        # each first appeared.
        cls.map_odom_links = {'/tf': set(), '/tf_static': set()}
        cls.first_seen = {}
        cls.static_offsets = []
        cls.node.create_subscription(
            TFMessage, '/tf', lambda m: cls.on_tf('/tf', m), 100)
        cls.node.create_subscription(
            TFMessage, '/tf_static', lambda m: cls.on_tf('/tf_static', m),
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.node.create_subscription(Odometry, '/odom', cls.on_odom, 50)
        cls.node.create_subscription(PoseWithCovarianceStamped, '/set_pose', cls.on_set_pose, 10)
        cls.node.create_subscription(NavSatFix, '/fix', cls.fixes.append, 10)
        for topic in cls.robot_in_map:
            cls.node.create_subscription(
                Odometry, topic, lambda m, topic=topic: cls.on_robot_in_map(topic), 10)
        cls.node.create_subscription(NavSatFix, '/gps/filtered', cls.on_filtered_fix, 10)
        # The reference EKF beside rtabmap: its estimates (stamp, x, y, yaw)
        # and resets.
        cls.reference = deque(maxlen=300)
        cls.reference_resets = []
        cls.node.create_subscription(Odometry, REFERENCE_ESTIMATE, cls.on_reference, 50)
        cls.node.create_subscription(
            PoseWithCovarianceStamped, f'/{REFERENCE}/set_pose',
            lambda message: cls.reference_resets.append((cls.driven, message)), 10)
        # (driven, rtabmap - EKF position, heading) where both are checked,
        # and the reference's errors against ground truth.
        cls.agreement = []
        cls.reference_log = []
        cls.command = cls.node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        cls.from_ll = cls.node.create_client(FromLL, '/fromLL')
        cls.to_ll = cls.node.create_client(ToLL, '/toLL')
        cls.map_data = cls.node.create_client(GetMap, '/rtabmap/rtabmap/get_map_data')
        cls.drive_log = []

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_tf(cls, topic, message):
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if {'map', 'rtabmap_map'} & {parent, child} or child == 'odom':
                cls.map_odom_links[topic].add((parent, child))
                cls.first_seen.setdefault((topic, parent, child), cls.driven)
                if (parent, child) == ('map', 'rtabmap_map'):
                    cls.static_offsets.append((topic, cls.driven, transform.transform))

    @classmethod
    def on_odom(cls, message):
        position = message.pose.pose.position
        if cls.last_odom_position is not None:
            cls.driven += math.hypot(position.x - cls.last_odom_position[0],
                                     position.y - cls.last_odom_position[1])
        cls.last_odom_position = (position.x, position.y)
        cls.odom = message

    @classmethod
    def on_set_pose(cls, message):
        cls.set_poses.append((cls.driven, message))

    @classmethod
    def on_robot_in_map(cls, topic):
        cls.robot_in_map[topic] += 1

    @classmethod
    def on_reference(cls, message):
        pose = message.pose.pose
        cls.reference.append((stamp_seconds(message.header.stamp), pose.position.x,
                              pose.position.y, yaw_of(pose.orientation)))

    def reference_at(self, seconds):
        """Return the reference EKF's (x, y, yaw) stamped within MATCH of seconds, or None."""
        best = min(self.reference, key=lambda entry: abs(entry[0] - seconds), default=None)
        if best is None or abs(best[0] - seconds) > MATCH:
            return None
        return best[1:]

    @classmethod
    def on_filtered_fix(cls, message):
        cls.filtered_fixes.append((cls.driven, stamp_seconds(message.header.stamp),
                                   message.latitude, message.longitude))

    def spin_until(self, condition, timeout, every=None):
        """Spin until condition() is true; call every() about 20 times a second."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if every is not None:
                every()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def send(self, speed, steering):
        message = AckermannDriveStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.drive.speed = speed
        message.drive.steering_angle = steering
        message.drive.steering_angle_velocity = STEERING_AUTHORITY
        self.command.publish(message)

    def odom_yaw(self):
        return yaw_of(self.odom.pose.pose.orientation)

    def ground_truth_at(self, seconds):
        """Return the ground-truth (x, y, yaw) stamped closest to seconds, or None."""
        best = None
        for pose in reversed(self.ground_truth.history(MODEL)):
            gap = abs(stamp_seconds(pose.header.stamp) - seconds)
            if best is None or gap < best[0]:
                best = (gap, pose)
            elif gap > best[0]:
                break  # older poses only get further away
        if best is None or best[0] > 0.1:
            return None
        transform = best[1].transform
        return (transform.translation.x, transform.translation.y, yaw_of(transform.rotation))

    def estimate(self):
        """Return the estimated (stamp, x, y, yaw) of base_footprint in map, or None."""
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        t = transform.transform
        return (stamp_seconds(transform.header.stamp), t.translation.x, t.translation.y,
                yaw_of(t.rotation))

    def sample(self, backend, scenario, errors):
        """Compare the estimate with ground truth (and the reference EKF), once checked."""
        estimate = self.estimate()
        if estimate is None:
            return
        stamp, x, y, yaw = estimate
        reference = self.reference_at(stamp) if backend == 'rtabmap' else None
        if reference is not None and self.driven >= AGREEMENT_FROM and self.reference_resets:
            self.agreement.append((self.driven, math.hypot(x - reference[0], y - reference[1]),
                                   abs(angle_difference(yaw, reference[2]))))
        truth = self.ground_truth_at(stamp)
        if truth is None:
            return
        position = math.hypot(x - truth[0], y - truth[1])
        heading = abs(angle_difference(yaw, truth[2]))
        self.drive_log.append((self.driven, position, heading))
        if reference is not None:
            self.reference_log.append((
                self.driven, math.hypot(reference[0] - truth[0], reference[1] - truth[1]),
                abs(angle_difference(reference[2], truth[2]))))
        if self.driven >= check_from(backend, scenario):
            errors.append((self.driven, position, heading))

    def run_phase(self, backend, scenario, phase, errors):
        kind = phase[0]
        start_time, start_driven, start_yaw = self.now(), self.driven, self.odom_yaw()
        turned = [0.0, start_yaw]

        def turn_progress():
            yaw = self.odom_yaw()
            turned[0] += angle_difference(yaw, turned[1])
            turned[1] = yaw
            return abs(math.degrees(turned[0]))

        if kind == 'wait':
            done = lambda: self.now() - start_time >= phase[1]  # noqa: E731
            command = (0.0, 0.0)
        elif kind == 'straight':
            done = lambda: self.driven - start_driven >= phase[1]  # noqa: E731
            command = (SPEED, 0.0)
        else:
            done = lambda: turn_progress() >= phase[1]  # noqa: E731
            command = (SPEED, phase[2])

        def every():
            self.send(*command)
            # Only while driving: "from the start" is from the first metre,
            # after the estimate had the standing phase's fixes.
            if kind != 'wait':
                self.sample(backend, scenario, errors)

        return self.spin_until(done, TIMEOUTS[backend]['phase'], every)

    def report_gnss_error(self):
        """Log the relay's GNSS error against the ground-truth antenna (for the record)."""
        errors = []
        for fix in self.fixes:
            truth = self.ground_truth_at(stamp_seconds(fix.header.stamp))
            if truth is None:
                continue
            east, north = lat_lon_to_enu(ORIGIN, fix.latitude, fix.longitude)
            antenna = (truth[0] + ANTENNA_AHEAD * math.cos(truth[2]),
                       truth[1] + ANTENNA_AHEAD * math.sin(truth[2]))
            errors.append(math.hypot(east - antenna[0], north - antenna[1]))
        if errors:
            self.node.get_logger().info(
                f'GNSS error of the {len(errors)} fixes matched to ground truth: mean '
                f'{np.mean(errors):.2f} m, max {np.max(errors):.2f} m')

    def test_0_the_estimate_follows_ground_truth(self, backend, scenario):
        run = f'{backend}/{scenario}'
        self.assertTrue(self.spin_until(lambda: self.odom is not None and self.now() > 0.0,
                                        TIMEOUTS[backend]['odom']), 'no /odom or no /clock')
        self.assertTrue(self.spin_until(lambda: self.ground_truth.latest(MODEL) is not None,
                                        30.0), 'no ground truth')
        errors = []
        for phase in SCENARIOS[scenario]['route']:
            truth_before = self.ground_truth.latest(MODEL).transform
            driven_before, yaw_before = self.driven, self.odom_yaw()
            completed = self.run_phase(backend, scenario, phase, errors)
            truth_after = self.ground_truth.latest(MODEL).transform
            # Odometry against ground truth per phase, for the record.
            truth_moved = math.hypot(truth_after.translation.x - truth_before.translation.x,
                                     truth_after.translation.y - truth_before.translation.y)
            truth_turned = angle_difference(yaw_of(truth_after.rotation),
                                            yaw_of(truth_before.rotation))
            odom_turned = angle_difference(self.odom_yaw(), yaw_before)
            self.node.get_logger().info(
                f'{run}: {phase} completed={completed}: odometry '
                f'{self.driven - driven_before:.2f} m, {math.degrees(odom_turned):+.1f} deg; '
                f'ground truth {truth_moved:.2f} m, {math.degrees(truth_turned):+.1f} deg')
            self.assertTrue(completed, f'{run}: phase {phase} did not complete')
        for _ in range(20):
            self.send(0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)

        self.report_gnss_error()
        for name, log in (('', self.drive_log), (' (reference EKF)', self.reference_log)):
            for distance in (0, 2, 5, 10, 15, 20, 25, 30, 35, 40):
                at = [entry for entry in log if entry[0] >= distance]
                # rtabmap's estimate exists only once rtabmap_map is placed.
                if at and at[0][0] < distance + 1.0:
                    self.node.get_logger().info(
                        f'{run}{name}: at {at[0][0]:.1f} m: position error {at[0][1]:.2f} m, '
                        f'heading error {math.degrees(at[0][2]):.1f} deg')
        if backend == 'rtabmap':
            placed = self.first_seen.get(('/tf_static', 'map', 'rtabmap_map'))
            self.node.get_logger().info(
                f'{run}: map -> rtabmap_map placed after '
                f'{"(never)" if placed is None else f"{placed:.1f} m"}; checked from '
                f'{check_from(backend, scenario):g} m')
        self.assertTrue(errors, f'{run}: no estimate compared with ground truth')
        # An estimate from where it is checked on: none until later would
        # leave the first metres unchecked.
        self.assertLess(errors[0][0], check_from(backend, scenario) + 1.0,
                        f'{run}: the first estimate compared at {errors[0][0]:.1f} m driven')
        worst_position = max(errors, key=lambda entry: entry[1])
        worst_heading = max(errors, key=lambda entry: entry[2])
        self.node.get_logger().info(
            f'{run}: {len(errors)} samples from {check_from(backend, scenario):g} m '
            f'to {errors[-1][0]:.1f} m: worst position {worst_position[1]:.2f} m at '
            f'{worst_position[0]:.1f} m, worst heading {math.degrees(worst_heading[2]):.1f} '
            f'deg at {worst_heading[0]:.1f} m; mean position '
            f'{np.mean([entry[1] for entry in errors]):.2f} m; final {errors[-1][1]:.2f} m / '
            f'{math.degrees(errors[-1][2]):.1f} deg')
        self.assertLessEqual(worst_heading[2], HEADING_TOLERANCE,
                             f'{run}: heading error {math.degrees(worst_heading[2]):.1f} '
                             f'deg at {worst_heading[0]:.1f} m driven')
        self.assertLessEqual(worst_position[1], POSITION_TOLERANCE,
                             f'{run}: position error {worst_position[1]:.2f} m at '
                             f'{worst_position[0]:.1f} m driven')

    def test_1_only_the_ekf_is_reset_by_the_heading_initialiser(self, backend, scenario):
        resets = [(driven, stamp_seconds(message.header.stamp),
                   math.degrees(yaw_of(message.pose.pose.orientation)))
                  for driven, message in self.set_poses]
        self.node.get_logger().info(f'{backend}/{scenario}: /set_pose (driven m, stamp, '
                                    f'heading deg): {resets}')
        if backend == 'ekf' and SCENARIOS[scenario]['start_heading'] is None:
            # Once, after 20 m.
            self.assertEqual(len(resets), 1, f'{scenario}: resets {resets}')
            self.assertGreaterEqual(resets[0][0], 20.0)
        else:
            # start_heading given, or rtabmap: no initialiser.
            self.assertEqual(resets, [], f'{backend}/{scenario}')
        if backend == 'rtabmap':
            # The reference EKF beside rtabmap has its own, on its own topic.
            reference = [(driven, math.degrees(yaw_of(message.pose.pose.orientation)))
                         for driven, message in self.reference_resets]
            self.node.get_logger().info(f'{backend}/{scenario}: reference EKF\'s /set_pose '
                                        f'(driven m, heading deg): {reference}')
            self.assertEqual(len(reference), 1, f'reference EKF resets {reference}')
            self.assertGreaterEqual(reference[0][0], 20.0)

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=SERVICE_TIMEOUT),
                        f'{client.srv_name} not offered')
        future = client.call_async(request)
        self.assertTrue(self.spin_until(future.done, SERVICE_TIMEOUT),
                        f'{client.srv_name} did not answer')
        return future.result()

    def from_ll_call(self, latitude, longitude):
        request = FromLL.Request()
        request.ll_point.latitude = latitude
        request.ll_point.longitude = longitude
        point = self.call(self.from_ll, request).map_point
        return point.x, point.y

    def to_ll_call(self, x, y):
        request = ToLL.Request()
        request.map_point.x = x
        request.map_point.y = y
        point = self.call(self.to_ll, request).ll_point
        return point.latitude, point.longitude

    def test_2_from_ll_puts_the_site_origin_at_maps_origin(self, backend, scenario):
        x, y = self.from_ll_call(*ORIGIN)

        self.assertLess(math.hypot(x, y), 0.01, f'fromLL(origin) = ({x:.4f}, {y:.4f})')

    def test_3_from_ll_is_east_north_within_10_cm_at_100_m(self, backend, scenario):
        for east, north in [(100.0, 0.0), (0.0, 100.0), (-70.7, -70.7)]:
            x, y = self.from_ll_call(*enu_to_lat_lon(ORIGIN, east, north))
            self.node.get_logger().info(f'fromLL of ENU ({east}, {north}): ({x:.3f}, {y:.3f})')
            self.assertLess(math.hypot(x - east, y - north), FROM_LL_TOLERANCE,
                            f'fromLL of ENU ({east}, {north}) = ({x:.3f}, {y:.3f})')

    def test_4_to_ll_and_back_within_a_millimetre(self, backend, scenario):
        for x, y in [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (-35.0, -1.8), (500.0, 500.0)]:
            back = self.from_ll_call(*self.to_ll_call(x, y))
            self.assertLess(math.hypot(back[0] - x, back[1] - y), ROUND_TRIP_TOLERANCE,
                            f'({x}, {y}) -> toLL -> fromLL = {back}')

    def test_5_one_publisher_gives_odom_its_parent(self, backend, scenario):
        found = self.spin_until(lambda: self.tf_buffer.can_transform('map', 'odom', Time()),
                                30.0)
        self.assertTrue(found, 'no map -> odom on tf')
        # Since the start, odom's only parent on /tf is the backend's frame
        # (map, or rtabmap_map), nothing else static or dynamic involves map
        # (no map -> utm from navsat_transform), and the backend publishes
        # /tf. Humble's TF listeners do not record who sent a transform, so
        # a second dynamic publisher of the same link would still pass.
        self.assertEqual(self.map_odom_links, MAP_LINKS[backend],
                         'transforms with map or rtabmap_map, or into odom')
        publishers = {f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                      for info in self.node.get_publishers_info_by_topic('/tf')}
        self.assertIn(ODOM_PARENT_PUBLISHER[backend], publishers, f'/tf publishers {publishers}')
        self.assertNotIn('/navsat_transform', publishers)
        if backend == 'rtabmap':
            self.assertNotIn('/ekf_filter_node', publishers)
            static = {f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                      for info in self.node.get_publishers_info_by_topic('/tf_static')}
            self.assertIn('/rtabmap_map_offset', static)

    def test_6_the_robots_pose_in_map_and_as_a_fix_are_published(self, backend, scenario):
        topic = ROBOT_IN_MAP[backend]
        self.spin_until(lambda: self.robot_in_map[topic] > 0 and self.filtered_fixes, 10.0)

        self.assertGreater(self.robot_in_map[topic], 0, f'no {topic}')
        self.assertTrue(self.filtered_fixes, 'no /gps/filtered')
        # /gps/filtered is the estimate as latitude/longitude: within the
        # tolerance of ground truth where the estimate is checked, while
        # driving. (Under rtabmap navsat_transform publishes one without a
        # position, NaN, before rtabmap_map is placed.)
        checked_from = max(check_from(backend, scenario), 1.0)
        compared = 0
        for driven, stamp, latitude, longitude in self.filtered_fixes:
            if not (math.isfinite(latitude) and math.isfinite(longitude)):
                self.assertEqual(backend, 'rtabmap', '/gps/filtered without a position')
                self.assertLess(driven, MIN_TRACK, '/gps/filtered without a position')
                continue
            truth = self.ground_truth_at(stamp)
            if driven < checked_from or truth is None:
                continue
            east, north = lat_lon_to_enu(ORIGIN, latitude, longitude)
            compared += 1
            self.assertLess(math.hypot(east - truth[0], north - truth[1]), POSITION_TOLERANCE,
                            f'/gps/filtered at {driven:.1f} m driven')
        self.assertGreater(compared, 0, 'no /gps/filtered compared with ground truth')

    def test_7_rtabmap_map_is_placed_at_rtabmaps_gnss_origin(self, backend, scenario):
        if backend != 'rtabmap':
            self.skipTest('backend:=rtabmap only')
        self.assertTrue(self.static_offsets, 'no map -> rtabmap_map')
        topics = {topic for topic, _, _ in self.static_offsets}
        self.assertEqual(topics, {'/tf_static'})
        # Placed once rtabmap's fixes span min_track (node 1's fix is taken
        # while the robot stands), not before.
        placed_at = self.first_seen[('/tf_static', 'map', 'rtabmap_map')]
        self.assertGreaterEqual(placed_at, MIN_TRACK - 0.1,
                                f'map -> rtabmap_map after {placed_at:.1f} m')
        # fromLL of node 1's fix (agreed after the spike), yaw 0: asked here
        # of rtabmap and navsat_transform directly.
        request = GetMap.Request()
        request.global_map = True
        request.optimized = False
        request.graph_only = True
        nodes = {node.id: node for node in self.call(self.map_data, request).data.nodes}
        self.assertIn(1, nodes)
        fix = nodes[1].data.gps
        self.assertGreater(fix.stamp, 0.0, 'node 1 has no fix')
        expected = self.from_ll_call(fix.latitude, fix.longitude)
        offset = self.static_offsets[-1][2]
        self.node.get_logger().info(
            f'{scenario}: map -> rtabmap_map ({offset.translation.x:.3f}, '
            f'{offset.translation.y:.3f}) after {placed_at:.1f} m; fromLL of node 1\'s fix '
            f'({expected[0]:.3f}, {expected[1]:.3f})')
        self.assertLess(math.hypot(offset.translation.x - expected[0],
                                   offset.translation.y - expected[1]), 0.01)
        self.assertEqual((offset.rotation.x, offset.rotation.y, offset.rotation.z,
                          offset.rotation.w), (0.0, 0.0, 0.0, 1.0))
        # The spawn point's antenna, within the GNSS error.
        spawn = SCENARIOS[scenario]['spawn']
        yaw = float(spawn['yaw'])
        antenna = (float(spawn['x']) + ANTENNA_AHEAD * math.cos(yaw),
                   float(spawn['y']) + ANTENNA_AHEAD * math.sin(yaw))
        self.assertLess(math.hypot(expected[0] - antenna[0], expected[1] - antenna[1]),
                        POSITION_TOLERANCE)

    def test_8_rtabmap_and_the_ekf_beside_it_agree(self, backend, scenario):
        if backend != 'rtabmap':
            self.skipTest('backend:=rtabmap only (the reference EKF runs beside it)')
        run = f'{backend}/{scenario}'
        self.assertTrue(self.agreement, f'{run}: no reference EKF estimate matched rtabmap\'s '
                        f'from {AGREEMENT_FROM:g} m')
        positions = [entry[1] for entry in self.agreement]
        worst_position = max(self.agreement, key=lambda entry: entry[1])
        worst_heading = max(self.agreement, key=lambda entry: entry[2])
        reference = [entry for entry in self.reference_log if entry[0] >= AGREEMENT_FROM]
        self.node.get_logger().info(
            f'{run}: rtabmap - reference EKF from {self.agreement[0][0]:.1f} m '
            f'({len(self.agreement)} samples): position mean {np.mean(positions):.2f} m, max '
            f'{worst_position[1]:.2f} m at {worst_position[0]:.1f} m; heading max '
            f'{math.degrees(worst_heading[2]):.1f} deg at {worst_heading[0]:.1f} m. '
            f'Reference EKF - ground truth: worst '
            f'{max((entry[1] for entry in reference), default=math.nan):.2f} m, '
            f'{math.degrees(max((entry[2] for entry in reference), default=math.nan)):.1f} deg')
        # From AGREEMENT_FROM, or from the reference's reset if later.
        start = max([AGREEMENT_FROM] + [driven for driven, _ in self.reference_resets])
        self.assertLess(self.agreement[0][0], start + 1.0,
                        f'{run}: compared only from {self.agreement[0][0]:.1f} m')
        self.assertGreaterEqual(self.agreement[-1][0] - self.agreement[0][0], AGREEMENT_SPAN,
                                f'{run}: compared over {self.agreement[0][0]:.1f} to '
                                f'{self.agreement[-1][0]:.1f} m only')
        self.assertLessEqual(worst_position[1], AGREEMENT_POSITION,
                             f'{run}: rtabmap and the EKF {worst_position[1]:.2f} m apart at '
                             f'{worst_position[0]:.1f} m driven')
        self.assertLessEqual(worst_heading[2], AGREEMENT_HEADING,
                             f'{run}: rtabmap and the EKF '
                             f'{math.degrees(worst_heading[2]):.1f} deg apart at '
                             f'{worst_heading[0]:.1f} m driven')


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):

    def test_the_packages_nodes_exited_cleanly(self, proc_info):
        # Stopped by the launch's SIGINT, they exit with 0 (spinning.py).
        # Other packages' processes are logged, not checked.
        own, others = {}, {}
        for event in proc_info:
            name = event.action.process_details['name']
            target = own if any(name.startswith(node) for node in OWN_NODES) else others
            target[name] = event.returncode
        print(f'exit codes: {own}; other processes not exiting with 0: '
              f'{ {name: code for name, code in others.items() if code != 0} }')
        self.assertTrue(own, 'none of the package\'s nodes ran')
        self.assertEqual({name: code for name, code in own.items() if code != 0}, {})
