# Localisation test (backend:=ekf), headless, once per scenario.
#
# pilsbot_simulation's sim.launch.py in citysim_block without cameras, with
# a fixed GNSS/IMU error seed, and localization.launch.py backend:=ekf.
# The robot drives straight routes (turns run away:
# pilsbot/pilsbot_simulation#22) while the test compares the EKF's map ->
# base_footprint with Gazebo's ground truth. The tolerances are the ones agreed after the M3 spike
# (pilsbot/pilsbot_navigation#8): heading <= 10 deg and position <= 6 m from
# 25 m driven on, where the heading initialiser must have found an unknown
# start heading (it resets the EKF after 20 m); with start_heading, the same
# from the start. Gazebo's world frame is east-north at the site origin
# (Bremen Marktplatz) like map, so the ground truth needs no conversion.
#
# Then: fromLL of points 100 m east and north of the origin within 0.1 m
# (map has the UTM scale, 4 cm per 100 m short), toLL -> fromLL round trips
# within 1 mm, and the EKF alone gives odom a parent.
#
# Needs Gazebo Fortress (ign), ros_gz, gz_ros2_control, pilsbot_simulation,
# citysim and robot_localization, and takes a few minutes per scenario. It
# is skipped where they are missing, or with PILSBOT_SKIP_GAZEBO_TESTS=1;
# `colcon test --ctest-args -LE gazebo` leaves it out as well.
import math
from pathlib import Path
import sys
import time
import unittest

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
from sensor_msgs.msg import NavSatFix
import tf2_ros
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import gazebo_unavailable, ground_truth_bridge, GroundTruth, \
    launch_file, NothingLeftBehind, partition_actions  # noqa: E402, I100

WORLD = 'citysim_block'
MODEL = 'pilsbot'
# The relay's error seed: every run of a scenario gets the same GNSS and
# IMU errors.
SENSOR_SEED = 0
# Bremen Marktplatz (config/sites/bremen_marktplatz.yaml), citysim's
# <spherical_coordinates>.
ORIGIN = (53.0758, 8.8072)

HEADING_TOLERANCE = math.radians(10.0)
POSITION_TOLERANCE = 6.0
# The heading initialiser resets the EKF after 20 m.
CHECK_AFTER_INITIALISER = 25.0
FROM_LL_TOLERANCE = 0.1
ROUND_TRIP_TOLERANCE = 0.001

COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
STEERING_AUTHORITY = 1.0
SPEED = 1.0

# Route phases: ('wait', seconds of sim time), ('straight', metres of
# odometry), ('turn', degrees of odometry yaw, steering angle; at most
# 0.111 rad at 1 m/s: pilsbot/pilsbot_simulation#22). The first
# wait lets the controllers activate (hardware activator, 5 s) and the EKF
# take in the first fixes.
SCENARIOS = {
    # Heading west, the filter starts at 0 (east): the EKF's saddle point,
    # which the heading initialiser must resolve. Straight along the main
    # road's northern lane.
    'unknown_heading_180': {
        'spawn': {'x': '20.0', 'y': '1.8', 'yaw': str(math.pi)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 40.0)],
        'check_from': CHECK_AFTER_INITIALISER,
    },
    # Heading south (-90 deg) on the north-south street (the spike's live90
    # street, driven the other way). No turn: the spike's main route (east,
    # a -0.111 rad left turn, north) went wrong in all four runs of this
    # test: the steering ran away (pilsbot/pilsbot_simulation#22) or the
    # robot kept turning after the turn. The initialiser's fit across a
    # turn is covered by test_track_heading.py. Add a gentle turn here once
    # pilsbot/pilsbot_simulation#22 is fixed.
    'unknown_heading_minus_90': {
        'spawn': {'x': '-13.2', 'y': '12.0', 'yaw': str(-math.pi / 2)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 32.0)],
        'check_from': CHECK_AFTER_INITIALISER,
    },
    # Spawned heading north with start_heading:=90: no initialiser, the
    # tolerances hold from the start of the drive. The standing before it
    # is not compared: the EKF sits at map's origin until its first GNSS
    # position.
    'start_heading_90': {
        'spawn': {'x': '-13.2', 'y': '-20.0', 'yaw': str(math.pi / 2)},
        'start_heading': '90',
        'route': [('wait', 10.0), ('straight', 32.0)],
        'check_from': 0.0,
    },
}

# Wall-clock limits. Without cameras citysim_block runs at about real time.
ODOM_TIMEOUT = 180.0
PHASE_TIMEOUT = 240.0
SERVICE_TIMEOUT = 30.0


def localization_unavailable():
    for package in ['robot_localization', 'citysim']:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            return f'{package} is not installed'
    return None


def unavailable():
    return gazebo_unavailable() or localization_unavailable()


@launch_testing.parametrize('scenario', list(SCENARIOS))
@unittest.skipIf(unavailable() is not None, unavailable())
@pytest.mark.launch_test
def generate_test_description(scenario):
    settings = SCENARIOS[scenario]
    localization_arguments = {'backend': 'ekf', 'use_sim_time': 'true'}
    if settings['start_heading'] is not None:
        localization_arguments['start_heading'] = settings['start_heading']
    return LaunchDescription(partition_actions() + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file('pilsbot_simulation', 'sim.launch.py'))),
            launch_arguments={'gui': 'false', 'foxglove': 'false', 'cameras': 'false',
                              'world': WORLD, 'sensor_seed': str(SENSOR_SEED),
                              **settings['spawn']}.items()),
        ground_truth_bridge(WORLD),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'localization.launch.py'))),
            launch_arguments=localization_arguments.items()),
        launch_testing.actions.ReadyToTest(),
    ]), {'scenario': scenario}


# --- WGS84: the test's own conversion between east-north at the origin and
# latitude/longitude (Gazebo's NavSat matched it to 1 mm in the spike).

A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)


def ecef(latitude, longitude, height=0.0):
    phi, lam = math.radians(latitude), math.radians(longitude)
    n = A / math.sqrt(1 - E2 * math.sin(phi) ** 2)
    return np.array([(n + height) * math.cos(phi) * math.cos(lam),
                     (n + height) * math.cos(phi) * math.sin(lam),
                     (n * (1 - E2) + height) * math.sin(phi)])


def enu_axes(latitude, longitude):
    phi, lam = math.radians(latitude), math.radians(longitude)
    return np.array([[-math.sin(lam), math.cos(lam), 0.0],
                     [-math.sin(phi) * math.cos(lam), -math.sin(phi) * math.sin(lam),
                      math.cos(phi)],
                     [math.cos(phi) * math.cos(lam), math.cos(phi) * math.sin(lam),
                      math.sin(phi)]])


def enu_to_lat_lon(east, north):
    x, y, z = ecef(*ORIGIN) + enu_axes(*ORIGIN).T @ np.array([east, north, 0.0])
    longitude = math.atan2(y, x)
    p = math.hypot(x, y)
    latitude = math.atan2(z, p * (1 - E2))
    for _ in range(10):
        n = A / math.sqrt(1 - E2 * math.sin(latitude) ** 2)
        height = p / math.cos(latitude) - n
        latitude = math.atan2(z, p * (1 - E2 * n / (n + height)))
    return math.degrees(latitude), math.degrees(longitude)


def lat_lon_to_enu(latitude, longitude):
    east, north, _ = enu_axes(*ORIGIN) @ (ecef(latitude, longitude) - ecef(*ORIGIN))
    return east, north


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
        cls.global_odometry = 0
        cls.filtered_fixes = 0
        # Every (parent, child) seen on /tf and /tf_static that involves the
        # map frame or has odom as child.
        cls.map_odom_links = {'/tf': set(), '/tf_static': set()}
        cls.node.create_subscription(
            TFMessage, '/tf', lambda m: cls.on_tf('/tf', m), 100)
        cls.node.create_subscription(
            TFMessage, '/tf_static', lambda m: cls.on_tf('/tf_static', m),
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.node.create_subscription(Odometry, '/odom', cls.on_odom, 50)
        cls.node.create_subscription(PoseWithCovarianceStamped, '/set_pose', cls.on_set_pose, 10)
        cls.node.create_subscription(NavSatFix, '/fix', cls.fixes.append, 10)
        cls.node.create_subscription(Odometry, '/odometry/global', cls.on_global_odometry, 10)
        cls.node.create_subscription(NavSatFix, '/gps/filtered', cls.on_filtered_fix, 10)
        cls.command = cls.node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        cls.from_ll = cls.node.create_client(FromLL, '/fromLL')
        cls.to_ll = cls.node.create_client(ToLL, '/toLL')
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
            if 'map' in (parent, child) or child == 'odom':
                cls.map_odom_links[topic].add((parent, child))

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
    def on_global_odometry(cls, message):
        cls.global_odometry += 1

    @classmethod
    def on_filtered_fix(cls, message):
        cls.filtered_fixes += 1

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
        """Return the EKF's (stamp, x, y, yaw) of base_footprint in map, or None."""
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        t = transform.transform
        return (stamp_seconds(transform.header.stamp), t.translation.x, t.translation.y,
                yaw_of(t.rotation))

    def sample(self, scenario, errors):
        """Compare the estimate with ground truth, once it is checked."""
        estimate = self.estimate()
        if estimate is None:
            return
        stamp, x, y, yaw = estimate
        truth = self.ground_truth_at(stamp)
        if truth is None:
            return
        position = math.hypot(x - truth[0], y - truth[1])
        heading = abs(angle_difference(yaw, truth[2]))
        self.drive_log.append((self.driven, position, heading))
        if self.driven >= SCENARIOS[scenario]['check_from']:
            errors.append((self.driven, position, heading))

    def run_phase(self, scenario, phase, errors):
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
            # after the EKF had the standing phase's fixes.
            if kind != 'wait':
                self.sample(scenario, errors)

        return self.spin_until(done, PHASE_TIMEOUT, every)

    def report_gnss_error(self):
        """Log the relay's GNSS error against the ground-truth antenna (for the record)."""
        errors = []
        for fix in self.fixes:
            truth = self.ground_truth_at(stamp_seconds(fix.header.stamp))
            if truth is None:
                continue
            east, north = lat_lon_to_enu(fix.latitude, fix.longitude)
            # gps: 0.30 m ahead of base_footprint (URDF placeholder).
            antenna = (truth[0] + 0.3 * math.cos(truth[2]), truth[1] + 0.3 * math.sin(truth[2]))
            errors.append(math.hypot(east - antenna[0], north - antenna[1]))
        if errors:
            self.node.get_logger().info(
                f'GNSS error of the {len(errors)} fixes matched to ground truth: mean '
                f'{np.mean(errors):.2f} m, max {np.max(errors):.2f} m')

    def test_0_the_estimate_follows_ground_truth(self, scenario):
        self.assertTrue(self.spin_until(lambda: self.odom is not None and self.now() > 0.0,
                                        ODOM_TIMEOUT), 'no /odom or no /clock')
        self.assertTrue(self.spin_until(lambda: self.ground_truth.latest(MODEL) is not None,
                                        30.0), 'no ground truth')
        errors = []
        for phase in SCENARIOS[scenario]['route']:
            truth_before = self.ground_truth.latest(MODEL).transform
            driven_before, yaw_before = self.driven, self.odom_yaw()
            completed = self.run_phase(scenario, phase, errors)
            truth_after = self.ground_truth.latest(MODEL).transform
            # Odometry against ground truth per phase, for the record.
            truth_moved = math.hypot(truth_after.translation.x - truth_before.translation.x,
                                     truth_after.translation.y - truth_before.translation.y)
            truth_turned = angle_difference(yaw_of(truth_after.rotation),
                                            yaw_of(truth_before.rotation))
            odom_turned = angle_difference(self.odom_yaw(), yaw_before)
            self.node.get_logger().info(
                f'{scenario}: {phase} completed={completed}: odometry '
                f'{self.driven - driven_before:.2f} m, {math.degrees(odom_turned):+.1f} deg; '
                f'ground truth {truth_moved:.2f} m, {math.degrees(truth_turned):+.1f} deg')
            self.assertTrue(completed, f'{scenario}: phase {phase} did not complete')
        for _ in range(20):
            self.send(0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)

        self.report_gnss_error()
        for distance in (0, 5, 10, 15, 20, 25, 30, 40):
            at = [entry for entry in self.drive_log if entry[0] >= distance]
            if at:
                self.node.get_logger().info(
                    f'{scenario}: at {at[0][0]:.1f} m: position error {at[0][1]:.2f} m, '
                    f'heading error {math.degrees(at[0][2]):.1f} deg')
        self.assertTrue(errors, f'{scenario}: no estimate compared with ground truth')
        worst_position = max(errors, key=lambda entry: entry[1])
        worst_heading = max(errors, key=lambda entry: entry[2])
        self.node.get_logger().info(
            f'{scenario}: {len(errors)} samples from {SCENARIOS[scenario]["check_from"]} m '
            f'to {errors[-1][0]:.1f} m: worst position {worst_position[1]:.2f} m at '
            f'{worst_position[0]:.1f} m, worst heading {math.degrees(worst_heading[2]):.1f} '
            f'deg at {worst_heading[0]:.1f} m; final {errors[-1][1]:.2f} m / '
            f'{math.degrees(errors[-1][2]):.1f} deg')
        self.assertLessEqual(worst_heading[2], HEADING_TOLERANCE,
                             f'{scenario}: heading error {math.degrees(worst_heading[2]):.1f} '
                             f'deg at {worst_heading[0]:.1f} m driven')
        self.assertLessEqual(worst_position[1], POSITION_TOLERANCE,
                             f'{scenario}: position error {worst_position[1]:.2f} m at '
                             f'{worst_position[0]:.1f} m driven')

    def test_1_the_heading_initialiser_resets_the_ekf_once_without_start_heading(
            self, scenario):
        resets = [(driven, stamp_seconds(message.header.stamp),
                   math.degrees(yaw_of(message.pose.pose.orientation)))
                  for driven, message in self.set_poses]
        self.node.get_logger().info(f'{scenario}: /set_pose (driven m, stamp, heading deg): '
                                    f'{resets}')
        if SCENARIOS[scenario]['start_heading'] is None:
            self.assertEqual(len(resets), 1, f'{scenario}: resets {resets}')
            self.assertGreaterEqual(resets[0][0], 20.0)
        else:
            self.assertEqual(resets, [], f'{scenario}: start_heading given')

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

    def test_2_from_ll_puts_the_site_origin_at_maps_origin(self, scenario):
        x, y = self.from_ll_call(*ORIGIN)

        self.assertLess(math.hypot(x, y), 0.01, f'fromLL(origin) = ({x:.4f}, {y:.4f})')

    def test_3_from_ll_is_east_north_within_10_cm_at_100_m(self, scenario):
        for east, north in [(100.0, 0.0), (0.0, 100.0), (-70.7, -70.7)]:
            x, y = self.from_ll_call(*enu_to_lat_lon(east, north))
            self.node.get_logger().info(f'fromLL of ENU ({east}, {north}): ({x:.3f}, {y:.3f})')
            self.assertLess(math.hypot(x - east, y - north), FROM_LL_TOLERANCE,
                            f'fromLL of ENU ({east}, {north}) = ({x:.3f}, {y:.3f})')

    def test_4_to_ll_and_back_within_a_millimetre(self, scenario):
        for x, y in [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (-35.0, -1.8), (500.0, 500.0)]:
            back = self.from_ll_call(*self.to_ll_call(x, y))
            self.assertLess(math.hypot(back[0] - x, back[1] - y), ROUND_TRIP_TOLERANCE,
                            f'({x}, {y}) -> toLL -> fromLL = {back}')

    def test_5_the_ekf_alone_publishes_map_to_odom(self, scenario):
        found = self.spin_until(lambda: self.tf_buffer.can_transform('map', 'odom', Time()),
                                30.0)
        self.assertTrue(found, 'no map -> odom on /tf')
        # Since the start, odom's only parent and map's only child on /tf is
        # the other, nothing static involves either (no map -> utm from
        # navsat_transform), and the EKF publishes /tf. Humble's TF
        # listeners do not record who sent a transform, so a second dynamic
        # map -> odom beside the EKF's would still pass.
        self.assertEqual(self.map_odom_links, {'/tf': {('map', 'odom')}, '/tf_static': set()},
                         'transforms with map, or into odom')
        publishers = {f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                      for info in self.node.get_publishers_info_by_topic('/tf')}
        self.assertIn('/ekf_filter_node', publishers, f'/tf publishers {publishers}')
        self.assertNotIn('/navsat_transform', publishers)

    def test_6_the_filtered_position_and_global_odometry_are_published(self, scenario):
        self.spin_until(lambda: self.global_odometry > 0 and self.filtered_fixes > 0, 10.0)

        self.assertGreater(self.global_odometry, 0, 'no /odometry/global')
        self.assertGreater(self.filtered_fixes, 0, 'no /gps/filtered')


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
