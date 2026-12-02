# Localisation test, headless, once per backend and scenario.
#
# pilsbot_simulation's sim.launch.py in citysim_block with a fixed GNSS/IMU
# error seed, and localization.launch.py: backend:=rtabmap with the cameras
# (rtabmap maps their images; a new database per run), backend:=ekf without.
# The robot drives the scenario's route (localization_scenarios.py, one
# list for both backends: straights, the spike's gentle left turn, a sharp
# right turn; standing 10 s or 70 s first) while the test samples map ->
# base_footprint and Gazebo's ground truth, standing included. After the
# drive it compares them in map: Gazebo's world frame is east-north at the
# site origin (Bremen Marktplatz), map east-north at the datum (toLL of
# map's origin: the site origin, or the first fix with datum:=first_fix).
# The tolerances are GNSS-level (M8) (localization_scenarios.py; spec
# pilsbot/pilsbot_vscode_ws#41, Q51): the worst position error over the
# checked stretch at most the worst GNSS error over the same stretch plus
# 1 m, the worst heading error at most 10 deg. The estimate's error in
# map: map -> base_footprint against ground-truth base_footprint, moved
# from Gazebo's world frame into map by map's origin. The receiver's error:
# /fix against the ground-truth gps antenna (0.3 m ahead), a distance, the
# same in either frame; every fix over the stretch compared (no gap over
# 2 s). Street level is milestone 4 (pilsbot/pilsbot_vscode_ws#50). The
# stretch starts at 25 m driven (ekf; rtabmap from 20 m, after
# pilsbot/pilsbot_navigation#8, #9); with start_heading (ekf only), at the
# first estimate, while the robot stands, and ends with the route. The
# first estimate is the first after the EKF's first GNSS position (the
# test's first /odometry/gps, plus 0.1 s for the EKF to fuse it): before it
# the EKF sits at map's origin, its initial state, which is no estimate of
# the position (logged, not checked, at most 2 s;
# pilsbot/pilsbot_navigation#21). There must be an estimate from where a
# run is checked on. Under rtabmap there must be none while the robot
# stands: rtabmap_map is placed only once rtabmap's fixes span 5 m.
# rtabmap refuses start_heading: it runs each start_heading scenario's
# unknown-heading twin instead (rtabmap_equivalent), the same spawn point
# and route, its standing phase checked as above.
#
# The route's ground truth must stay on citysim_block's streets, the
# robot's radius (1.05 m) away from the sidewalks and short of the parked
# car (localization_scenarios.STREETS).
#
# backend:=rtabmap runs also start the ekf backend beside rtabmap, under
# the namespace /ekf_reference with publish_tf:=false and the same datum,
# on the same sensor data: from 25 m on (and after the reference's reset)
# the two estimates must agree within 3 m and 12 deg (the spike's rtabmap -
# EKF: 0.67 m mean, 2.25 m max) over at least 5 m, the reference's map
# moved onto map by its own toLL of its origin. Its navsat_transform takes
# the antenna's lever arm (0.3 m) from tf's map -> base_footprint, which is
# rtabmap's: its GNSS input, and so its heading initialiser, starts once
# rtabmap_map is placed.
#
# Then: map's origin at the datum (fromLL of the datum within 1 cm, toLL of
# the origin within 1 mm; with datum:=first_fix the datum is the first fix
# on /fix), fromLL of points 100 m east and north of the datum within
# 0.1 m (map has the UTM scale, 4 cm per 100 m short), toLL -> fromLL round
# trips within 1 mm, /gps/filtered on the robot (GNSS level over the same
# stretch, matched with ground truth as it arrives, the whole stretch
# compared: at least 15 per s, no gap over 0.5 s), and one publisher gives odom
# its parent: the EKF (map -> odom), or rtabmap (rtabmap_map -> odom) below
# rtabmap_map_offset's static map -> rtabmap_map, which is fromLL of
# rtabmap's GNSS origin and appears only once rtabmap's fixes span 5 m.
# rtabmap gets /fix only once the robot has moved (gnss_motion_gate): every
# fix in its graph, the origin included, is from the drive, none from the
# standing before it.
#
# After the shutdown, the package's own nodes must have exited with 0.
#
# Needs Gazebo Fortress (ign), ros_gz, gz_ros2_control, pilsbot_simulation,
# citysim, robot_localization and (backend:=rtabmap) rtabmap. About a
# minute per ekf run (two with long_standing); with the cameras the sim runs
# slower than real time, so an rtabmap run takes 4 to 5 minutes (10 with
# long_standing). Skipped where those are missing, or with
# PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo` leaves
# it out as well. PILSBOT_LOCALIZATION_BACKENDS and
# PILSBOT_LOCALIZATION_SCENARIOS (comma-separated) run a part of it.
from collections import deque, namedtuple
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseWithCovarianceStamped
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
from rtabmap_msgs.msg import Info
from rtabmap_msgs.srv import GetMap
from sensor_msgs.msg import NavSatFix, NavSatStatus
import tf2_ros
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.rtabmap_origin import gnss_origin, has_fix  # noqa: E402, I100
from localization_scenarios import AGREEMENT_FROM, AGREEMENT_HEADING, AGREEMENT_POSITION, \
    AGREEMENT_SPAN, check_from, checked_while_standing, coverage, datum, FILTERED_MAX_GAP, \
    FILTERED_MIN_RATE, FIX_MAX_GAP, FIX_NEAR_ANTENNA, free_area_margin, FROM_LL_TOLERANCE, \
    gnss_level, MIN_TRACK, over_stretch, phase_speed, ROUND_TRIP_TOLERANCE, runs, \
    SCENARIOS  # noqa: E402, I100
from sim_test_support import gazebo_unavailable, ground_truth_bridge, GroundTruth, \
    launch_file, NothingLeftBehind, partition_actions  # noqa: E402
from wgs84 import enu_to_lat_lon, lat_lon_to_enu  # noqa: E402

WORLD = 'citysim_block'
MODEL = 'pilsbot'
# The relay's error seed: every run of a scenario gets the same GNSS and
# IMU errors.
SENSOR_SEED = 0
# Bremen Marktplatz (config/sites/bremen_marktplatz.yaml), citysim's
# <spherical_coordinates>: the origin of Gazebo's world frame.
ORIGIN = (53.0758, 8.8072)
# gps: 0.30 m ahead of base_footprint (URDF placeholder).
ANTENNA_AHEAD = 0.3

COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
STEERING_AUTHORITY = 1.0

# The reference EKF beside rtabmap: its namespace and output.
REFERENCE = 'ekf_reference'
REFERENCE_ESTIMATE = f'/{REFERENCE}/odometry/global'
# A reference estimate matches rtabmap's when stamped this close (s; the
# EKF publishes at 30 Hz).
MATCH = 0.05
# The EKF's GNSS positions (gnss_odometry_guard's output, backend:=ekf).
EKF_GNSS = '/odometry/gps'
# s of sim time after the test received the first of them, by which the
# EKF (30 Hz) has fused it.
FUSED_AFTER = 0.1
# With start_heading the EKF publishes map -> odom from its initial state
# (map's origin) before that: 24 to 35 m off for about 1 s in the review of
# PR #18. Logged, not checked against ground truth, but it must not last
# longer than this (s of sim time) until pilsbot/pilsbot_navigation#21
# decides what map shows before the first GNSS position.
UNFUSED_WINDOW = 2.0
# The relay's /fix period (s of sim time; pilsbot_simulation, 1 Hz).
FIX_PERIOD = 1.0
# A message is matched with ground truth once it is this old (s of sim time),
# so that ground truth at its stamp has arrived; then it is still in
# GroundTruth's history (1000 poses, about 10 s).
MATCH_DELAY = 0.2
# The package's own nodes (scripts/), whose exit codes are checked.
OWN_NODES = ['rtabmap_map_offset.py', 'heading_initialiser.py', 'gnss_odometry_guard.py',
             'first_fix_datum.py', 'gnss_motion_gate.py']
# The map frames and what publishes them, per backend.
MAP_LINKS = {
    'ekf': {'/tf': {('map', 'odom')}, '/tf_static': set()},
    'rtabmap': {'/tf': {('rtabmap_map', 'odom')}, '/tf_static': {('map', 'rtabmap_map')}},
}
ODOM_PARENT_PUBLISHER = {'ekf': '/ekf_filter_node', 'rtabmap': '/rtabmap/rtabmap'}
# rtabmap's statistics, one per map update: how fast it keeps up with the
# images (it starves for them on a busy machine, pilsbot/pilsbot_navigation#7).
RTABMAP_INFO = '/rtabmap/info'
# The robot's pose in map as nav_msgs/Odometry.
ROBOT_IN_MAP = {'ekf': '/odometry/global', 'rtabmap': '/odometry/filtered'}

# Wall-clock limits. Without cameras citysim_block runs at about real time,
# with them (rtabmap) at about 0.2: a 40 m straight takes some 200 s, the
# 70 s of long_standing some 350 s.
TIMEOUTS = {
    'ekf': {'odom': 180.0, 'phase': 240.0},
    'rtabmap': {'odom': 400.0, 'phase': 600.0},
}
SERVICE_TIMEOUT = 30.0
# The test samples the estimate and ground truth this often (s of sim time).
SAMPLE_PERIOD = 0.05

# rtabmap's databases, one per run, removed with the test process.
DATABASES = []

# One sample of the drive: stamp (s, the estimate's, else the clock's),
# driven (m of odometry), standing (in the route's first wait), and the
# poses (x, y, yaw) or None: the estimate (map -> base_footprint), ground
# truth at its stamp (world frame), the reference EKF at its stamp (its own
# map), and the newest ground truth (world frame).
Sample = namedtuple('Sample', 'stamp driven standing estimate truth reference latest_truth')
# One fix matched with ground truth: stamp (s, the fix's), driven, standing,
# and (east, north) in Gazebo's world frame of the fix and of the
# ground-truth gps antenna at its stamp.
GnssSample = namedtuple('GnssSample', 'stamp driven standing fix antenna')
# One /gps/filtered with a position matched with ground truth: stamp (s, the
# message's), driven, and its distance from ground-truth base_footprint (m).
FilteredSample = namedtuple('FilteredSample', 'stamp driven error')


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
    localization_arguments = {'backend': backend, 'use_sim_time': 'true',
                              'datum': datum(scenario)}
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
                                  'use_sim_time': 'true', 'datum': datum(scenario)}.items()),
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


def has_position(fix):
    return fix.status.status >= NavSatStatus.STATUS_FIX and \
        math.isfinite(fix.latitude) and math.isfinite(fix.longitude)


def in_map(pose, origin):
    """Return a world-frame (x, y, yaw) in a map whose origin is at origin (east, north)."""
    return pose[0] - origin[0], pose[1] - origin[1], pose[2]


def pose_errors(estimate, truth):
    """Return (position, heading) error of an estimate against the truth, both (x, y, yaw)."""
    return (math.hypot(estimate[0] - truth[0], estimate[1] - truth[1]),
            abs(angle_difference(estimate[2], truth[2])))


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
        cls.fixes_driven = []  # m of odometry when each fix arrived
        cls.robot_in_map = {topic: 0 for topic in set(ROBOT_IN_MAP.values())}
        # Sim time at which the test received the EKF's first GNSS position.
        cls.first_gnss = None
        # /gps/filtered: (driven, stamp, latitude, longitude) of every one,
        # those not yet matched with ground truth (driven, message), and the
        # matched (FilteredSample). Matched as they arrive, like /fix:
        # GroundTruth keeps only the last 1000 poses.
        cls.filtered_fixes = []
        cls.unmatched_filtered = deque()
        cls.filtered_samples = []
        # Messages for which ground truth at their stamp was missing:
        # {topic: count}.
        cls.without_truth = {'/fix': 0, '/gps/filtered': 0}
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
        cls.node.create_subscription(NavSatFix, '/fix', cls.on_fix, 10)
        # Fixes not yet matched with ground truth (driven, standing, fix),
        # and the matched (GnssSample).
        cls.unmatched_fixes = deque()
        cls.gnss_samples = []
        cls.node.create_subscription(Odometry, EKF_GNSS, cls.on_ekf_gnss, 10)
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
        cls.command = cls.node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        cls.from_ll = cls.node.create_client(FromLL, '/fromLL')
        cls.to_ll = cls.node.create_client(ToLL, '/toLL')
        cls.reference_to_ll = cls.node.create_client(ToLL, f'/{REFERENCE}/toLL')
        cls.map_data = cls.node.create_client(GetMap, '/rtabmap/rtabmap/get_map_data')
        # rtabmap's updates: (sim time, wall time, its node id).
        cls.rtabmap_updates = []
        cls.node.create_subscription(Info, RTABMAP_INFO, cls.on_rtabmap_info, 10)
        # The drive's samples (Sample), and the last sample's sim time.
        cls.samples = []
        cls.last_sample = -math.inf
        cls.standing = False
        # map's origin and the reference EKF's in Gazebo's world frame
        # (east, north), from their toLL (test_0, after the drive).
        cls.map_origin = None
        cls.reference_origin = None
        # Sim time when the robot started to drive.
        cls.drive_start = None
        # Sim time when the test first saw a publisher of /fix (the relay):
        # datum:=first_fix takes the first fix, which the test must receive
        # too (test_2).
        cls.fix_publisher_seen = None
        # The checked stretch (first and last stamp, s of sim time) and its
        # GNSS-level check (GnssLevel), from test_0.
        cls.checked_stretch = None
        cls.gnss_level = None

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
    def on_fix(cls, fix):
        cls.fixes.append(fix)
        cls.fixes_driven.append(cls.driven)
        cls.unmatched_fixes.append((cls.driven, cls.standing, fix))

    @classmethod
    def on_set_pose(cls, message):
        cls.set_poses.append((cls.driven, message))

    @classmethod
    def on_ekf_gnss(cls, _):
        if cls.first_gnss is None:
            cls.first_gnss = cls.node.get_clock().now().nanoseconds * 1e-9

    @classmethod
    def on_rtabmap_info(cls, message):
        cls.rtabmap_updates.append((cls.node.get_clock().now().nanoseconds * 1e-9,
                                    time.monotonic(), message.ref_id))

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
        cls.unmatched_filtered.append((cls.driven, message))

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
        message.drive.speed = float(speed)
        message.drive.steering_angle = float(steering)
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

    def latest_truth(self):
        pose = self.ground_truth.latest(MODEL)
        if pose is None:
            return None
        t = pose.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def estimate(self):
        """Return the estimated (stamp, x, y, yaw) of base_footprint in map, or None."""
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        t = transform.transform
        return (stamp_seconds(transform.header.stamp), t.translation.x, t.translation.y,
                yaw_of(t.rotation))

    def sample(self, backend):
        """Record the estimate, ground truth and the reference EKF, every SAMPLE_PERIOD."""
        now = self.now()
        if now - self.last_sample < SAMPLE_PERIOD:
            return
        type(self).last_sample = now
        self.match_with_ground_truth()
        estimate = self.estimate()
        stamp = estimate[0] if estimate is not None else now
        self.samples.append(Sample(
            stamp, self.driven, self.standing,
            estimate[1:] if estimate is not None else None,
            self.ground_truth_at(stamp) if estimate is not None else None,
            self.reference_at(stamp) if estimate is not None and backend == 'rtabmap' else None,
            self.latest_truth()))

    def run_phase(self, backend, phase):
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
            command = (phase_speed(phase), 0.0)
        else:
            done = lambda: turn_progress() >= phase[1]  # noqa: E731
            command = (phase_speed(phase), phase[2])

        def every():
            self.send(*command)
            self.sample(backend)

        return self.spin_until(done, TIMEOUTS[backend]['phase'], every)

    def match_with_ground_truth(self):
        """
        Match /fix and /gps/filtered received since the last call with ground truth.

        Each as soon as it is MATCH_DELAY old, while ground truth at its
        stamp is still in GroundTruth's history: /fix with the gps antenna
        (GnssSample), /gps/filtered with base_footprint (FilteredSample).
        """
        while self.unmatched_fixes:
            driven, standing, fix = self.unmatched_fixes[0]
            stamp = stamp_seconds(fix.header.stamp)
            if self.now() - stamp < MATCH_DELAY:
                break  # ground truth may not have arrived yet
            self.unmatched_fixes.popleft()
            if not has_position(fix):
                continue
            truth = self.ground_truth_at(stamp)
            if truth is None:
                self.without_truth['/fix'] += 1
                continue
            self.gnss_samples.append(GnssSample(
                stamp, driven, standing, lat_lon_to_enu(ORIGIN, fix.latitude, fix.longitude),
                (truth[0] + ANTENNA_AHEAD * math.cos(truth[2]),
                 truth[1] + ANTENNA_AHEAD * math.sin(truth[2]))))
        while self.unmatched_filtered:
            driven, message = self.unmatched_filtered[0]
            stamp = stamp_seconds(message.header.stamp)
            if self.now() - stamp < MATCH_DELAY:
                break
            self.unmatched_filtered.popleft()
            if not (math.isfinite(message.latitude) and math.isfinite(message.longitude)):
                continue  # checked in test_6
            truth = self.ground_truth_at(stamp)
            if truth is None:
                self.without_truth['/gps/filtered'] += 1
                continue
            east, north = lat_lon_to_enu(ORIGIN, message.latitude, message.longitude)
            self.filtered_samples.append(FilteredSample(
                stamp, driven, math.hypot(east - truth[0], north - truth[1])))

    def gnss_errors(self):
        """
        Return the (stamp, position error) of each matched fix.

        The receiver's own error: /fix against the ground-truth gps antenna.
        A distance, so the same in Gazebo's world frame and in map (a
        translation apart): it is computed in the world frame.
        """
        return [(sample.stamp, math.hypot(sample.fix[0] - sample.antenna[0],
                                          sample.fix[1] - sample.antenna[1]))
                for sample in self.gnss_samples]

    def report_gnss_error(self, run, checked_from):
        """Log the relay's GNSS error against the ground-truth antenna (for the record)."""
        # (driven, standing, east, north)
        errors = [(g.driven, g.standing, g.fix[0] - g.antenna[0], g.fix[1] - g.antenna[1])
                  for g in self.gnss_samples]
        if not errors:
            self.node.get_logger().info(f'{run}: no fix matched to ground truth')
            return
        size = [math.hypot(e[2], e[3]) for e in errors]
        self.node.get_logger().info(
            f'{run}: GNSS error of the {len(errors)} fixes matched to ground truth: mean '
            f'{np.mean(size):.2f} m, max {np.max(size):.2f} m')
        # Where the estimate is checked while driving: what an estimator
        # that followed the fixes would err by.
        checked = [math.hypot(e[2], e[3]) for e in errors if not e[1] and e[0] >= checked_from]
        if checked:
            self.node.get_logger().info(
                f'{run}: GNSS error of the {len(checked)} fixes from {checked_from:g} m driven '
                f'on: mean {np.mean(checked):.2f} m, max {np.max(checked):.2f} m')
        standing = [e for e in errors if e[1]]
        moments = [('first', errors[0])]
        if standing:
            moments.append(('last while standing', standing[-1]))
        moments += [(f'at {distance} m', next(e for e in errors if e[0] >= distance))
                    for distance in (10, 20, 30, 40) if errors[-1][0] >= distance]
        moments.append(('last', errors[-1]))
        self.node.get_logger().info(f'{run}: GNSS error (east, north): ' + '; '.join(
            f'{name} ({e[2]:+.2f}, {e[3]:+.2f}) m' for name, e in moments))

    def origin_of(self, client):
        """Return the (east, north) in Gazebo's world frame of the origin of client's map."""
        latitude, longitude = self.to_ll_call(0.0, 0.0, client)
        return lat_lon_to_enu(ORIGIN, latitude, longitude)

    def compared(self, backend, scenario):
        """Return the checked samples' (driven, stamp, standing, position and heading error)."""
        first_estimate = None if self.first_gnss is None else self.first_gnss + FUSED_AFTER
        errors = []
        for sample in self.samples:
            if sample.estimate is None or sample.truth is None:
                continue
            if checked_while_standing(backend, scenario):
                if first_estimate is None or sample.stamp < first_estimate:
                    continue
            elif sample.driven < check_from(backend, scenario):
                continue
            errors.append((sample.driven, sample.stamp, sample.standing) +
                          pose_errors(sample.estimate, in_map(sample.truth, self.map_origin)))
        return errors

    def log_errors_by_distance(self, run, name, rows):
        """Log the first (driven, position error, heading error) at round distances."""
        for distance in (0, 2, 5, 10, 15, 20, 25, 30, 35, 40, 45):
            at = [row for row in rows if row[0] >= distance]
            # rtabmap's estimate exists only once rtabmap_map is placed.
            if at and at[0][0] < distance + 1.0:
                self.node.get_logger().info(
                    f'{run}{name}: at {at[0][0]:.1f} m: position error {at[0][1]:.2f} m, '
                    f'heading error {math.degrees(at[0][2]):.1f} deg')

    def report_standing(self, run, backend):
        """Log the estimate while the robot stood, before and after the first GNSS position."""
        standing = [s for s in self.samples if s.standing and s.estimate is not None and
                    s.truth is not None]
        if not standing:
            self.node.get_logger().info(f'{run}: no estimate while standing')
            return
        first = standing[0]
        position, heading = pose_errors(first.estimate, in_map(first.truth, self.map_origin))
        self.node.get_logger().info(
            f'{run}: first estimate at {first.stamp:.2f} s (sim), standing: position error '
            f'{position:.2f} m, heading error {math.degrees(heading):.1f} deg; the EKF\'s first '
            f'GNSS position received at '
            f'{"(never)" if self.first_gnss is None else f"{self.first_gnss:.2f} s"}')
        if self.first_gnss is not None:
            after = [pose_errors(s.estimate, in_map(s.truth, self.map_origin))
                     for s in standing if s.stamp >= self.first_gnss + FUSED_AFTER]
            if after:
                self.node.get_logger().info(
                    f'{run}: standing after the first GNSS position ({len(after)} samples): '
                    f'worst position {max(e[0] for e in after):.2f} m, worst heading '
                    f'{math.degrees(max(e[1] for e in after)):.1f} deg')

    def report_rtabmap_rate(self, run, sim_start, wall_start):
        """Log how often rtabmap updated its map during the route, and the machine's load."""
        updates = [u for u in self.rtabmap_updates if u[0] >= sim_start]
        sim, wall = self.now() - sim_start, time.monotonic() - wall_start
        self.node.get_logger().info(
            f'{run}: rtabmap updated its map {len(updates)} times during the route '
            f'({len(updates) / max(sim, 1e-9):.2f} per s of sim time, '
            f'{len(updates) / max(wall, 1e-9):.2f} per s of wall time), last node '
            f'{updates[-1][2] if updates else "(none)"}; load average '
            f'{" ".join(Path("/proc/loadavg").read_text().split()[:3])}')

    def test_0_the_estimate_follows_ground_truth(self, backend, scenario):
        run = f'{backend}/{scenario}'
        wall_start = time.monotonic()
        self.node.get_logger().info(
            f'{run}: load average at the start '
            f'{" ".join(Path("/proc/loadavg").read_text().split()[:3])}')

        def watch_fix_publisher():
            if self.fix_publisher_seen is None and self.node.count_publishers('/fix') > 0:
                type(self).fix_publisher_seen = self.now()

        self.assertTrue(self.spin_until(lambda: self.odom is not None and self.now() > 0.0,
                                        TIMEOUTS[backend]['odom'], watch_fix_publisher),
                        'no /odom or no /clock')
        self.assertTrue(self.spin_until(lambda: self.ground_truth.latest(MODEL) is not None,
                                        30.0), 'no ground truth')
        wall_route, sim_route = time.monotonic(), self.now()
        route = SCENARIOS[scenario]['route']
        try:
            for index, phase in enumerate(route):
                type(self).standing = index == 0 and phase[0] == 'wait'
                if phase[0] != 'wait' and self.drive_start is None:
                    type(self).drive_start = self.now()
                truth_before = self.ground_truth.latest(MODEL).transform
                driven_before, yaw_before = self.driven, self.odom_yaw()
                completed = self.run_phase(backend, phase)
                truth_after = self.ground_truth.latest(MODEL).transform
                # Odometry against ground truth per phase, for the record:
                # the odometry's path length, ground truth's start-to-end
                # distance (a chord in a turn).
                truth_moved = math.hypot(truth_after.translation.x - truth_before.translation.x,
                                         truth_after.translation.y - truth_before.translation.y)
                truth_turned = angle_difference(yaw_of(truth_after.rotation),
                                                yaw_of(truth_before.rotation))
                odom_turned = angle_difference(self.odom_yaw(), yaw_before)
                self.node.get_logger().info(
                    f'{run}: {phase} completed={completed}: odometry '
                    f'{self.driven - driven_before:.2f} m, {math.degrees(odom_turned):+.1f} deg; '
                    f'ground truth {truth_moved:.2f} m apart, '
                    f'{math.degrees(truth_turned):+.1f} deg')
                self.assertTrue(completed, f'{run}: phase {phase} did not complete')
        finally:
            type(self).standing = False
            # Stop, and match what arrived up to the route's end with ground
            # truth once it is MATCH_DELAY old.
            route_end = self.now()
            self.spin_until(lambda: self.now() >= route_end + MATCH_DELAY + 0.1, 30.0,
                            lambda: self.send(0.0, 0.0))
            self.match_with_ground_truth()
        self.node.get_logger().info(
            f'{run}: wall time {time.monotonic() - wall_start:.0f} s to the end of the route '
            f'({time.monotonic() - wall_route:.0f} s for its {self.now() - sim_route:.0f} s of '
            f'sim time)')
        if backend == 'rtabmap':
            self.report_rtabmap_rate(run, sim_route, wall_route)

        type(self).map_origin = self.origin_of(self.to_ll)
        if backend == 'rtabmap':
            type(self).reference_origin = self.origin_of(self.reference_to_ll)
        self.node.get_logger().info(
            f'{run}: map\'s origin at ({self.map_origin[0]:.3f}, {self.map_origin[1]:.3f}) in '
            f'Gazebo\'s world frame')

        self.report_gnss_error(run, check_from(backend, scenario))
        self.report_standing(run, backend)
        rows = [(s.driven,) + pose_errors(s.estimate, in_map(s.truth, self.map_origin))
                for s in self.samples if s.estimate is not None and s.truth is not None]
        self.log_errors_by_distance(run, '', rows)
        if backend == 'rtabmap':
            reference = [(s.driven,) + pose_errors(s.reference,
                                                   in_map(s.truth, self.reference_origin))
                         for s in self.samples if s.reference is not None and
                         s.truth is not None]
            self.log_errors_by_distance(run, ' (reference EKF)', reference)
            placed = self.first_seen.get(('/tf_static', 'map', 'rtabmap_map'))
            self.node.get_logger().info(
                f'{run}: map -> rtabmap_map placed after '
                f'{"(never)" if placed is None else f"{placed:.1f} m"}; checked from '
                f'{check_from(backend, scenario):g} m')
            after_placement = [row for row in rows if placed is not None and row[0] >= placed]
            if after_placement:
                self.node.get_logger().info(
                    f'{run}: from the placement on (not checked before '
                    f'{check_from(backend, scenario):g} m): worst position '
                    f'{max(row[1] for row in after_placement):.2f} m, worst heading '
                    f'{math.degrees(max(row[2] for row in after_placement)):.1f} deg')

        errors = self.compared(backend, scenario)
        self.assertTrue(errors, f'{run}: no estimate compared with ground truth')
        if checked_while_standing(backend, scenario):
            # From the first estimate on, not from the first driven metre.
            self.assertTrue(errors[0][2], f'{run}: the first estimate compared at '
                                          f'{errors[0][0]:.1f} m driven, not while standing')
            self.assertGreater(len([e for e in errors if e[2]]), 10,
                               f'{run}: too few estimates compared while standing')
            # The pose in map before the first GNSS position (not checked,
            # pilsbot/pilsbot_navigation#21) lasts at most UNFUSED_WINDOW.
            first_pose = next(s.stamp for s in self.samples if s.estimate is not None)
            self.assertLessEqual(errors[0][1] - first_pose, UNFUSED_WINDOW,
                                 f'{run}: a pose in map from {first_pose:.2f} s, checked only '
                                 f'from {errors[0][1]:.2f} s')
        else:
            # An estimate from where it is checked on: none until later
            # would leave the first metres unchecked.
            self.assertLess(errors[0][0], check_from(backend, scenario) + 1.0,
                            f'{run}: the first estimate compared at {errors[0][0]:.1f} m driven')
        worst_position = max(errors, key=lambda entry: entry[3])
        worst_heading = max(errors, key=lambda entry: entry[4])
        standing = [e for e in errors if e[2]]
        checked = 'the first estimate' if checked_while_standing(backend, scenario) else \
            f'{check_from(backend, scenario):g} m'
        self.node.get_logger().info(
            f'{run}: {len(errors)} samples ({len(standing)} standing) from {checked} '
            f'to {errors[-1][0]:.1f} m: worst position {worst_position[3]:.2f} m at '
            f'{worst_position[0]:.1f} m, worst heading {math.degrees(worst_heading[4]):.1f} '
            f'deg at {worst_heading[0]:.1f} m; mean position '
            f'{np.mean([entry[3] for entry in errors]):.2f} m; final {errors[-1][3]:.2f} m / '
            f'{math.degrees(errors[-1][4]):.1f} deg')
        # GNSS level (M8): against the receiver's worst error over the same
        # stretch, by stamp (sim time).
        type(self).checked_stretch = (errors[0][1], errors[-1][1])
        gnss_errors = self.gnss_errors()
        gnss = over_stretch(gnss_errors, *self.checked_stretch)
        self.assertTrue(gnss, f'{run}: no fix matched to ground truth over the checked stretch')
        # The limit from the whole stretch: no fix left out.
        covered = coverage([stamp for stamp, _ in gnss_errors], *self.checked_stretch)
        self.node.get_logger().info(
            f'{run}: /fix over the checked stretch ({self.checked_stretch[0]:.2f} to '
            f'{self.checked_stretch[1]:.2f} s): {covered.count} matched, '
            f'{covered.rate:.2f} per s, largest gap {covered.largest_gap:.2f} s; '
            f'{self.without_truth["/fix"]} fixes of the run without ground truth')
        self.assertLessEqual(covered.largest_gap, FIX_MAX_GAP,
                             f'{run}: /fix compared over the checked stretch with a gap of '
                             f'{covered.largest_gap:.2f} s')
        level = gnss_level(worst_position[3], worst_heading[4], gnss)
        type(self).gnss_level = level
        self.node.get_logger().info(f'{run}: GNSS level (M8): {level.describe()}: '
                                    f'{"pass" if level.passed else "FAIL"}')
        self.assertTrue(level.passed,
                        f'{run}: not GNSS level (M8): {level.describe()}; worst position at '
                        f'{worst_position[0]:.1f} m driven, worst heading at '
                        f'{worst_heading[0]:.1f} m driven')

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

    def to_ll_call(self, x, y, client=None):
        request = ToLL.Request()
        request.map_point.x = x
        request.map_point.y = y
        point = self.call(client or self.to_ll, request).ll_point
        return point.latitude, point.longitude

    def datum(self, scenario):
        """Return the (latitude, longitude) map's origin must be at."""
        if datum(scenario) == 'site':
            return ORIGIN
        # The first fix the test received, which must be the relay's first:
        # stamped within the relay's period (1 Hz) of the sim's start, so
        # none came before it. Had the test's subscription matched the relay
        # only later, it would compare with a later fix than the datum's.
        first = next((fix for fix in self.fixes if has_position(fix)), None)
        self.assertIsNotNone(first, 'no /fix with a position')
        self.assertLess(stamp_seconds(self.fixes[0].header.stamp), FIX_PERIOD,
                        f'the test\'s first /fix is stamped '
                        f'{stamp_seconds(self.fixes[0].header.stamp):.2f} s: it may have missed '
                        f'the relay\'s first, the datum')
        seen = self.fix_publisher_seen
        self.node.get_logger().info(
            f'{scenario}: the test saw /fix\'s publisher at '
            f'{"(never)" if seen is None else f"{seen:.2f} s"}'
            f' (sim; 0: before /clock); its first fix with a position is stamped '
            f'{stamp_seconds(first.header.stamp):.2f} s, the first of all '
            f'{stamp_seconds(self.fixes[0].header.stamp):.2f} s')
        return first.latitude, first.longitude

    def test_2_maps_origin_is_at_the_datum(self, backend, scenario):
        expected = self.datum(scenario)
        x, y = self.from_ll_call(*expected)
        self.assertLess(math.hypot(x, y), 0.01, f'fromLL({expected}) = ({x:.4f}, {y:.4f})')
        latitude, longitude = self.to_ll_call(0.0, 0.0)
        east, north = lat_lon_to_enu(expected, latitude, longitude)
        self.assertLess(math.hypot(east, north), ROUND_TRIP_TOLERANCE,
                        f'toLL(0, 0) = ({latitude:.9f}, {longitude:.9f}), not the datum '
                        f'{expected}: ({east:.4f}, {north:.4f}) m off')
        if datum(scenario) == 'first_fix':
            # The first fix, where the robot stood: the spawn point's
            # antenna within the GNSS error, far from the site origin.
            spawn = SCENARIOS[scenario]['spawn']
            yaw = float(spawn['yaw'])
            antenna = (float(spawn['x']) + ANTENNA_AHEAD * math.cos(yaw),
                       float(spawn['y']) + ANTENNA_AHEAD * math.sin(yaw))
            east, north = lat_lon_to_enu(ORIGIN, *expected)
            self.node.get_logger().info(
                f'{backend}/{scenario}: datum (first fix) at ({east:.2f}, {north:.2f}) in '
                f'Gazebo\'s world frame; the spawn point\'s antenna at ({antenna[0]:.2f}, '
                f'{antenna[1]:.2f})')
            self.assertLess(math.hypot(east - antenna[0], north - antenna[1]),
                            FIX_NEAR_ANTENNA)
            self.assertGreater(math.hypot(east, north), 2 * FIX_NEAR_ANTENNA)

    def test_3_from_ll_is_east_north_within_10_cm_at_100_m(self, backend, scenario):
        origin = self.datum(scenario)
        for east, north in [(100.0, 0.0), (0.0, 100.0), (-70.7, -70.7)]:
            x, y = self.from_ll_call(*enu_to_lat_lon(origin, east, north))
            self.node.get_logger().info(f'fromLL of ENU ({east}, {north}) from the datum: '
                                        f'({x:.3f}, {y:.3f})')
            self.assertLess(math.hypot(x - east, y - north), FROM_LL_TOLERANCE,
                            f'fromLL of ENU ({east}, {north}) = ({x:.3f}, {y:.3f})')

    def test_4_to_ll_and_back_within_a_millimetre(self, backend, scenario):
        spawn = SCENARIOS[scenario]['spawn']
        for x, y in [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0),
                     (float(spawn['x']), float(spawn['y'])), (500.0, 500.0)]:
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
        # /gps/filtered is the estimate as latitude/longitude, against
        # ground-truth base_footprint: GNSS level (M8) over test_0's checked
        # stretch, its limit from the fixes over that stretch. (Under rtabmap
        # navsat_transform publishes one without a position, NaN, before
        # rtabmap_map is placed.)
        self.assertIsNotNone(self.gnss_level, 'no GNSS-level limit (test_0)')
        for driven, _, latitude, longitude in self.filtered_fixes:
            if not (math.isfinite(latitude) and math.isfinite(longitude)):
                self.assertEqual(backend, 'rtabmap', '/gps/filtered without a position')
                self.assertLess(driven, MIN_TRACK, '/gps/filtered without a position')
        # Matched with ground truth as they arrived (match_with_ground_truth),
        # over the whole stretch: standing included with start_heading.
        start, end = self.checked_stretch
        compared = [s for s in self.filtered_samples if start <= s.stamp <= end]
        covered = coverage([s.stamp for s in compared], start, end)
        run = f'{backend}/{scenario}'
        self.node.get_logger().info(
            f'{run}: /gps/filtered over the checked stretch ({start:.2f} to {end:.2f} s): '
            f'{covered.count} compared ({covered.rate:.1f} per s), largest gap '
            f'{covered.largest_gap:.2f} s, the first at '
            f'{compared[0].stamp if compared else math.nan:.2f} s; '
            f'{self.without_truth["/gps/filtered"]} of the run without ground truth')
        self.assertTrue(compared, 'no /gps/filtered compared with ground truth')
        self.assertLessEqual(covered.largest_gap, FILTERED_MAX_GAP,
                             f'{run}: /gps/filtered compared over the checked stretch with a gap '
                             f'of {covered.largest_gap:.2f} s')
        self.assertGreaterEqual(covered.rate, FILTERED_MIN_RATE,
                                f'{run}: /gps/filtered compared {covered.rate:.1f} times per s')
        worst = max(compared, key=lambda sample: sample.error)
        standing = [s for s in compared if s.driven < 0.1]
        self.node.get_logger().info(
            f'{run}: /gps/filtered worst {worst.error:.2f} m at {worst.driven:.1f} m driven '
            f'({len(standing)} compared before the robot moved); limit '
            f'{self.gnss_level.limit:.2f} m')
        self.assertLessEqual(worst.error, self.gnss_level.limit,
                             f'/gps/filtered {worst.error:.2f} m off at {worst.driven:.1f} m '
                             f'driven, not GNSS level (M8): {self.gnss_level.describe()}')

    def test_7_rtabmap_map_is_placed_at_rtabmaps_gnss_origin(self, backend, scenario):
        if backend != 'rtabmap':
            self.skipTest('backend:=rtabmap only')
        self.assertIsNotNone(self.map_origin, 'no map origin (test_0)')
        self.assertTrue(self.static_offsets, 'no map -> rtabmap_map')
        topics = {topic for topic, _, _ in self.static_offsets}
        self.assertEqual(topics, {'/tf_static'})
        # Placed once rtabmap's fixes span min_track (it gets fixes only once
        # the robot has moved), not before: no estimate while standing.
        placed_at = self.first_seen[('/tf_static', 'map', 'rtabmap_map')]
        self.assertGreaterEqual(placed_at, MIN_TRACK - 0.1,
                                f'map -> rtabmap_map after {placed_at:.1f} m')
        standing = [s for s in self.samples if s.standing]
        self.assertTrue(standing, 'no sample while standing')
        self.assertEqual([s.stamp for s in standing if s.estimate is not None], [],
                         'an estimate in map while the robot stood')
        # fromLL of rtabmap's GNSS origin (agreed after the spike), yaw 0:
        # asked here of rtabmap and navsat_transform directly. rtabmap gets
        # /fix only once the robot has moved (gnss_motion_gate,
        # pilsbot/pilsbot_navigation#19), so every fix in its graph, the
        # origin's included, is from the drive: node 1, made while the
        # robot stood, has none (or, made after the drive started, one from
        # the drive). The origin follows from the priors (rtabmap_origin.py).
        request = GetMap.Request()
        request.global_map = True
        request.optimized = False
        request.graph_only = True
        data = self.call(self.map_data, request).data
        nodes = {node.id: node for node in data.nodes}
        self.assertIn(1, nodes)
        stamps = sorted(node.data.gps.stamp for node in nodes.values() if has_fix(node))
        self.assertTrue(stamps, 'no node has a fix')
        origin = gnss_origin(data)
        self.assertIsNotNone(origin, 'no GNSS prior in rtabmap\'s graph')
        # The origin is a fix on /fix (within origin_of's millimetres),
        # received after the robot started to drive.
        received = [(driven, fix) for driven, fix in zip(self.fixes_driven, self.fixes)
                    if has_position(fix) and math.hypot(*lat_lon_to_enu(
                        (origin.latitude, origin.longitude), fix.latitude, fix.longitude)) <
                    0.01]
        node_1 = (f'node 1 has a fix taken at {nodes[1].data.gps.stamp:.1f} s'
                  if has_fix(nodes[1]) else 'node 1 has no fix')
        origin_fix = (f'the fix taken at {stamp_seconds(received[0][1].header.stamp):.1f} s, '
                      f'received at {received[0][0]:.2f} m driven' if received else
                      'no fix on /fix')
        self.node.get_logger().info(
            f'{scenario}: {node_1}; the robot started to drive at {self.drive_start:.1f} s; '
            f'{len(stamps)} nodes with a fix, the first taken at {stamps[0]:.1f} s '
            f'({stamps[0] - self.drive_start:+.1f} s); rtabmap\'s GNSS origin is {origin_fix} '
            f'(found from node {origin.node_id}\'s prior)')
        self.assertGreaterEqual(stamps[0], self.drive_start,
                                'rtabmap has a fix from before the robot started to drive')
        self.assertTrue(received, 'rtabmap\'s GNSS origin is no fix on /fix')
        self.assertGreaterEqual(stamp_seconds(received[0][1].header.stamp), self.drive_start)
        expected = self.from_ll_call(origin.latitude, origin.longitude)
        offset = self.static_offsets[-1][2]
        self.node.get_logger().info(
            f'{scenario}: map -> rtabmap_map ({offset.translation.x:.3f}, '
            f'{offset.translation.y:.3f}) after {placed_at:.1f} m; fromLL of rtabmap\'s GNSS '
            f'origin ({expected[0]:.3f}, {expected[1]:.3f})')
        self.assertLess(math.hypot(offset.translation.x - expected[0],
                                   offset.translation.y - expected[1]), 0.01)
        self.assertEqual((offset.rotation.x, offset.rotation.y, offset.rotation.z,
                          offset.rotation.w), (0.0, 0.0, 0.0, 1.0))

    def test_8_rtabmap_and_the_ekf_beside_it_agree(self, backend, scenario):
        if backend != 'rtabmap':
            self.skipTest('backend:=rtabmap only (the reference EKF runs beside it)')
        run = f'{backend}/{scenario}'
        self.assertIsNotNone(self.reference_origin, 'no reference map origin (test_0)')
        # The reference's map onto map: the same datum argument, but each
        # took its own first fix with datum:=first_fix.
        shift = (self.reference_origin[0] - self.map_origin[0],
                 self.reference_origin[1] - self.map_origin[1])
        if datum(scenario) == 'site':
            self.assertLess(math.hypot(*shift), ROUND_TRIP_TOLERANCE)
        self.node.get_logger().info(f'{run}: the reference EKF\'s map at ({shift[0]:.3f}, '
                                    f'{shift[1]:.3f}) in map')
        # From AGREEMENT_FROM, or from the reference's reset if later.
        start = max([AGREEMENT_FROM] + [driven for driven, _ in self.reference_resets])
        agreement = [(s.driven,) + pose_errors(
                         s.estimate, (s.reference[0] + shift[0], s.reference[1] + shift[1],
                                      s.reference[2]))
                     for s in self.samples
                     if s.estimate is not None and s.reference is not None and
                     s.driven >= start and self.reference_resets]
        self.assertTrue(agreement, f'{run}: no reference EKF estimate matched rtabmap\'s '
                        f'from {start:.1f} m')
        positions = [entry[1] for entry in agreement]
        worst_position = max(agreement, key=lambda entry: entry[1])
        worst_heading = max(agreement, key=lambda entry: entry[2])
        reference = [pose_errors(s.reference, in_map(s.truth, self.reference_origin))
                     for s in self.samples if s.reference is not None and s.truth is not None and
                     s.driven >= AGREEMENT_FROM]
        self.node.get_logger().info(
            f'{run}: rtabmap - reference EKF from {agreement[0][0]:.1f} m '
            f'({len(agreement)} samples): position mean {np.mean(positions):.2f} m, max '
            f'{worst_position[1]:.2f} m at {worst_position[0]:.1f} m; heading max '
            f'{math.degrees(worst_heading[2]):.1f} deg at {worst_heading[0]:.1f} m. '
            f'Reference EKF - ground truth: worst '
            f'{max((entry[0] for entry in reference), default=math.nan):.2f} m, '
            f'{math.degrees(max((entry[1] for entry in reference), default=math.nan)):.1f} deg')
        self.assertLess(agreement[0][0], start + 1.0,
                        f'{run}: compared only from {agreement[0][0]:.1f} m')
        self.assertGreaterEqual(agreement[-1][0] - agreement[0][0], AGREEMENT_SPAN,
                                f'{run}: compared over {agreement[0][0]:.1f} to '
                                f'{agreement[-1][0]:.1f} m only')
        self.assertLessEqual(worst_position[1], AGREEMENT_POSITION,
                             f'{run}: rtabmap and the EKF {worst_position[1]:.2f} m apart at '
                             f'{worst_position[0]:.1f} m driven')
        self.assertLessEqual(worst_heading[2], AGREEMENT_HEADING,
                             f'{run}: rtabmap and the EKF '
                             f'{math.degrees(worst_heading[2]):.1f} deg apart at '
                             f'{worst_heading[0]:.1f} m driven')

    def test_9_the_route_stays_on_the_streets(self, backend, scenario):
        # Ground truth: no part of the robot beyond the free area
        # (localization_scenarios.STREETS), which is clear of the world's
        # objects.
        truths = [(s.driven, s.latest_truth) for s in self.samples if s.latest_truth is not None]
        self.assertGreater(len(truths), 100, 'too few ground-truth samples')
        driven, worst = min(truths, key=lambda entry: free_area_margin(*entry[1][:2]))
        margin = free_area_margin(*worst[:2])
        self.node.get_logger().info(
            f'{backend}/{scenario}: closest to the streets\' edges after {driven:.1f} m, '
            f'base_footprint at ({worst[0]:.2f}, {worst[1]:.2f}): {margin:.2f} m to spare')
        self.assertGreaterEqual(margin, 0.0, f'base_footprint at ({worst[0]:.2f}, '
                                             f'{worst[1]:.2f}) after {driven:.1f} m: the robot '
                                             'reaches beyond the street')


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
