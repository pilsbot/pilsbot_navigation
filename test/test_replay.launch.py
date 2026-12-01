# Replay test: replay.launch.py on a bag recorded in the sim, once per scenario.
#
# The bag (test/data/replay_citysim_block, recorded with
# test/replay_fixture/record_fixture.launch.py) is a drive in citysim_block
# with every topic of pilsbot_bringup's recording.yaml while
# localization.launch.py backend:=ekf ran: /odom, /fix, /imu/data, /tf with
# the controller's odom -> base_footprint and the EKF's map -> odom,
# /tf_static, /joint_states, /robot_description, the localisation's
# /gps/filtered and /odometry/global, and the ground truth
# (/ground_truth/pilsbot, Gazebo's pose of the robot stamped with the sim
# clock on arrival). The route: spawned heading west (the filter starts at
# heading 0: its saddle point), 10 s standing, 27 m west, a 90 deg left turn
# (steering set at standstill: pilsbot/pilsbot_simulation#22), 10 m south;
# about 50 m of odometry.
#
# Scenarios:
# - new_bag: the bag as recorded (a new bag: with the IMU and the
#   localisation's output).
# - old_bag: a copy as an old bag looks after convert_legacy_bag (Foxy):
#   no /imu/data, no localisation topics, no map -> odom, a /tf_static from
#   an older URDF (no gps, no imu_link, front_camera_link elsewhere) with a
#   frame the current URDF does not have (legacy_mount).
#
# Each scenario replays the bag and checks: the estimate (map ->
# base_footprint) against the recorded ground truth within the tolerances
# agreed after the M3 spike (heading <= 10 deg, position <= 6 m from 25 m
# driven on; pilsbot/pilsbot_navigation#8), the heading initialiser's one
# reset, exactly one publisher of map -> odom (none of the bag's reach /tf),
# /odometry/global and /gps/filtered from the replay's own nodes only, the
# replayed /odometry/global against the one recorded live (new_bag: within
# 1 m and 3 deg), the current URDF's frames, the player's /clock, what the
# player plays, and that it ends with the bag.
#
# No Gazebo: it needs robot_localization, robot_state_publisher and
# pilsbot_description (xacro), and takes about two minutes per scenario.
import bisect
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
import tf2_ros
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import launch_file, NothingLeftBehind, \
    partition_actions  # noqa: E402, I100

FIXTURE = Path(__file__).resolve().parent / 'data' / 'replay_citysim_block'
GROUND_TRUTH = '/ground_truth/pilsbot'

HEADING_TOLERANCE = math.radians(10.0)
POSITION_TOLERANCE = 6.0
# The heading initialiser resets the EKF after 20 m.
CHECK_FROM = 25.0
# The route is about 50 m; the replay must cover it.
ROUTE_LENGTH = 45.0

# The old bag's /tf_static: an older URDF's frames.
OLD_FRONT_CAMERA_X = 9.9
LEGACY_FRAME = 'legacy_mount'

SCENARIOS = {
    'new_bag': {'imu': True, 'localization_in_bag': True},
    'old_bag': {'imu': False, 'localization_in_bag': False},
}

# The replayed estimate against the one the localisation published live
# while the test bag was recorded (/odometry/global, at the same stamps):
# the same EKF on the same data, only the timing of the callbacks differs.
LIVE_POSITION_TOLERANCE = 1.0
LIVE_HEADING_TOLERANCE = math.radians(3.0)
END_MARGIN = 100_000_000  # ns

# Wall-clock limits: the bag is 83 s long and plays at its own rate.
START_TIMEOUT = 60.0
PLAYBACK_TIMEOUT = 240.0
SERVICE_TIMEOUT = 30.0

PLAYER = '/rosbag2_player'

_old_bag_directory = None


def replay_unavailable():
    for package in ['robot_localization', 'robot_state_publisher', 'pilsbot_description',
                    'xacro']:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            return f'{package} is not installed'
    return None


# --- Reading and writing bags ------------------------------------------------------

def read_messages(path, topics):
    """
    Read a bag's messages of the given topics and the time of its last message.

    Returns [(topic, receive time ns, message)] in bag order, and the
    receive time of the bag's last message of any topic.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    messages = []
    last = 0
    while reader.has_next():
        topic, data, t = reader.read_next()
        last = max(last, t)
        if topic in topics:
            messages.append((topic, t, deserialize_message(data, get_message(types[topic]))))
    return messages, last


def old_transforms(topic, message):
    """Turn /tf and /tf_static into an old bag's: no map -> odom, an older URDF's frames."""
    kept = []
    for transform in message.transforms:
        pair = (transform.header.frame_id, transform.child_frame_id)
        if pair == ('map', 'odom'):
            continue
        if topic == '/tf_static':
            if transform.child_frame_id in ('gps', 'imu_link'):
                continue
            if transform.child_frame_id == 'front_camera_link':
                transform.transform.translation.x = OLD_FRONT_CAMERA_X
        kept.append(transform)
    if topic == '/tf_static':
        legacy = TransformStamped()
        legacy.header.stamp = message.transforms[0].header.stamp
        legacy.header.frame_id = 'base_link'
        legacy.child_frame_id = LEGACY_FRAME
        legacy.transform.translation.z = 0.7
        legacy.transform.rotation.w = 1.0
        kept.append(legacy)
    return TFMessage(transforms=kept)


def write_old_bag(output):
    """Copy the fixture as an old bag (see the header) into output."""
    dropped = {'/imu/data', '/gps/filtered', '/odometry/global'}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(FIXTURE), storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(output), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for topic in reader.get_all_topics_and_types():
        if topic.name not in dropped:
            writer.create_topic(topic)
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic in dropped:
            continue
        if topic in ('/tf', '/tf_static'):
            message = old_transforms(topic, deserialize_message(data, TFMessage))
            if not message.transforms:
                continue
            data = serialize_message(message)
        elif topic == '/robot_description':
            old = deserialize_message(data, String)
            old.data = old.data.replace('<link name="gps"/>', '') \
                .replace('<link name="imu_link"/>', '')
            data = serialize_message(old)
        writer.write(topic, data, t)
    del writer


def scenario_bag(scenario):
    global _old_bag_directory
    if scenario == 'new_bag':
        return FIXTURE
    if _old_bag_directory is None:
        _old_bag_directory = tempfile.TemporaryDirectory(prefix='pilsbot_old_bag_')
        write_old_bag(Path(_old_bag_directory.name) / 'old_bag')
    return Path(_old_bag_directory.name) / 'old_bag'


@launch_testing.parametrize('scenario', list(SCENARIOS))
@unittest.skipIf(replay_unavailable() is not None, replay_unavailable())
@pytest.mark.launch_test
def generate_test_description(scenario):
    return LaunchDescription(partition_actions() + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'replay.launch.py'))),
            launch_arguments={'bag': str(scenario_bag(scenario)),
                              'foxglove': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ]), {'scenario': scenario}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class Recorded:
    """
    What the scenario's bag holds, and what the localisation estimated live.

    Ground truth, odometry distance and map -> odom from the scenario's bag;
    the estimate the localisation published live in the sim from the test
    bag (its /odometry/global).
    """

    def __init__(self, path):
        messages, self.end_ns = read_messages(path, {GROUND_TRUTH, '/odom', '/tf'})
        # Ground truth: stamped on arrival in the sim (its stamp is the sim
        # time it arrived at the driver), sorted by stamp.
        self.truth = sorted(
            (stamp_ns(m.header.stamp), m.pose.position.x, m.pose.position.y,
             yaw_of(m.pose.orientation))
            for topic, _, m in messages if topic == GROUND_TRUTH)
        self.truth_stamps = [entry[0] for entry in self.truth]
        odometry = sorted((stamp_ns(m.header.stamp), m.pose.pose.position.x,
                           m.pose.pose.position.y)
                          for topic, _, m in messages if topic == '/odom')
        self.driven_stamps, self.driven = [], []
        total, last = 0.0, None
        for stamp, x, y in odometry:
            if last is not None:
                total += math.hypot(x - last[0], y - last[1])
            last = (x, y)
            self.driven_stamps.append(stamp)
            self.driven.append(total)
        # The recording's own map -> odom: (stamp, x, y) of each.
        self.map_to_odom = {
            (stamp_ns(t.header.stamp), t.transform.translation.x, t.transform.translation.y)
            for topic, _, m in messages if topic == '/tf' for t in m.transforms
            if (t.header.frame_id, t.child_frame_id) == ('map', 'odom')}
        live, _ = read_messages(FIXTURE, {'/odometry/global'})
        self.live = sorted((stamp_ns(m.header.stamp), m.pose.pose.position.x,
                            m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
                           for _, _, m in live)
        self.live_stamps = [entry[0] for entry in self.live]

    @staticmethod
    def interpolate(stamps, poses, ns):
        """Return (x, y, yaw) interpolated at ns, or None outside or in a gap."""
        i = bisect.bisect_left(stamps, ns)
        if i < len(poses) and stamps[i] == ns:
            return poses[i][1:]
        if i == 0 or i >= len(poses):
            return None
        (t0, x0, y0, a0), (t1, x1, y1, a1) = poses[i - 1], poses[i]
        if t1 - t0 > 0.2e9:
            return None
        f = (ns - t0) / (t1 - t0)
        return (x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * angle_difference(a1, a0))

    def truth_at(self, ns):
        """Return the ground truth (x, y, yaw) at ns, or None outside the bag."""
        return self.interpolate(self.truth_stamps, self.truth, ns)

    def live_at(self, ns):
        """Return the live estimate (x, y, yaw) at ns (the EKF at 30 Hz), or None."""
        return self.interpolate(self.live_stamps, self.live, ns)

    def driven_at(self, ns):
        i = bisect.bisect_right(self.driven_stamps, ns)
        return self.driven[i - 1] if i else 0.0


class TestReplay(unittest.TestCase):
    """Runs in name order: the playback first, then what it left."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'replay_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer, cls.node)
        cls.clock_ns = 0
        cls.set_poses = []
        cls.global_odometry = []  # (stamp ns, x, y, yaw)
        cls.filtered_fixes = 0
        cls.map_to_odom = []
        cls.links = {'/tf': set(), '/tf_static': set()}
        cls.publishers = None  # sampled during playback
        cls.estimates = []  # (driven, position error, heading error, stamp ns)
        cls._recorded = None  # the class lives on from scenario to scenario
        # The player publishes /clock best effort (rclcpp's ClockQoS).
        cls.node.create_subscription(
            Clock, '/clock', cls.on_clock,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        cls.node.create_subscription(TFMessage, '/tf', lambda m: cls.on_tf('/tf', m), 100)
        cls.node.create_subscription(
            TFMessage, '/tf_static', lambda m: cls.on_tf('/tf_static', m),
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.node.create_subscription(PoseWithCovarianceStamped, '/set_pose',
                                     cls.set_poses.append, 10)
        cls.node.create_subscription(Odometry, '/odometry/global', cls.on_global_odometry, 10)
        cls.node.create_subscription(NavSatFix, '/gps/filtered', cls.on_filtered_fix, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_clock(cls, message):
        cls.clock_ns = stamp_ns(message.clock)

    @classmethod
    def on_tf(cls, topic, message):
        for t in message.transforms:
            parent = t.header.frame_id.lstrip('/')
            child = t.child_frame_id.lstrip('/')
            if 'map' in (parent, child) or child == 'odom':
                cls.links[topic].add((parent, child))
            if (parent, child) == ('map', 'odom'):
                cls.map_to_odom.append((stamp_ns(t.header.stamp), t.transform.translation.x,
                                        t.transform.translation.y))

    @classmethod
    def on_global_odometry(cls, message):
        pose = message.pose.pose
        cls.global_odometry.append((stamp_ns(message.header.stamp), pose.position.x,
                                    pose.position.y, yaw_of(pose.orientation)))

    @classmethod
    def on_filtered_fix(cls, message):
        cls.filtered_fixes += 1

    @classmethod
    def recorded(cls, scenario):
        if cls._recorded is None:
            cls._recorded = Recorded(scenario_bag(scenario))
        return cls._recorded

    def spin_until(self, condition, timeout, every=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if every is not None:
                every()
            if condition():
                return True
        return False

    def publishers_of(self, topic):
        return {f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                for info in self.node.get_publishers_info_by_topic(topic)}

    def sample(self, recorded):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return
        ns = stamp_ns(transform.header.stamp)
        if self.estimates and self.estimates[-1][3] == ns:
            return
        truth = recorded.truth_at(ns)
        if truth is None:
            return
        t = transform.transform
        position = math.hypot(t.translation.x - truth[0], t.translation.y - truth[1])
        heading = abs(angle_difference(yaw_of(t.rotation), truth[2]))
        self.estimates.append((recorded.driven_at(ns), position, heading, ns))

    def sample_publishers(self, recorded):
        # While the player runs: once the robot drives, every topic has its
        # publishers.
        if self.publishers is None and recorded.driven_at(self.clock_ns) > 5.0:
            type(self).publishers = {
                topic: self.publishers_of(topic)
                for topic in ['/clock', '/tf', '/tf_static', '/odometry/global',
                              '/gps/filtered', '/robot_description', '/imu/data', '/odom',
                              '/fix', '/joint_states', GROUND_TRUTH]}

    def test_0_the_estimate_follows_the_recorded_ground_truth(self, scenario):
        recorded = self.recorded(scenario)
        self.assertTrue(self.spin_until(lambda: self.clock_ns > 0, START_TIMEOUT),
                        'no /clock from the player')

        def every():
            self.sample(recorded)
            self.sample_publishers(recorded)

        # The player's last /clock is up to one clock period before the
        # bag's last message.
        played = self.spin_until(lambda: self.clock_ns >= recorded.end_ns - END_MARGIN,
                                 PLAYBACK_TIMEOUT, every)
        self.assertTrue(played, f'{scenario}: the bag did not play to its end '
                                f'({self.clock_ns * 1e-9:.1f} of {recorded.end_ns * 1e-9:.1f} s)')
        self.assertIsNotNone(self.publishers, 'the graph was never sampled during playback')
        # The player ends with the bag; the localisation keeps running.
        self.assertTrue(self.spin_until(lambda: not self.publishers_of('/clock'), 20.0),
                        'the player did not end with the bag')

        for distance in (0, 10, 20, 25, 30, 35, 40, 45):
            at = [entry for entry in self.estimates if entry[0] >= distance]
            if at:
                self.node.get_logger().info(
                    f'{scenario}: at {at[0][0]:.1f} m: position error {at[0][1]:.2f} m, '
                    f'heading error {math.degrees(at[0][2]):.1f} deg')
        checked = [entry for entry in self.estimates if entry[0] >= CHECK_FROM]
        self.assertGreater(len(checked), 100, f'{scenario}: too few estimates from '
                                              f'{CHECK_FROM} m on')
        self.assertGreaterEqual(checked[-1][0], ROUTE_LENGTH,
                                f'{scenario}: estimates only up to {checked[-1][0]:.1f} m')
        worst_position = max(checked, key=lambda entry: entry[1])
        worst_heading = max(checked, key=lambda entry: entry[2])
        self.node.get_logger().info(
            f'{scenario}: {len(checked)} estimates from {CHECK_FROM} m to '
            f'{checked[-1][0]:.1f} m: worst position {worst_position[1]:.2f} m at '
            f'{worst_position[0]:.1f} m, worst heading {math.degrees(worst_heading[2]):.1f} '
            f'deg at {worst_heading[0]:.1f} m')
        self.assertLessEqual(worst_heading[2], HEADING_TOLERANCE,
                             f'{scenario}: heading error {math.degrees(worst_heading[2]):.1f} '
                             f'deg at {worst_heading[0]:.1f} m driven')
        self.assertLessEqual(worst_position[1], POSITION_TOLERANCE,
                             f'{scenario}: position error {worst_position[1]:.2f} m at '
                             f'{worst_position[0]:.1f} m driven')

    def test_1_the_heading_initialiser_resets_the_ekf_once_after_20_m(self, scenario):
        recorded = self.recorded(scenario)
        resets = [(recorded.driven_at(stamp_ns(message.header.stamp)),
                   math.degrees(yaw_of(message.pose.pose.orientation)))
                  for message in self.set_poses]
        self.node.get_logger().info(f'{scenario}: /set_pose (driven m, heading deg): {resets}')

        self.assertEqual(len(resets), 1, f'{scenario}: resets {resets}')
        self.assertGreaterEqual(resets[0][0], 20.0)
        # Heading west: the EKF started at 0, the initialiser turned it round.
        self.assertLess(abs(angle_difference(math.radians(resets[0][1]), math.pi)),
                        HEADING_TOLERANCE)

    def test_2_the_replays_ekf_alone_publishes_map_to_odom(self, scenario):
        recorded = self.recorded(scenario)

        self.assertEqual(self.links, {'/tf': {('map', 'odom')}, '/tf_static': set()},
                         'transforms with map, or into odom')
        self.assertGreater(len(self.map_to_odom), 100, 'too few map -> odom on /tf')
        if SCENARIOS[scenario]['localization_in_bag']:
            self.assertGreater(len(recorded.map_to_odom), 100,
                               'the bag has no map -> odom of its own to leave out')
        # None of the bag's own map -> odom reached /tf: the replay's EKF
        # computes its own, never the recording's exact stamp and values.
        replayed = set(self.map_to_odom)
        self.assertEqual(replayed & recorded.map_to_odom, set(),
                         'map -> odom from the bag on /tf')
        tf_publishers = self.publishers['/tf']
        self.assertIn('/ekf_filter_node', tf_publishers)
        self.assertIn('/bag_tf_filter', tf_publishers)
        self.assertNotIn(PLAYER, tf_publishers)
        self.assertNotIn('/navsat_transform', tf_publishers)

    def test_3_the_localisation_topics_come_from_the_replay_only(self, scenario):
        self.assertGreater(len(self.global_odometry), 100, 'no /odometry/global')
        self.assertGreater(self.filtered_fixes, 100, 'no /gps/filtered')
        self.assertEqual(self.publishers['/odometry/global'], {'/ekf_filter_node'})
        self.assertEqual(self.publishers['/gps/filtered'], {'/navsat_transform'})

    def test_4_the_player_plays_the_robots_topics_and_the_clock(self, scenario):
        publishers = self.publishers
        self.assertEqual(publishers['/clock'], {PLAYER})
        for topic in ['/odom', '/fix', '/joint_states', GROUND_TRUTH]:
            self.assertEqual(publishers[topic], {PLAYER}, topic)
        self.assertEqual(publishers['/robot_description'], {'/robot_state_publisher'})
        self.assertNotIn(PLAYER, publishers['/tf_static'])
        if SCENARIOS[scenario]['imu']:
            self.assertEqual(publishers['/imu/data'], {PLAYER})
        else:
            self.assertEqual(publishers['/imu/data'], set())

    def lookup(self, parent, child):
        self.assertTrue(self.spin_until(
            lambda: self.tf_buffer.can_transform(parent, child, Time()), 10.0),
            f'no {parent} -> {child}')
        t = self.tf_buffer.lookup_transform(parent, child, Time()).transform.translation
        return (round(t.x, 6), round(t.y, 6), round(t.z, 6))

    def test_5_the_robots_frames_are_the_current_urdfs(self, scenario):
        # gps and imu_link: the URDF placeholders (pilsbot_description#13),
        # whether the bag had them or not.
        self.assertEqual(self.lookup('base_link', 'gps'), (0.3, 0.0, 0.4))
        self.assertEqual(self.lookup('base_link', 'imu_link'), (0.05, 0.0, 0.1))
        # front_camera_link 1 cm ahead of the front frame bar (current URDF),
        # not where the old bag's /tf_static put it.
        self.assertEqual(self.lookup('front_frame_bar', 'front_camera_link'),
                         (0.01, 0.0, 0.0))
        # The moving joints: robot_state_publisher from the bag's /joint_states.
        self.lookup('steering_axle', 'front_axle')
        self.lookup('odom', 'base_footprint')

    def test_6_the_estimate_is_the_one_recorded_live(self, scenario):
        # Without the IMU (old_bag) the EKF has less to fuse than it had
        # live: compared and logged, with the ground-truth tolerances.
        recorded = self.recorded(scenario)
        pairs = []
        for stamp, x, y, yaw in self.global_odometry:
            if recorded.driven_at(stamp) < CHECK_FROM:
                continue
            live = recorded.live_at(stamp)
            if live is None:
                continue
            pairs.append((math.hypot(x - live[0], y - live[1]),
                          abs(angle_difference(yaw, live[2]))))
        self.assertGreater(len(pairs), 100, 'too few replayed estimates to compare')
        position = max(pair[0] for pair in pairs)
        heading = max(pair[1] for pair in pairs)
        self.node.get_logger().info(
            f'{scenario}: replayed against live /odometry/global at {len(pairs)} stamps from '
            f'{CHECK_FROM} m on: at most {position:.3f} m, {math.degrees(heading):.2f} deg apart')
        if SCENARIOS[scenario]['imu']:
            self.assertLessEqual(position, LIVE_POSITION_TOLERANCE)
            self.assertLessEqual(heading, LIVE_HEADING_TOLERANCE)
        else:
            self.assertLessEqual(position, POSITION_TOLERANCE)
            self.assertLessEqual(heading, HEADING_TOLERANCE)

    def test_7_the_bags_own_static_frames_are_kept(self, scenario):
        if scenario != 'old_bag':
            self.skipTest('only the old bag has a frame the URDF does not have')
        self.assertEqual(self.lookup('base_link', LEGACY_FRAME), (0.0, 0.0, 0.7))


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
