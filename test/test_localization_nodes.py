# The heading initialiser, first_fix_datum, gnss_odometry_guard,
# gnss_motion_gate and rtabmap_map_offset as ROS nodes, in this process, against fake
# navsat_transform (and rtabmap) services and topics. Each test runs the
# node in its own namespace, so a robot or sim on the same ROS_DOMAIN_ID is
# not disturbed (the nodes use relative names; the launch file remaps them).
import gc
import math
import os
from pathlib import Path
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import FromLL, SetDatum, ToLL
from rtabmap_msgs.srv import GetMap
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_msgs.msg import TFMessage
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_broadcaster import TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.first_fix_datum import FirstFixDatum  # noqa: E402, I100
from pilsbot_navigation.gnss_motion_gate import GnssMotionGate, \
    NO_ODOMETRY_WARNING_AFTER  # noqa: E402
from pilsbot_navigation.gnss_odometry_guard import GnssOdometryGuard, \
    is_unplaced  # noqa: E402
from pilsbot_navigation.heading_initialiser import HeadingInitialiser  # noqa: E402
from pilsbot_navigation.rtabmap_map_offset import RtabmapMapOffset  # noqa: E402
from rtabmap_graph import Graph  # noqa: E402
from wgs84 import enu_to_lat_lon, lat_lon_to_enu  # noqa: E402

LEVER = 0.3  # gps ahead of base_footprint (URDF placeholder)


@pytest.fixture
def ros():
    context = rclpy.Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    namespace = f'/localization_nodes_test_{os.getpid()}_{time.monotonic_ns()}'
    yield context, executor, namespace
    # Destroy the test's nodes (their subscriptions, timers, clients,
    # services) here, while their context is up, and collect them before
    # the next test. Left to the garbage collector (the nodes and their
    # callbacks form cycles), they were destroyed whenever a collection ran,
    # e.g. inside a later test's spin_once, after their context was shut
    # down: the likely cause of a SIGSEGV in rclpy's executor during a
    # garbage collection in about 1 of 7 runs (second review of #13).
    for node in executor.get_nodes():
        executor.remove_node(node)
        node.destroy_node()
    executor.shutdown()
    rclpy.shutdown(context=context)
    gc.collect()


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if condition():
            return True
    return False


def spin_for(executor, seconds):
    spin_until(executor, lambda: False, seconds)


def stamp(seconds):
    message = Odometry().header.stamp
    message.sec = int(seconds)
    message.nanosec = int(round((seconds - int(seconds)) * 1e9))
    return message


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FakeNavsat:
    """
    The test's side: fromLL, the robot's frames, and publishers for the node's inputs.

    The fake fromLL maps longitude to map x and latitude to map y (metres), so a
    fix's "latitude/longitude" are simply the antenna's map coordinates.
    """

    def __init__(self, context, executor, namespace):
        self.node = rclpy.create_node('fake_navsat', namespace=namespace, context=context)
        executor.add_node(self.node)
        self.from_ll_calls = 0
        self.node.create_service(FromLL, 'fromLL', self.on_from_ll)
        self.odom = self.node.create_publisher(Odometry, 'odom', 50)
        self.fix = self.node.create_publisher(NavSatFix, 'fix', 10)
        self.gps_odometry = self.node.create_publisher(Odometry, 'odometry/gps', 10)
        self.set_poses = []
        self.node.create_subscription(PoseWithCovarianceStamped, 'set_pose',
                                      self.set_poses.append, 10)
        lever = TransformStamped()
        lever.header.frame_id = 'base_footprint'
        lever.child_frame_id = 'gps'
        lever.transform.translation.x = LEVER
        lever.transform.translation.z = 0.525
        lever.transform.rotation.w = 1.0
        self.static_broadcaster = StaticTransformBroadcaster(self.node)
        self.static_broadcaster.sendTransform(lever)

    def on_from_ll(self, request, response):
        self.from_ll_calls += 1
        response.map_point.x = request.ll_point.longitude
        response.map_point.y = request.ll_point.latitude
        return response

    def publish_odom(self, seconds, x, y, yaw):
        message = Odometry()
        message.header.stamp = stamp(seconds)
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_footprint'
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw / 2)
        message.pose.pose.orientation.w = math.cos(yaw / 2)
        self.odom.publish(message)

    def publish_fix(self, seconds, east, north, status=NavSatStatus.STATUS_FIX):
        message = NavSatFix()
        message.header.stamp = stamp(seconds)
        message.header.frame_id = 'gps'
        message.status.status = status
        message.latitude = north
        message.longitude = east
        self.fix.publish(message)

    def navsat_ready(self):
        message = Odometry()
        message.header.frame_id = 'map'
        self.gps_odometry.publish(message)


def start_heading_initialiser(context, executor, namespace, **parameters):
    overrides = [rclpy.parameter.Parameter(name, value=value)
                 for name, value in parameters.items()]
    node = HeadingInitialiser(namespace=namespace, context=context,
                              parameter_overrides=overrides)
    executor.add_node(node)
    return node


def drive_west(navsat, executor, metres, start=(20.0, 1.8), first_second=0.0,
               fix_status=NavSatStatus.STATUS_FIX):
    """
    Drive `metres` west at 1 m/s from `start` in map, odometry starting at 0 heading east.

    The robot really heads 180 deg; odometry thinks 0. Odometry at 10 Hz, a fix per second.
    """
    for tick in range(int(metres * 10) + 1):
        seconds = first_second + tick / 10
        driven = tick / 10
        navsat.publish_odom(seconds, driven, 0.0, 0.0)
        if tick % 10 == 0:
            antenna_map = (start[0] - driven - LEVER, start[1])
            # Let the odometry around the fix's stamp arrive first.
            spin_for(executor, 0.02)
            navsat.publish_fix(seconds, *antenna_map, status=fix_status)
        spin_for(executor, 0.005)


def test_one_reset_with_the_heading_from_the_gnss_track(ros):
    context, executor, namespace = ros
    navsat = FakeNavsat(context, executor, namespace)
    start_heading_initialiser(context, executor, namespace)
    spin_for(executor, 0.5)  # discovery, the static transform
    navsat.navsat_ready()
    spin_for(executor, 0.2)

    drive_west(navsat, executor, 26.0)
    spin_until(executor, lambda: navsat.set_poses, 2.0)
    spin_for(executor, 0.5)

    assert len(navsat.set_poses) == 1, 'the initialiser resets the EKF once'
    reset = navsat.set_poses[0]
    assert reset.header.frame_id == 'map'
    # Odometry drove +x; the robot really went west (180 deg).
    heading = yaw_of(reset.pose.pose.orientation)
    assert abs(math.atan2(math.sin(heading - math.pi), math.cos(heading - math.pi))) < 1e-3
    # Reset at the first fix after 20 m (the summed odometry may fall a
    # hair short of 20 m at the 20th fix), stamped like it; base_footprint
    # is then `seconds` metres west of the start.
    seconds = reset.header.stamp.sec + reset.header.stamp.nanosec * 1e-9
    assert seconds in (pytest.approx(20.0, abs=1e-6), pytest.approx(21.0, abs=1e-6))
    assert reset.pose.pose.position.x == pytest.approx(20.0 - seconds, abs=1e-3)
    assert reset.pose.pose.position.y == pytest.approx(1.8, abs=1e-3)
    covariance = reset.pose.covariance
    assert covariance[35] == pytest.approx(math.radians(5.0) ** 2)
    assert covariance[0] == pytest.approx(4.0)
    assert covariance[7] == pytest.approx(4.0)


def test_no_reset_before_navsat_transform_is_ready(ros):
    # Before navsat_transform has its transform, its fromLL answers with
    # (0, 0, 0); the initialiser waits for the first /odometry/gps.
    context, executor, namespace = ros
    navsat = FakeNavsat(context, executor, namespace)
    start_heading_initialiser(context, executor, namespace)
    spin_for(executor, 0.5)

    drive_west(navsat, executor, 26.0)
    spin_for(executor, 0.5)

    assert navsat.set_poses == []
    assert navsat.from_ll_calls == 0


def test_fixes_without_a_position_are_ignored(ros):
    context, executor, namespace = ros
    navsat = FakeNavsat(context, executor, namespace)
    start_heading_initialiser(context, executor, namespace)
    spin_for(executor, 0.5)
    navsat.navsat_ready()
    spin_for(executor, 0.2)

    drive_west(navsat, executor, 26.0, fix_status=NavSatStatus.STATUS_NO_FIX)
    spin_for(executor, 0.5)

    assert navsat.set_poses == []
    assert navsat.from_ll_calls == 0


def test_the_distance_is_a_parameter(ros):
    context, executor, namespace = ros
    navsat = FakeNavsat(context, executor, namespace)
    start_heading_initialiser(context, executor, namespace, distance=10.0)
    spin_for(executor, 0.5)
    navsat.navsat_ready()
    spin_for(executor, 0.2)

    drive_west(navsat, executor, 12.0)
    spin_until(executor, lambda: navsat.set_poses, 2.0)

    assert len(navsat.set_poses) == 1
    assert navsat.set_poses[0].header.stamp.sec in (10, 11)


# --- first_fix_datum ----------------------------------------------------------------

class FakeDatumService:

    def __init__(self, context, executor, namespace):
        self.node = rclpy.create_node('fake_datum', namespace=namespace, context=context)
        executor.add_node(self.node)
        self.requests = []
        self.fix = self.node.create_publisher(NavSatFix, 'fix', 10)

    def offer(self):
        self.node.create_service(SetDatum, 'datum', self.on_datum)

    def on_datum(self, request, response):
        self.requests.append(request)
        return response

    def publish_fix(self, latitude, longitude, status=NavSatStatus.STATUS_FIX):
        message = NavSatFix()
        message.header.frame_id = 'gps'
        message.status.status = status
        message.latitude = latitude
        message.longitude = longitude
        message.altitude = 47.0
        self.fix.publish(message)


def start_first_fix_datum(context, executor, namespace):
    node = FirstFixDatum(namespace=namespace, context=context)
    executor.add_node(node)
    return node


def test_the_first_fix_becomes_the_datum_once(ros):
    context, executor, namespace = ros
    navsat = FakeDatumService(context, executor, namespace)
    navsat.offer()
    start_first_fix_datum(context, executor, namespace)
    spin_for(executor, 0.5)

    navsat.publish_fix(float('nan'), float('nan'), status=NavSatStatus.STATUS_NO_FIX)
    spin_for(executor, 0.2)
    navsat.publish_fix(53.1, 8.8)
    spin_until(executor, lambda: navsat.requests, 3.0)
    navsat.publish_fix(53.2, 8.9)
    spin_for(executor, 0.5)

    assert len(navsat.requests) == 1
    pose = navsat.requests[0].geo_pose
    assert (pose.position.latitude, pose.position.longitude) == (53.1, 8.8)
    # map's x axis east (yaw 0), altitude 0 (zero_altitude).
    assert pose.position.altitude == 0.0
    assert (pose.orientation.x, pose.orientation.y, pose.orientation.z,
            pose.orientation.w) == (0.0, 0.0, 0.0, 1.0)


def test_the_datum_waits_for_navsat_transforms_service(ros):
    context, executor, namespace = ros
    navsat = FakeDatumService(context, executor, namespace)
    start_first_fix_datum(context, executor, namespace)
    spin_for(executor, 0.5)

    navsat.publish_fix(53.1, 8.8)
    spin_for(executor, 0.5)
    navsat.publish_fix(53.2, 8.9)
    spin_for(executor, 0.2)
    navsat.offer()
    spin_until(executor, lambda: navsat.requests, 5.0)
    spin_for(executor, 0.5)

    # The first fix, not the newest.
    assert [(r.geo_pose.position.latitude, r.geo_pose.position.longitude)
            for r in navsat.requests] == [(53.1, 8.8)]


# --- gnss_odometry_guard ---------------------------------------------------------------

def gnss_odometry(x, y, z=0.0):
    message = Odometry()
    message.header.frame_id = 'map'
    message.child_frame_id = 'base_footprint'
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.position.z = z
    message.pose.pose.orientation.w = 1.0
    return message


def test_navsats_fallback_pose_is_recognised():
    # robot_localization 3.5.5, NavSatTransform::getRobotOriginWorldPose:
    # without map -> base_footprint at the fix's stamp the robot's pose
    # stays the identity.
    assert is_unplaced(gnss_odometry(0.0, 0.0))
    assert not is_unplaced(gnss_odometry(0.0, 0.0, 0.1))
    assert not is_unplaced(gnss_odometry(-13.2, -20.0))
    assert not is_unplaced(gnss_odometry(0.001, 0.0))
    rotated = gnss_odometry(0.0, 0.0)
    rotated.pose.pose.orientation.z, rotated.pose.pose.orientation.w = 1.0, 0.0
    assert not is_unplaced(rotated)


def test_the_guard_drops_unplaced_fixes_and_passes_the_rest(ros):
    context, executor, namespace = ros
    test = rclpy.create_node('guard_test', namespace=namespace, context=context)
    executor.add_node(test)
    guard = GnssOdometryGuard(namespace=namespace, context=context)
    executor.add_node(guard)
    unchecked = test.create_publisher(Odometry, 'odometry/gps_unchecked', 10)
    passed = []
    test.create_subscription(Odometry, 'odometry/gps', passed.append, 10)
    spin_for(executor, 0.5)

    for x, y in [(0.0, 0.0), (0.0, 0.0), (-13.1, -19.6), (0.0, 0.0), (-13.0, -19.4)]:
        unchecked.publish(gnss_odometry(x, y))
        spin_for(executor, 0.05)
    spin_until(executor, lambda: len(passed) >= 2, 2.0)
    spin_for(executor, 0.2)

    assert [(m.pose.pose.position.x, m.pose.pose.position.y) for m in passed] == \
        [(-13.1, -19.6), (-13.0, -19.4)]
    # Counted in all, and in a row (reset by a position passed on).
    assert guard.dropped == 3
    assert guard.in_a_row == 0


def test_the_guard_counts_drops_in_a_row(ros):
    context, executor, namespace = ros
    test = rclpy.create_node('guard_test', namespace=namespace, context=context)
    executor.add_node(test)
    guard = GnssOdometryGuard(namespace=namespace, context=context)
    executor.add_node(guard)
    unchecked = test.create_publisher(Odometry, 'odometry/gps_unchecked', 10)
    spin_for(executor, 0.5)

    # A bag without the URDF's base_footprint -> gps: every fix is unplaced.
    for _ in range(4):
        unchecked.publish(gnss_odometry(0.0, 0.0))
        spin_for(executor, 0.05)
    spin_until(executor, lambda: guard.dropped >= 4, 2.0)

    assert (guard.dropped, guard.in_a_row) == (4, 4)


# --- gnss_motion_gate (rtabmap's GNSS input) ---------------------------------------------

class GateTest:
    """The gate's inputs (odom, fix) and what it passes on (fix_gated)."""

    def __init__(self, context, executor, namespace, **parameters):
        self.executor = executor
        self.node = rclpy.create_node('gate_test', namespace=namespace, context=context)
        executor.add_node(self.node)
        overrides = [rclpy.parameter.Parameter(name, value=value)
                     for name, value in parameters.items()]
        self.gate = GnssMotionGate(namespace=namespace, context=context,
                                   parameter_overrides=overrides)
        executor.add_node(self.gate)
        self.odom = self.node.create_publisher(Odometry, 'odom', 50)
        self.fix = self.node.create_publisher(NavSatFix, 'fix', 10)
        self.passed = []
        self.node.create_subscription(NavSatFix, 'fix_gated', self.passed.append, 10)
        spin_for(executor, 0.5)

    def publish_odom(self, x, y=0.0):
        message = Odometry()
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_footprint'
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.w = 1.0
        self.odom.publish(message)
        spin_for(self.executor, 0.03)

    def publish_fix(self, seconds):
        message = NavSatFix()
        message.header.stamp = stamp(seconds)
        message.header.frame_id = 'gps'
        message.status.status = NavSatStatus.STATUS_FIX
        message.latitude, message.longitude = 53.0758, 8.8072
        self.fix.publish(message)
        spin_for(self.executor, 0.03)

    def passed_stamps(self, count):
        spin_until(self.executor, lambda: len(self.passed) >= count, 2.0)
        spin_for(self.executor, 0.2)
        return [m.header.stamp.sec for m in self.passed]


def test_the_gate_holds_fixes_back_until_the_robot_moves(ros):
    test = GateTest(*ros)

    test.publish_fix(1)  # no odometry yet: the robot may stand
    test.publish_odom(5.0)
    test.publish_fix(2)
    test.publish_odom(5.3)  # 0.3 m: still standing for the gate
    test.publish_fix(3)
    test.publish_odom(5.6)  # 0.6 m: moving
    test.publish_fix(4)
    test.publish_odom(6.6)
    test.publish_fix(5)

    assert test.passed_stamps(2) == [4, 5]
    assert test.gate.held_back == 3
    assert test.gate.passed == 2


def test_the_gate_passes_every_fix_after_the_robot_moved_also_standing(ros):
    # rtabmap drops nodes while the robot stands; the nodes after a stop
    # carry fresh fixes.
    test = GateTest(*ros)
    test.publish_odom(0.0)
    test.publish_odom(0.5)
    test.publish_odom(1.0)

    for second in range(1, 6):
        test.publish_odom(1.0)  # standing again
        test.publish_fix(second)

    assert test.passed_stamps(5) == [1, 2, 3, 4, 5]
    assert test.gate.held_back == 0


def test_the_fixes_are_passed_on_unchanged(ros):
    test = GateTest(*ros)
    test.publish_odom(0.0)
    test.publish_odom(0.0, 0.5)
    test.publish_odom(0.0, 1.0)
    message = NavSatFix()
    message.header.stamp = stamp(7.25)
    message.header.frame_id = 'gps'
    message.status.status = NavSatStatus.STATUS_SBAS_FIX
    message.latitude, message.longitude, message.altitude = 53.07581, 8.80723, 6.75
    message.position_covariance = [4.41, 0.0, 0.0, 0.0, 4.41, 0.0, 0.0, 0.0, 17.64]
    message.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    test.fix.publish(message)

    spin_until(ros[1], lambda: test.passed, 2.0)
    assert test.passed == [message]


def test_the_gate_holds_fixes_back_after_an_odometry_reset_while_standing(ros):
    # The controller restarts while the robot stands: its odometry jumps
    # from where the drive before ended back to 0.
    test = GateTest(*ros)
    test.publish_odom(20.0)
    test.publish_odom(20.0)
    test.publish_odom(0.0)
    test.publish_fix(1)
    test.publish_odom(float('nan'))
    test.publish_fix(2)
    test.publish_odom(0.3)
    test.publish_odom(0.6)  # 0.6 m from the reset: moving
    test.publish_fix(3)

    assert test.passed_stamps(1) == [3]
    assert test.gate.held_back == 2
    assert test.gate.gate.jumps == 1


def test_the_gate_reports_fixes_held_back_without_odometry(ros):
    # tf-only odometry, or a bag without /odom: rtabmap would silently get
    # no GNSS.
    test = GateTest(*ros)
    for second in range(1, NO_ODOMETRY_WARNING_AFTER):
        test.publish_fix(second)
    assert not test.gate.missing_odometry()

    test.publish_fix(NO_ODOMETRY_WARNING_AFTER)
    assert test.gate.held_back == NO_ODOMETRY_WARNING_AFTER
    assert test.gate.missing_odometry()

    test.publish_odom(0.0)
    assert not test.gate.missing_odometry()


def test_the_gates_threshold_is_a_parameter(ros):
    test = GateTest(*ros, threshold=2.0)
    test.publish_odom(0.0)
    test.publish_odom(1.5)
    test.publish_fix(1)
    test.publish_odom(2.5)
    test.publish_fix(2)

    assert test.passed_stamps(1) == [2]
    assert test.gate.held_back == 1


# --- rtabmap_map_offset -----------------------------------------------------------------

MARKTPLATZ = (53.0758, 8.8072)
# Where the robot starts, and rtabmap's GNSS origin (node 1's fix), in map.
START = (-13.2, -19.7)


class FakeRtabmapNavsat:
    """
    The test's side for rtabmap_map_offset: rtabmap's get_map_data, navsat_transform and tf.

    get_map_data answers with self.graph. toLL and fromLL behave like
    navsat_transform_node with a datum (robot_localization 3.5.5): before
    their first odometry/filtered message they have no transform and answer
    with zeros; then fromLL is east-north at the datum (MARKTPLATZ), toLL its
    inverse.

    tf is global: the frames carry the test's namespace, so that transforms
    of other tests (and their latched /tf_static) do not count.
    """

    def __init__(self, context, executor, namespace):
        self.node = rclpy.create_node('fake_rtabmap_navsat', namespace=namespace,
                                      context=context)
        executor.add_node(self.node)
        prefix = namespace.strip('/')
        self.odom_frame = f'{prefix}/odom'
        self.frames = {'map_frame': f'{prefix}/map', 'rtabmap_frame': f'{prefix}/rtabmap_map',
                       'base_frame': f'{prefix}/base_footprint', 'odom_frame': self.odom_frame}
        self.graph = Graph()
        self.map_data_calls = 0
        self.from_ll_calls = 0
        self.has_transform = False
        self.frames_messages = []  # odometry/filtered before the transform
        self.odometry = []  # odometry/filtered after it
        self.static = []  # transforms on /tf_static
        self.node.create_service(GetMap, 'get_map_data', self.on_get_map_data)
        self.node.create_service(FromLL, 'fromLL', self.on_from_ll)
        self.node.create_service(ToLL, 'toLL', self.on_to_ll)
        self.node.create_subscription(Odometry, 'odometry/filtered', self.on_odometry, 10)
        self.node.create_subscription(
            TFMessage, '/tf_static', lambda message: self.static.extend(message.transforms),
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = TransformBroadcaster(self.node)
        self.fix = self.node.create_publisher(NavSatFix, 'fix', 10)

    def on_get_map_data(self, request, response):
        self.map_data_calls += 1
        response.data = self.graph.data
        return response

    def on_from_ll(self, request, response):
        if self.has_transform:
            self.from_ll_calls += 1
            response.map_point.x, response.map_point.y = lat_lon_to_enu(
                MARKTPLATZ, request.ll_point.latitude, request.ll_point.longitude)
        return response

    def on_to_ll(self, request, response):
        if self.has_transform:
            response.ll_point.latitude, response.ll_point.longitude = enu_to_lat_lon(
                MARKTPLATZ, request.map_point.x, request.map_point.y)
        return response

    def on_odometry(self, message):
        if self.has_transform:
            self.odometry.append(message)
        else:
            self.frames_messages.append(message)
            self.has_transform = True

    def offsets(self):
        return [t for t in self.static
                if (t.header.frame_id, t.child_frame_id) ==
                (self.frames['map_frame'], self.frames['rtabmap_frame'])]

    def robot(self, x, y, yaw, map_to_odom=(0.0, 0.0)):
        """Publish rtabmap_map -> odom and odom -> base_footprint (the robot at x, y, yaw)."""
        stamp_ = self.node.get_clock().now().to_msg()
        links = []
        for parent, child, translation, angle in [
                (self.frames['rtabmap_frame'], self.odom_frame, map_to_odom, 0.0),
                (self.odom_frame, self.frames['base_frame'],
                 (x - map_to_odom[0], y - map_to_odom[1]), yaw)]:
            transform = TransformStamped()
            transform.header.stamp = stamp_
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x, transform.transform.translation.y = translation
            transform.transform.rotation.z = math.sin(angle / 2)
            transform.transform.rotation.w = math.cos(angle / 2)
            links.append(transform)
        self.tf.sendTransform(links)

    def frames_at(self, correction, odometry, stamp_):
        """Publish rtabmap_map -> odom (correction) and odom -> base_footprint, as (x, y, yaw)."""
        links = []
        for parent, child, (x, y, angle) in [
                (self.frames['rtabmap_frame'], self.odom_frame, correction),
                (self.odom_frame, self.frames['base_frame'], odometry)]:
            transform = TransformStamped()
            transform.header.stamp = stamp_
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x, transform.transform.translation.y = x, y
            transform.transform.rotation.z = math.sin(angle / 2)
            transform.transform.rotation.w = math.cos(angle / 2)
            links.append(transform)
        self.tf.sendTransform(links)

    def drive(self, executor, origin, metres, heading=math.pi / 2, start=(0.0, 0.0),
              correction=(0.0, 0.0, 0.0), odom_heading=None):
        """
        Drive `metres` along heading from start in rtabmap_map, a fix (at origin) per metre.

        Odometry drives the same metres from odom's origin along odom_heading
        (default heading); rtabmap's correction (rtabmap_map -> odom) stays.
        """
        odom_heading = heading if odom_heading is None else odom_heading
        for i in range(int(round(metres)) + 1):
            stamp_ = self.node.get_clock().now().to_msg()
            self.frames_at(correction, (i * math.cos(odom_heading), i * math.sin(odom_heading),
                                        odom_heading), stamp_)
            fix = NavSatFix()
            fix.header.stamp = stamp_
            fix.header.frame_id = 'gps'
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.latitude, fix.longitude = enu_to_lat_lon(
                origin, start[0] + i * math.cos(heading), start[1] + i * math.sin(heading))
            fix.altitude = 6.75
            self.fix.publish(fix)
            spin_for(executor, 0.03)

    def hold(self, executor, seconds, correction=(0.0, 0.0, 0.0)):
        """Keep publishing rtabmap's correction (the robot standing) for some seconds."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.frames_at(correction, (0.0, 0.0, 0.0), self.node.get_clock().now().to_msg())
            spin_for(executor, 0.05)


def start_offset(context, executor, namespace, fake, **parameters):
    overrides = [rclpy.parameter.Parameter(name, value=value)
                 for name, value in {'check_period': 0.1, 'recheck_period': 0.5,
                                     **fake.frames, **parameters}.items()]
    node = RtabmapMapOffset(namespace=namespace, context=context, parameter_overrides=overrides)
    executor.add_node(node)
    return node


def drive_north(graph, origin, metres, first_id=1, map_id=0):
    """Add rtabmap nodes with fixes and priors a metre apart, north from the origin."""
    graph.drive(origin, first_id, map_id, (0.0, 0.0), math.pi / 2, int(metres) + 1)


def test_the_offset_waits_for_navsat_transform_and_teaches_it_the_frames(ros):
    # navsat_transform computes its transform only after an odometry/filtered
    # message; until then the offset node sends one without a position.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    start_offset(context, executor, namespace, fake)

    assert spin_until(executor, lambda: fake.has_transform, 5.0)
    spin_for(executor, 1.0)

    assert len(fake.frames_messages) == 1
    frames = fake.frames_messages[0]
    assert (frames.header.frame_id, frames.child_frame_id) == \
        (fake.frames['map_frame'], fake.frames['base_frame'])
    position = frames.pose.pose.position
    assert all(math.isnan(value) for value in (position.x, position.y, position.z))
    # Nothing to place yet: no GNSS prior in rtabmap's graph.
    assert fake.map_data_calls > 0
    assert fake.offsets() == []
    assert fake.odometry == []


def test_no_offset_until_the_priors_span_min_track(ros):
    # Node 1 has a fix while the robot stands; rtabmap's heading is fixed only
    # by priors some metres apart.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 4.0)
    start_offset(context, executor, namespace, fake)

    # rtabmap's track and the fixes agree from the start.
    fake.drive(executor, origin, 8.0)
    spin_for(executor, 1.5)
    assert fake.offsets() == []

    # The robot drives on: the same session's priors now span 6 m.
    fake.graph = Graph()
    drive_north(fake.graph, origin, 6.0)
    assert spin_until(executor, lambda: fake.offsets(), 3.0)


def test_the_offset_is_from_ll_of_rtabmaps_gnss_origin(ros):
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 12.0)
    start_offset(context, executor, namespace, fake)
    fake.drive(executor, origin, 12.0)

    assert spin_until(executor, lambda: fake.offsets(), 5.0)
    spin_for(executor, 1.0)

    offsets = fake.offsets()
    assert len(offsets) == 1, 'published once: the origin has not changed'
    offset = offsets[0].transform
    assert (offset.translation.x, offset.translation.y) == \
        (pytest.approx(START[0], abs=1e-3), pytest.approx(START[1], abs=1e-3))
    assert offset.translation.z == 0.0
    # map and rtabmap_map are both east-north.
    assert (offset.rotation.x, offset.rotation.y, offset.rotation.z, offset.rotation.w) == \
        (0.0, 0.0, 0.0, 1.0)


def test_a_new_session_moves_the_offset(ros):
    # rtabmap continues a database in a new session with a new GNSS origin.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    drive_north(fake.graph, enu_to_lat_lon(MARKTPLATZ, *START), 12.0)
    start_offset(context, executor, namespace, fake)
    fake.drive(executor, enu_to_lat_lon(MARKTPLATZ, *START), 12.0)
    assert spin_until(executor, lambda: fake.offsets(), 5.0)

    second = (20.0, 1.8)
    fake.graph.drive(enu_to_lat_lon(MARKTPLATZ, *second), 101, 1, (0.0, 0.0), math.pi, 10)
    # The new session's rtabmap_map: east-north at the second origin, with
    # rtabmap's track on the fixes again.
    fake.drive(executor, enu_to_lat_lon(MARKTPLATZ, *second), 10.0, heading=math.pi)
    assert spin_until(executor, lambda: len(fake.offsets()) >= 2, 5.0)

    offset = fake.offsets()[-1].transform.translation
    assert (offset.x, offset.y) == (pytest.approx(second[0], abs=1e-3),
                                    pytest.approx(second[1], abs=1e-3))


def test_the_robots_pose_in_map_goes_to_navsat_transform(ros):
    # odometry/filtered: map -> base_footprint from tf, for navsat_transform's
    # /gps/filtered.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    drive_north(fake.graph, enu_to_lat_lon(MARKTPLATZ, *START), 12.0)
    start_offset(context, executor, namespace, fake)
    fake.drive(executor, enu_to_lat_lon(MARKTPLATZ, *START), 12.0)
    assert spin_until(executor, lambda: fake.offsets(), 5.0)

    # The robot 12 m north of rtabmap's origin, heading north; rtabmap's
    # correction 0.5 m east.
    for _ in range(20):
        fake.robot(0.0, 12.0, math.pi / 2, map_to_odom=(0.5, 0.0))
        spin_for(executor, 0.05)
    assert spin_until(executor, lambda: fake.odometry, 3.0)

    message = fake.odometry[-1]
    assert (message.header.frame_id, message.child_frame_id) == \
        (fake.frames['map_frame'], fake.frames['base_frame'])
    pose_ = message.pose.pose
    assert (pose_.position.x, pose_.position.y) == (pytest.approx(START[0], abs=1e-3),
                                                    pytest.approx(START[1] + 12.0, abs=1e-3))
    assert yaw_of(pose_.orientation) == pytest.approx(math.pi / 2, abs=1e-6)
    covariance = message.pose.covariance
    assert covariance[0] == covariance[7] == pytest.approx(4.0)
    assert covariance[35] == pytest.approx(math.radians(5.0) ** 2)
    # One message per new transform, not per timer tick.
    stamps = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in fake.odometry]
    assert len(stamps) == len(set(stamps))


def test_no_robot_pose_without_the_offset(ros):
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    start_offset(context, executor, namespace, fake)

    for _ in range(20):
        fake.robot(0.0, 1.0, 0.0)
        spin_for(executor, 0.05)

    assert fake.offsets() == []
    assert fake.odometry == []


def test_min_track_is_a_parameter(ros):
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    drive_north(fake.graph, enu_to_lat_lon(MARKTPLATZ, *START), 2.0)
    start_offset(context, executor, namespace, fake, min_track=1.5)
    fake.drive(executor, enu_to_lat_lon(MARKTPLATZ, *START), 2.0)

    assert spin_until(executor, lambda: fake.offsets(), 5.0)


def test_an_unanswered_call_is_given_up(ros):
    # rtabmap restarted, or its service is gone: the node asks again
    # instead of waiting for ever.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    drive_north(fake.graph, enu_to_lat_lon(MARKTPLATZ, *START), 12.0)
    node = start_offset(context, executor, namespace, fake, call_timeout=0.5)
    fake.drive(executor, enu_to_lat_lon(MARKTPLATZ, *START), 12.0)
    assert spin_until(executor, lambda: node.navsat_ready, 5.0)
    unanswered = []
    answering = node.map_data.call_async

    def never_answered(request):
        unanswered.append(request)
        return rclpy.task.Future()

    node.map_data.call_async = never_answered
    assert spin_until(executor, lambda: len(unanswered) >= 2, 3.0), 'not asked again'

    node.map_data.call_async = answering
    assert spin_until(executor, lambda: fake.offsets(), 5.0)


# --- rtabmap's track against the fixes ---------------------------------------------------
# Priors spanning min_track can still leave rtabmap's heading far off when
# its graph is sparse (pilsbot/pilsbot_navigation#13, second review: 105 deg
# off for 20 m after a placement at 18.3 m on a busy machine). Once
# rtabmap_map is placed, the node reports such a track; the offset stays.

def test_a_turned_track_is_reported_not_held_back(ros):
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 12.0)
    node = start_offset(context, executor, namespace, fake)

    # The robot drives north; rtabmap still has odom (east) as it started.
    fake.drive(executor, origin, 12.0, odom_heading=0.0)
    assert spin_until(executor, lambda: fake.offsets(), 5.0)
    assert spin_until(executor, lambda: node.disagreement is not None, 3.0)
    assert math.degrees(node.disagreement.heading) == pytest.approx(90.0, abs=1.0)

    # rtabmap turns odom onto the fixes: the same track now agrees.
    fake.hold(executor, 1.0, correction=(0.0, 0.0, math.pi / 2))
    assert spin_until(executor, lambda: node.disagreement is None, 3.0)
    assert len(fake.offsets()) == 1


def test_a_track_far_from_the_fixes_is_reported(ros):
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 12.0)
    node = start_offset(context, executor, namespace, fake)

    # rtabmap puts the robot 12 m east of its fixes.
    fake.drive(executor, origin, 12.0, correction=(12.0, 0.0, 0.0))
    assert spin_until(executor, lambda: fake.offsets(), 5.0)
    fake.hold(executor, 1.0, correction=(12.0, 0.0, 0.0))

    assert node.disagreement is not None
    assert node.disagreement.distance == pytest.approx(12.0, abs=0.1)
    assert node.disagreement.heading == pytest.approx(0.0, abs=0.01)


def test_nothing_is_reported_before_the_offset(ros):
    # Before the placement nothing uses rtabmap_map in map.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 4.0)
    node = start_offset(context, executor, namespace, fake)

    fake.drive(executor, origin, 12.0, odom_heading=0.0)
    fake.hold(executor, 2.0)

    assert fake.offsets() == []
    assert node.disagreement is None


def test_the_limits_are_parameters(ros):
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 12.0)
    node = start_offset(context, executor, namespace, fake, max_heading_difference=100.0)

    fake.drive(executor, origin, 12.0, odom_heading=0.0)
    assert spin_until(executor, lambda: fake.offsets(), 5.0)
    fake.hold(executor, 1.5)

    assert node.disagreement is None


def test_a_disagreement_after_the_offset_is_reported(ros):
    # The offset stays (map -> rtabmap_map is right; rtabmap's correction is
    # not), and the node says how far rtabmap is off.
    context, executor, namespace = ros
    fake = FakeRtabmapNavsat(context, executor, namespace)
    origin = enu_to_lat_lon(MARKTPLATZ, *START)
    drive_north(fake.graph, origin, 12.0)
    node = start_offset(context, executor, namespace, fake)
    fake.drive(executor, origin, 12.0)
    assert spin_until(executor, lambda: fake.offsets(), 5.0)
    assert node.disagreement is None

    fake.hold(executor, 1.0, correction=(0.0, 0.0, math.radians(-60.0)))

    assert spin_until(executor, lambda: node.disagreement is not None, 3.0)
    assert math.degrees(node.disagreement.heading) == pytest.approx(60.0, abs=1.0)
    assert len(fake.offsets()) == 1

    # rtabmap back on the fixes: nothing to report.
    fake.hold(executor, 1.0)
    assert spin_until(executor, lambda: node.disagreement is None, 3.0)
