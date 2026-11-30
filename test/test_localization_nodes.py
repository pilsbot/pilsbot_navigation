# The heading initialiser, first_fix_datum and gnss_odometry_guard as ROS
# nodes, in this process, against fake navsat_transform services and
# topics. Each test runs the node in its own namespace, so a robot or sim
# on the same ROS_DOMAIN_ID is not disturbed (the nodes use relative names;
# the launch file remaps them).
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
from robot_localization.srv import FromLL, SetDatum
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.first_fix_datum import FirstFixDatum  # noqa: E402, I100
from pilsbot_navigation.gnss_odometry_guard import GnssOdometryGuard, \
    is_unplaced  # noqa: E402
from pilsbot_navigation.heading_initialiser import HeadingInitialiser  # noqa: E402

LEVER = 0.3  # gps ahead of base_footprint (URDF placeholder)


@pytest.fixture
def ros():
    context = rclpy.Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    namespace = f'/localization_nodes_test_{os.getpid()}_{time.monotonic_ns()}'
    yield context, executor, namespace
    executor.shutdown()
    rclpy.shutdown(context=context)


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
