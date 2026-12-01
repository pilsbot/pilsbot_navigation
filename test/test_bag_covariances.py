# The replay's covariances (bag_covariances): a bag's /odom and /fix carry
# the covariances of the day they were recorded. Legacy logs have the Foxy
# controller's twist covariance (yaw rate variance 1000: the EKF ignores the
# odometry's turning) and nmea_navsat_driver's default epe (an SBAS fix
# trusted to 10 cm); the replay gives the localisation today's. First the
# rules (no ROS graph), then the node in this process, each test in its own
# namespace.
import ast
import math
import os
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import NavSatFix, NavSatStatus
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation import bag_covariances  # noqa: E402, I100
from pilsbot_navigation.bag_covariances import BagCovariances, CURRENT_EPE, \
    DRIVER_DEFAULT_EPE  # noqa: E402

FIX = NavSatStatus.STATUS_FIX
SBAS = NavSatStatus.STATUS_SBAS_FIX
GBAS = NavSatStatus.STATUS_GBAS_FIX
NO_FIX = NavSatStatus.STATUS_NO_FIX
APPROXIMATED = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
DIAGONAL_KNOWN = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

# pilsbot_control's acker_diff_controller.yaml on the Foxy line (every
# legacy log's /odom), and today's (pilsbot/pilsbot_hw_ros#22).
FOXY_POSE = [0.001, 0.001, 1e6, 1e6, 1e6, 1000.0]
FOXY_TWIST = [0.001, 0.001, 1e6, 1e6, 1e6, 1000.0]
CURRENT_POSE = [0.001, 0.001, 1e6, 1e6, 1e6, 1000.0]
CURRENT_TWIST = [4e-4, 1e-4, 1e6, 1e6, 1e6, 1e-4]


def matrix(diagonal):
    values = [0.0] * 36
    for i, value in enumerate(diagonal):
        values[i * 7] = value
    return values


def odometry(pose=FOXY_POSE, twist=FOXY_TWIST):
    message = Odometry()
    message.header.stamp.sec = 12
    message.header.frame_id = 'odom'
    message.child_frame_id = 'base_footprint'
    message.pose.pose.position.x = 3.0
    message.pose.pose.orientation.w = 1.0
    message.pose.covariance = matrix(pose)
    message.twist.twist.linear.x = 1.0
    message.twist.twist.angular.z = 0.1
    message.twist.covariance = matrix(twist)
    return message


def nmea_fix(status=FIX, hdop=1.2, epe=4.0, covariance_type=APPROXIMATED):
    """Return a fix as nmea_navsat_driver publishes it from GGA: (HDOP * epe)^2, vertical 4x."""
    message = NavSatFix()
    message.header.stamp.sec = 12
    message.header.frame_id = 'gps'
    message.status.status = status
    message.latitude, message.longitude = 53.0758, 8.8072
    message.position_covariance = [(hdop * epe) ** 2, 0.0, 0.0,
                                   0.0, (hdop * epe) ** 2, 0.0,
                                   0.0, 0.0, (2 * hdop * 2 * epe) ** 2]
    message.position_covariance_type = covariance_type
    return message


def gst_fix(status=FIX, hdop=1.2, lon_std=1.8, lat_std=1.3, alt_std=3.1):
    """
    Return a fix as nmea_navsat_driver publishes it from GGA after a GST sentence.

    The driver then takes the receiver's standard deviations in place of the
    epe, but keeps the HDOP and the type: (HDOP * std)^2, APPROXIMATED
    (libnmea_navsat_driver/driver.py, GGA and GST).
    """
    message = nmea_fix(status)
    message.position_covariance = [(hdop * lon_std) ** 2, 0.0, 0.0,
                                   0.0, (hdop * lat_std) ** 2, 0.0,
                                   0.0, 0.0, (2 * hdop * alt_std) ** 2]
    return message


def diagonal(values, size):
    return [values[i * (size + 1)] for i in range(size)]


# --- The odometry ----------------------------------------------------------------

def test_the_odometry_gets_the_current_covariances():
    message = bag_covariances.with_covariances(odometry(), CURRENT_POSE, CURRENT_TWIST)

    assert diagonal(message.twist.covariance, 6) == pytest.approx(CURRENT_TWIST)
    assert diagonal(message.pose.covariance, 6) == pytest.approx(CURRENT_POSE)
    assert list(message.twist.covariance) == pytest.approx(matrix(CURRENT_TWIST))


def test_the_odometry_keeps_everything_else():
    message = bag_covariances.with_covariances(odometry(), CURRENT_POSE, CURRENT_TWIST)

    assert message.header.stamp.sec == 12
    assert (message.header.frame_id, message.child_frame_id) == ('odom', 'base_footprint')
    assert message.pose.pose.position.x == 3.0
    assert (message.twist.twist.linear.x, message.twist.twist.angular.z) == (1.0, 0.1)


@pytest.mark.parametrize('values', [[1.0] * 5, [1.0] * 7, [1.0, 1.0, 1.0, 1.0, 1.0, -1.0],
                                    [1.0, 1.0, 1.0, 1.0, 1.0, math.nan]])
def test_a_diagonal_has_six_variances(values):
    with pytest.raises(ValueError, match='six'):
        bag_covariances.covariance_matrix(values)


def test_the_current_covariances_are_the_controllers():
    try:
        share = Path(get_package_share_directory('pilsbot_control'))
    except PackageNotFoundError:
        pytest.skip('pilsbot_control is not installed')
    config = yaml.safe_load((share / 'config' / 'acker_diff_controller.yaml').read_text())
    parameters = config['pilsbot_velocity_controller']['ros__parameters']

    pose, twist = bag_covariances.controller_covariances()

    assert pose == pytest.approx(parameters['pose_covariance_diagonal'])
    assert twist == pytest.approx(parameters['twist_covariance_diagonal'])
    # The values the EKF was tuned with (spec pilsbot_vscode_ws#41).
    assert twist == pytest.approx(CURRENT_TWIST)


# --- The fixes ------------------------------------------------------------------------

def test_a_legacy_fix_gets_the_current_epe():
    # Foxy's u-blox.yaml set no epe: the driver's 4 m for a fix of its own.
    message = bag_covariances.with_current_epe(nmea_fix(FIX, hdop=1.2, epe=4.0),
                                               DRIVER_DEFAULT_EPE)

    assert diagonal(message.position_covariance, 3) == pytest.approx(
        [(1.2 * 2.1) ** 2, (1.2 * 2.1) ** 2, (4 * 1.2 * 2.1) ** 2])
    assert message.position_covariance_type == APPROXIMATED


def test_a_legacy_sbas_fix_is_no_longer_trusted_to_10_cm():
    # The driver's default epe for an SBAS fix is 0.1 m; today's 1.7 m.
    message = bag_covariances.with_current_epe(nmea_fix(SBAS, hdop=0.9, epe=0.1),
                                               DRIVER_DEFAULT_EPE)

    assert diagonal(message.position_covariance, 3) == pytest.approx(
        [(0.9 * 1.7) ** 2, (0.9 * 1.7) ** 2, (4 * 0.9 * 1.7) ** 2])


def test_a_fix_recorded_with_the_current_epe_stays_as_it_is():
    recorded = nmea_fix(FIX, hdop=1.2, epe=2.1)

    message = bag_covariances.with_current_epe(nmea_fix(FIX, hdop=1.2, epe=2.1), CURRENT_EPE)

    assert list(message.position_covariance) == pytest.approx(list(recorded.position_covariance))


@pytest.mark.parametrize('fix', [
    # A covariance of its own (the sim's relay): no epe in it.
    nmea_fix(FIX, covariance_type=DIAGONAL_KNOWN),
    nmea_fix(FIX, covariance_type=NavSatFix.COVARIANCE_TYPE_KNOWN),
    nmea_fix(FIX, covariance_type=NavSatFix.COVARIANCE_TYPE_UNKNOWN),
    # No fix, and RTK/DGPS (the driver's epe differs per GGA quality, which
    # the status does not tell apart; the M8 has neither).
    nmea_fix(NO_FIX),
    nmea_fix(GBAS),
], ids=['diagonal_known', 'known', 'unknown', 'no_fix', 'gbas'])
def test_other_fixes_stay_as_they_are(fix):
    recorded = list(fix.position_covariance)

    message = bag_covariances.with_current_epe(fix, DRIVER_DEFAULT_EPE)

    assert list(message.position_covariance) == pytest.approx(recorded)
    assert bag_covariances.epe_scale(fix, DRIVER_DEFAULT_EPE) is None


@pytest.mark.parametrize('fix', [
    gst_fix(FIX),
    gst_fix(SBAS, hdop=0.9, lon_std=0.6, lat_std=0.6, alt_std=0.9),
    gst_fix(FIX, hdop=1.0, lon_std=2.1, lat_std=2.0, alt_std=4.2),
], ids=['east_north_differ', 'vertical_not_4x', 'nearly_the_epe'])
def test_a_fix_from_the_receivers_gst_estimate_stays_as_it_is(fix):
    # APPROXIMATED like an epe fix, but the receiver's standard deviations
    # are not one epe: east, north and vertical 1 : 1 : 4 (vertical: the
    # driver's 2 * HDOP * (2 * epe)). Scaled, the receiver's estimate would
    # be replaced by a wrong one.
    recorded = list(fix.position_covariance)

    message = bag_covariances.with_current_epe(fix, DRIVER_DEFAULT_EPE)

    assert list(message.position_covariance) == pytest.approx(recorded)
    assert bag_covariances.epe_scale(fix, DRIVER_DEFAULT_EPE) is None


@pytest.mark.parametrize('hdop', [0.6, 1.0, 2.7])
@pytest.mark.parametrize('status', [FIX, SBAS])
def test_every_epe_fix_gets_the_current_epe(status, hdop):
    epe = DRIVER_DEFAULT_EPE[status]

    message = bag_covariances.with_current_epe(nmea_fix(status, hdop=hdop, epe=epe),
                                               DRIVER_DEFAULT_EPE)

    current = CURRENT_EPE[status]
    assert diagonal(message.position_covariance, 3) == pytest.approx(
        [(hdop * current) ** 2, (hdop * current) ** 2, (4 * hdop * current) ** 2])


def test_the_driver_defaults_are_nmea_navsat_drivers():
    # Foxy's u-blox.yaml set no epe_quality*: legacy logs have the driver's
    # defaults. Read from the installed driver's source (its node would
    # publish /fix: not on a graph a robot may share).
    try:
        import libnmea_navsat_driver.driver as driver
    except ImportError:
        pytest.skip('nmea_navsat_driver is not installed')
    defaults = {}
    for call in ast.walk(ast.parse(Path(driver.__file__).read_text())):
        if isinstance(call, ast.Call) and getattr(call.func, 'attr', '') == 'declare_parameter' \
                and isinstance(call.args[0], ast.Constant) and len(call.args) > 1:
            defaults[call.args[0].value] = ast.literal_eval(call.args[1])

    assert DRIVER_DEFAULT_EPE == pytest.approx({FIX: defaults['epe_quality1'],
                                                SBAS: defaults['epe_quality2']})


def test_the_current_epe_is_the_receivers_config():
    # pilsbot_gnss_receiver's u-blox.yaml (pilsbot/pilsbot_gnss_receiver#2;
    # spec pilsbot_vscode_ws#41: 2.1 m, SBAS 1.7 m).
    assert CURRENT_EPE == pytest.approx({FIX: 2.1, SBAS: 1.7})
    try:
        share = Path(get_package_share_directory('pilsbot_gnss_receiver'))
    except PackageNotFoundError:
        pytest.skip('pilsbot_gnss_receiver is not installed')
    config = yaml.safe_load((share / 'config' / 'u-blox.yaml').read_text())
    parameters = config['nmea_navsat_driver']['ros__parameters']
    if 'epe_quality1' not in parameters:
        pytest.skip('this pilsbot_gnss_receiver sets no epe yet (before its #2)')

    assert CURRENT_EPE == pytest.approx({FIX: parameters['epe_quality1'],
                                         SBAS: parameters['epe_quality2']})


def test_the_recorded_epe_is_named():
    assert bag_covariances.RECORDED_EPE == {'driver_default': DRIVER_DEFAULT_EPE,
                                            'current': CURRENT_EPE}


# --- The node -----------------------------------------------------------------------

@pytest.fixture
def ros():
    context = rclpy.Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    namespace = f'/bag_covariances_test_{os.getpid()}_{time.monotonic_ns()}'
    yield context, executor, namespace
    # Destroy the nodes before their context: left to the garbage collector
    # after rclpy.shutdown, they can crash the interpreter at exit.
    nodes = executor.get_nodes()
    executor.shutdown()
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown(context=context)


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if condition():
            return True
    return False


class Player:
    """The test's side: the player's remapped /odom and /fix, and what the localisation gets."""

    def __init__(self, context, executor, namespace):
        self.node = rclpy.create_node('fake_player', namespace=namespace, context=context)
        executor.add_node(self.node)
        self.bag_odom = self.node.create_publisher(Odometry, 'bag/odom', 50)
        self.bag_fix = self.node.create_publisher(NavSatFix, 'bag/fix', 10)
        self.odom, self.fix = [], []
        self.node.create_subscription(Odometry, 'odom', self.odom.append, 50)
        self.node.create_subscription(NavSatFix, 'fix', self.fix.append, 10)

    def connected(self):
        return self.bag_odom.get_subscription_count() > 0 and \
            self.bag_fix.get_subscription_count() > 0 and \
            self.node.count_publishers('odom') > 0 and self.node.count_publishers('fix') > 0


def start(context, executor, namespace, **parameters):
    overrides = {'pose_covariance_diagonal': CURRENT_POSE,
                 'twist_covariance_diagonal': CURRENT_TWIST, **parameters}
    node = BagCovariances(context=context, namespace=namespace, parameter_overrides=[
        Parameter(name, value=value) for name, value in overrides.items()])
    executor.add_node(node)
    player = Player(context, executor, namespace)
    assert spin_until(executor, player.connected), 'bag_covariances does not connect'
    return node, player


def test_the_node_gives_the_odometry_the_current_covariances(ros):
    node, player = start(*ros)

    player.bag_odom.publish(odometry())

    assert spin_until(ros[1], lambda: player.odom), 'no odom'
    assert diagonal(player.odom[0].twist.covariance, 6) == pytest.approx(CURRENT_TWIST)
    assert player.odom[0].pose.pose.position.x == 3.0


def test_the_node_gives_legacy_fixes_the_current_epe(ros):
    node, player = start(*ros)

    player.bag_fix.publish(nmea_fix(SBAS, hdop=1.0, epe=0.1))

    assert spin_until(ros[1], lambda: player.fix), 'no fix'
    assert player.fix[0].position_covariance[0] == pytest.approx(1.7 ** 2)
    assert player.fix[0].latitude == 53.0758


def test_the_node_keeps_fixes_recorded_with_the_current_epe(ros):
    node, player = start(*ros, recorded_epe='current')

    player.bag_fix.publish(nmea_fix(FIX, hdop=1.0, epe=2.1))

    assert spin_until(ros[1], lambda: player.fix), 'no fix'
    assert player.fix[0].position_covariance[0] == pytest.approx(2.1 ** 2)


def test_the_node_keeps_a_fix_from_the_receivers_gst_estimate(ros):
    node, player = start(*ros)
    fix = gst_fix(FIX)
    recorded = list(fix.position_covariance)

    player.bag_fix.publish(fix)

    assert spin_until(ros[1], lambda: player.fix), 'no fix'
    assert list(player.fix[0].position_covariance) == pytest.approx(recorded)


def test_the_node_needs_the_controllers_covariances(ros):
    context, executor, namespace = ros

    with pytest.raises(ValueError, match='twist_covariance_diagonal'):
        BagCovariances(context=context, namespace=namespace, parameter_overrides=[
            Parameter('pose_covariance_diagonal', value=CURRENT_POSE)])


def test_the_node_knows_the_recorded_epe_by_name(ros):
    context, executor, namespace = ros

    with pytest.raises(ValueError, match='recorded_epe'):
        BagCovariances(context=context, namespace=namespace, parameter_overrides=[
            Parameter('pose_covariance_diagonal', value=CURRENT_POSE),
            Parameter('twist_covariance_diagonal', value=CURRENT_TWIST),
            Parameter('recorded_epe', value='foxy')])
