"""
Give a replayed bag's odometry and GNSS fixes today's covariances.

A bag's /odom and /fix carry the covariances of the day they were
recorded, and the EKF weighs them by these:

- /odom: the controller's pose and twist covariance diagonals
  (pilsbot_control's acker_diff_controller.yaml). The Foxy line's twist
  diagonal [0.001, 0.001, 1e6, 1e6, 1e6, 1000] made the EKF ignore the
  odometry's yaw rate; without an IMU (every legacy log) the estimate then
  turns with the GNSS alone and flips in a turn
  (pilsbot/pilsbot_navigation#14). Today's: measured in the M3 spike
  (pilsbot/pilsbot_hw_ros#22). Every message gets them.
- /fix: nmea_navsat_driver's covariance from a GGA sentence is
  (HDOP * epe)^2 per horizontal axis and (4 * HDOP * epe)^2 vertically,
  type APPROXIMATED, with the epe of the GGA fix quality (its parameters
  epe_quality1 for a fix of its own, epe_quality2 for an SBAS fix). The
  epe the bag was recorded with (recorded_epe: 'driver_default', the
  driver's defaults, which every bag so far has, since no u-blox.yaml set
  any; or 'current') is replaced by the current one, CURRENT_EPE: the
  covariance scales by (current / recorded)^2, the HDOP stays. The
  driver's default for an SBAS fix is 0.1 m, which made the EKF trust it
  to 10 cm. Other fixes stay as they are: other covariance types
  (DIAGONAL_KNOWN or KNOWN: the sim's relay; UNKNOWN), no fix, GBAS (the
  driver's epe differs per GGA quality there, the status does not tell
  which; the M8 has no RTK or DGPS), and APPROXIMATED fixes whose east,
  north and vertical variances are not 1 : 1 : 16. These come from a
  receiver that sends GST: the driver then puts the receiver's standard
  deviations in place of the epe, still times the HDOP and still
  APPROXIMATED, and they differ per axis. A GST estimate that happens to be
  1 : 1 : 2 in standard deviations cannot be told from an epe and is
  scaled. No bag so far has GST: the M8 does not send it by default and
  the Foxy line's u-blox.yaml configured nothing.

replay.launch.py plays the bag's /odom and /fix on bag/odom and bag/fix;
this node publishes them on odom and fix. Parameters:
pose_covariance_diagonal, twist_covariance_diagonal (6 variances each,
required), recorded_epe ('driver_default' or 'current').
"""

import math
from pathlib import Path

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

# nmea_navsat_driver's default epe [m] per NavSatStatus (its parameters
# epe_quality1 and epe_quality2): the Foxy line's u-blox.yaml set none.
DRIVER_DEFAULT_EPE = {NavSatStatus.STATUS_FIX: 4.0, NavSatStatus.STATUS_SBAS_FIX: 0.1}
# The robot's epe today (spec pilsbot_vscode_ws#41, decisions after the
# spike; pilsbot_gnss_receiver's u-blox.yaml, pilsbot/pilsbot_gnss_receiver#2):
# 2.1 m (the M8's 2.5 m CEP), SBAS 1.7 m (its 2.0 m CEP with SBAS).
CURRENT_EPE = {NavSatStatus.STATUS_FIX: 2.1, NavSatStatus.STATUS_SBAS_FIX: 1.7}
RECORDED_EPE = {'driver_default': DRIVER_DEFAULT_EPE, 'current': CURRENT_EPE}
# Covariance types whose covariance is the driver's (HDOP * epe)^2.
HDOP_COVARIANCE_TYPES = (NavSatFix.COVARIANCE_TYPE_APPROXIMATED,)
# The driver's epe covariance: east and north (HDOP * epe)^2, vertical
# (2 * HDOP * (2 * epe))^2, nothing off the diagonal.
EPE_VERTICAL_RATIO = 16.0
EPE_SHAPE_TOLERANCE = 1e-6  # relative

STATUS_NAMES = {NavSatStatus.STATUS_NO_FIX: 'no fix', NavSatStatus.STATUS_FIX: 'fix',
                NavSatStatus.STATUS_SBAS_FIX: 'SBAS fix', NavSatStatus.STATUS_GBAS_FIX: 'GBAS fix'}

ODOM_DEPTH = 50  # /odom comes at the controller's 50 Hz
FIX_DEPTH = 10  # nmea_navsat_driver's


def controller_covariances():
    """Return the controller's (pose, twist) covariance diagonals today (acker_diff_controller)."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('pilsbot_control')) / 'config' / \
        'acker_diff_controller.yaml'
    parameters = yaml.safe_load(path.read_text())['pilsbot_velocity_controller'][
        'ros__parameters']
    return ([float(value) for value in parameters['pose_covariance_diagonal']],
            [float(value) for value in parameters['twist_covariance_diagonal']])


def covariance_matrix(diagonal):
    """Return the 6x6 covariance (row-major, 36 values) with the given diagonal."""
    values = [float(value) for value in diagonal]
    if len(values) != 6 or not all(math.isfinite(value) and value >= 0 for value in values):
        raise ValueError(f'a covariance diagonal has six variances >= 0, not {list(diagonal)}')
    matrix = [0.0] * 36
    for i, value in enumerate(values):
        matrix[i * 7] = value
    return matrix


def with_covariances(odometry, pose_diagonal, twist_diagonal):
    """Return the odometry with the given pose and twist covariance diagonals."""
    odometry.pose.covariance = covariance_matrix(pose_diagonal)
    odometry.twist.covariance = covariance_matrix(twist_diagonal)
    return odometry


def has_epe_shape(covariance):
    """Whether the covariance is the driver's from an epe, not from a GST estimate."""
    east, north, vertical = covariance[0], covariance[4], covariance[8]
    off_diagonal = [covariance[i] for i in (1, 2, 3, 5, 6, 7)]
    return east > 0 and all(value == 0 for value in off_diagonal) and \
        math.isclose(north, east, rel_tol=EPE_SHAPE_TOLERANCE) and \
        math.isclose(vertical, EPE_VERTICAL_RATIO * east, rel_tol=EPE_SHAPE_TOLERANCE)


def epe_scale(fix, recorded, current=CURRENT_EPE):
    """Return the factor that turns the fix's covariance into today's, or None to keep it."""
    status = fix.status.status
    if fix.position_covariance_type not in HDOP_COVARIANCE_TYPES or \
            status not in recorded or status not in current or \
            not has_epe_shape(fix.position_covariance):
        return None
    return (current[status] / recorded[status]) ** 2


def with_current_epe(fix, recorded, current=CURRENT_EPE):
    """Return the fix with its covariance from today's epe (see the module)."""
    scale = epe_scale(fix, recorded, current)
    if scale is not None:
        fix.position_covariance = [value * scale for value in fix.position_covariance]
    return fix


def diagonal_of(matrix, size):
    return [matrix[i * (size + 1)] for i in range(size)]


class BagCovariances(Node):

    def __init__(self, **kwargs):
        super().__init__('bag_covariances', **kwargs)
        diagonals = {}
        for name in ('pose_covariance_diagonal', 'twist_covariance_diagonal'):
            value = self.declare_parameter(name, [0.0]).value
            if list(value) == [0.0]:
                raise ValueError(f'bag_covariances needs {name}: the controller\'s six '
                                 'variances (acker_diff_controller.yaml)')
            covariance_matrix(value)  # checks it
            diagonals[name] = list(value)
        self.pose_diagonal = diagonals['pose_covariance_diagonal']
        self.twist_diagonal = diagonals['twist_covariance_diagonal']
        recorded = self.declare_parameter('recorded_epe', 'driver_default').value
        if recorded not in RECORDED_EPE:
            raise ValueError(f'recorded_epe is one of {", ".join(RECORDED_EPE)}, '
                             f'not "{recorded}"')
        self.recorded_epe = RECORDED_EPE[recorded]
        self.recorded_name = recorded
        self.seen_twist = set()  # recorded twist diagonals already logged
        self.seen_fix = set()  # (status, covariance type, scaled) already logged
        self.odom = self.create_publisher(Odometry, 'odom', ODOM_DEPTH)
        self.fix = self.create_publisher(NavSatFix, 'fix', FIX_DEPTH)
        self.create_subscription(Odometry, 'bag/odom', self.on_odom, ODOM_DEPTH)
        self.create_subscription(NavSatFix, 'bag/fix', self.on_fix, FIX_DEPTH)

    def on_odom(self, message):
        recorded = tuple(diagonal_of(message.twist.covariance, 6))
        if recorded not in self.seen_twist:
            self.seen_twist.add(recorded)
            self.get_logger().info(
                f'/odom: the bag\'s twist covariance diagonal {list(recorded)} replaced by '
                f'the controller\'s {self.twist_diagonal}')
        self.odom.publish(with_covariances(message, self.pose_diagonal, self.twist_diagonal))

    def on_fix(self, message):
        scale = epe_scale(message, self.recorded_epe)
        key = (message.status.status, message.position_covariance_type, scale is None)
        if key not in self.seen_fix:
            self.seen_fix.add(key)
            status = STATUS_NAMES.get(message.status.status, str(message.status.status))
            if scale is None and message.position_covariance_type in HDOP_COVARIANCE_TYPES \
                    and message.status.status in self.recorded_epe:
                self.get_logger().info(
                    f'/fix ({status}): covariance as recorded: east, north and vertical '
                    f'{diagonal_of(message.position_covariance, 3)} are not an epe\'s '
                    '1 : 1 : 16 (the receiver\'s GST estimate)')
            elif scale is None:
                self.get_logger().info(
                    f'/fix ({status}, covariance type {message.position_covariance_type}): '
                    'covariance as recorded')
            else:
                self.get_logger().info(
                    f'/fix ({status}): covariance from epe {self.recorded_epe[key[0]]} m '
                    f'({self.recorded_name}) to {CURRENT_EPE[key[0]]} m, x {scale:.3g}')
        self.fix.publish(with_current_epe(message, self.recorded_epe))


def main():
    rclpy.init()
    node = BagCovariances()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
