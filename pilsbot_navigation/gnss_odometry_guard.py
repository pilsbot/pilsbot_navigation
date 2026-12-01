"""
Keep navsat_transform's unplaced GNSS positions away from the EKF.

navsat_transform_node (robot_localization 3.5.5) converts each fix into
map and moves it from the antenna to base_footprint with tf
(NavSatTransform::getRobotOriginWorldPose): base_footprint -> the fix's
frame (gps) for the antenna's offset, and map -> base_footprint at the
fix's stamp for the robot's orientation. When either transform is missing,
the robot's pose stays the identity: it publishes odometry/gps at exactly
(0, 0, 0), with the fix's covariance, and logs "Could not obtain ...
transform" (throttled to 5 s). map -> base_footprint is missing before the
controller publishes odom -> base_footprint (the hardware activator starts
it after at least 5 s, on the robot and in the sim); base_footprint -> gps
is missing without the URDF's frames (e.g. a bag replayed without
robot_state_publisher), and then every fix is dropped. Fused, those
positions pull the EKF to map's origin with a variance of about 1 m^2, and
the correct fixes after them move it only slowly.

This node passes odometry/gps_unchecked on to odometry/gps, except
messages at exactly map's origin with the identity orientation. A real
position exactly there is as good as impossible. It logs the first drop
of a run of drops with its causes, every further one with the count (one
per fix, 1 Hz), and when positions pass again.

The fallback is unchanged on robot_localization's rolling-devel (checked
2026-11-30), and no upstream issue reports it; the guard can go once
navsat_transform stops publishing unplaced positions.
"""

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def is_unplaced(message):
    """Return whether an odometry/gps message is navsat_transform's identity fallback."""
    pose = message.pose.pose
    q = pose.orientation
    return (pose.position.x, pose.position.y, pose.position.z) == (0.0, 0.0, 0.0) and \
        (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)


class GnssOdometryGuard(Node):

    def __init__(self, **kwargs):
        super().__init__('gnss_odometry_guard', **kwargs)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.dropped = 0  # in all
        self.in_a_row = 0  # since the last position passed on
        self.output = self.create_publisher(Odometry, 'odometry/gps', 10)
        self.create_subscription(Odometry, 'odometry/gps_unchecked', self.on_odometry, 10)

    def on_odometry(self, message):
        if not is_unplaced(message):
            if self.in_a_row:
                self.get_logger().info(
                    f'GNSS positions placed again after {self.in_a_row} dropped')
                self.in_a_row = 0
            self.output.publish(message)
            return
        self.dropped += 1
        self.in_a_row += 1
        if self.in_a_row == 1:
            self.get_logger().warn(
                'dropped a GNSS position navsat_transform could not place: at its stamp tf '
                f'had no {self.map_frame} -> {self.base_frame}, or no {self.base_frame} -> '
                f'the fix\'s frame (see navsat_transform\'s "Could not obtain" error); '
                f'{self.dropped} dropped so far')
        else:
            self.get_logger().warn(
                f'dropped another unplaced GNSS position: {self.in_a_row} in a row, '
                f'{self.dropped} so far')


def main():
    rclpy.init()
    node = GnssOdometryGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
