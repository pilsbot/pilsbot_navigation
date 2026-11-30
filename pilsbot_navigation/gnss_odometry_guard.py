"""
Keep navsat_transform's unplaced GNSS positions away from the EKF.

navsat_transform_node (robot_localization 3.5.5) converts each fix into
map and moves it from the antenna to base_footprint with tf map ->
base_footprint at the fix's stamp (NavSatTransform::getRobotOriginWorldPose).
When that transform is missing, the robot's pose stays the identity: it
publishes odometry/gps at exactly (0, 0, 0), with the fix's covariance.
That happens before the controller publishes odom -> base_footprint (the
hardware activator starts it after at least 5 s, on the robot and in the
sim). Fused, those positions pull the EKF to map's origin with a variance
of about 1 m^2, and the correct fixes after them move it only slowly.

This node passes odometry/gps_unchecked on to odometry/gps, except
messages at exactly map's origin with the identity orientation. A real
position exactly there is as good as impossible.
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
        self.dropped = 0
        self.output = self.create_publisher(Odometry, 'odometry/gps', 10)
        self.create_subscription(Odometry, 'odometry/gps_unchecked', self.on_odometry, 10)

    def on_odometry(self, message):
        if not is_unplaced(message):
            self.output.publish(message)
            return
        self.dropped += 1
        self.get_logger().warn(
            f'dropped a GNSS position navsat_transform could not place (no map -> '
            f'{message.child_frame_id or "base frame"} at its stamp); {self.dropped} so far',
            throttle_duration_sec=10.0)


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
