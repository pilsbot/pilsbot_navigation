"""
The heading initialiser of localization.launch.py backend:=ekf.

Finds the robot's unknown start heading from the GNSS track and resets the
EKF once, through set_pose, with the robot's pose in map and a yaw variance
of yaw_variance (track_heading.py has the method). start_heading given at
launch replaces it: the launch file does not start it then.

Each fix on `fix` (with a position) is converted into map by
navsat_transform's fromLL, so the antenna's map position has exactly the
projection the EKF's GNSS input has (UTM, rotated to east-north at the site
origin). Before navsat_transform has its transform, fromLL answers (0, 0, 0)
without an error: fixes are only used after the first message on
odometry/gps, which navsat_transform publishes only with its transform.

The antenna's odometry position is base_footprint's pose on `odom`,
interpolated to the fix's stamp, plus the fix frame's (gps) offset from tf.

Topics and services (relative; the launch file remaps them): odom, fix,
odometry/gps in; set_pose out; fromLL called.
"""

import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from robot_localization.srv import FromLL
from sensor_msgs.msg import NavSatFix, NavSatStatus
import tf2_ros

from pilsbot_navigation.track_heading import antenna_position, OdometryTrack, TrackHeading


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def has_position(fix):
    return fix.status.status >= NavSatStatus.STATUS_FIX and \
        math.isfinite(fix.latitude) and math.isfinite(fix.longitude)


class HeadingInitialiser(Node):

    def __init__(self, **kwargs):
        super().__init__('heading_initialiser', **kwargs)
        self.distance = self.declare_parameter(
            'distance', 20.0).value  # m of odometry before the fit
        self.min_fixes = self.declare_parameter('min_fixes', 5).value
        self.yaw_variance = self.declare_parameter(
            'yaw_variance', math.radians(5.0) ** 2).value  # rad^2, of the reset
        self.position_variance = self.declare_parameter(
            'position_variance', 4.0).value  # m^2 per axis, of the reset: the GNSS error
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value

        self.track = OdometryTrack()
        self.fit = TrackHeading(distance=self.distance, min_fixes=self.min_fixes)
        self.levers = {}  # fix frame -> (x, y) in base_frame
        self.navsat_ready = False
        self.done = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.from_ll = self.create_client(FromLL, 'fromLL')
        self.set_pose = self.create_publisher(PoseWithCovarianceStamped, 'set_pose', 1)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.create_subscription(Odometry, 'odometry/gps', self.on_navsat_output, 10)
        self.get_logger().info(
            f'resetting the EKF from the GNSS track after {self.distance:g} m of odometry')

    def on_navsat_output(self, _):
        self.navsat_ready = True

    def on_odom(self, message):
        pose = message.pose.pose
        self.track.add(seconds(message.header.stamp), pose.position.x, pose.position.y,
                       yaw_of(pose.orientation))

    def lever(self, frame):
        """Return the fix frame's (x, y) in base_frame, or None until tf has it."""
        if frame not in self.levers:
            try:
                transform = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except tf2_ros.TransformException as error:
                self.get_logger().warn(f'no {self.base_frame} -> {frame} yet: {error}',
                                       throttle_duration_sec=10.0)
                return None
            self.levers[frame] = (transform.transform.translation.x,
                                  transform.transform.translation.y)
        return self.levers[frame]

    def on_fix(self, fix):
        if self.done or not self.navsat_ready or not has_position(fix):
            return
        stamp = seconds(fix.header.stamp)
        pose = self.track.pose_at(stamp)
        if pose is None:
            self.get_logger().warn('no odometry at the stamp of a fix',
                                   throttle_duration_sec=10.0)
            return
        lever = self.lever(fix.header.frame_id or self.base_frame)
        if lever is None:
            return
        if not self.from_ll.service_is_ready():
            self.get_logger().warn('navsat_transform\'s fromLL is not offered',
                                   throttle_duration_sec=10.0)
            return
        request = FromLL.Request()
        request.ll_point.latitude = fix.latitude
        request.ll_point.longitude = fix.longitude
        antenna_odom = antenna_position(pose, lever)
        driven = self.track.distance
        future = self.from_ll.call_async(request)
        future.add_done_callback(
            lambda done: self.on_fix_in_map(done, antenna_odom, pose, fix.header.stamp, driven))

    def on_fix_in_map(self, future, antenna_odom, pose, stamp, driven):
        if self.done or future.result() is None:
            return
        point = future.result().map_point
        self.fit.add_fix(antenna_odom, (point.x, point.y), pose, stamp=stamp)
        estimate = self.fit.estimate(driven)
        if estimate is None:
            return
        self.done = True
        self.set_pose.publish(self.reset_message(estimate))
        self.get_logger().info(
            f'heading {math.degrees(estimate.heading):.1f} deg from {estimate.fixes} fixes over '
            f'{driven:.1f} m (odom turned {math.degrees(estimate.rotation):.1f} deg against '
            f'map, fit rms {estimate.residual_rms:.2f} m); EKF reset to '
            f'({estimate.x:.2f}, {estimate.y:.2f})')

    def reset_message(self, estimate):
        message = PoseWithCovarianceStamped()
        message.header.stamp = estimate.stamp
        message.header.frame_id = self.map_frame
        message.pose.pose.position.x = estimate.x
        message.pose.pose.position.y = estimate.y
        message.pose.pose.orientation.z = math.sin(estimate.heading / 2)
        message.pose.pose.orientation.w = math.cos(estimate.heading / 2)
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = self.position_variance
        # z, roll and pitch: not estimated (two_d_mode).
        covariance[14] = covariance[21] = covariance[28] = 1e-6
        covariance[35] = self.yaw_variance
        message.pose.covariance = covariance
        return message


def main():
    rclpy.init()
    node = HeadingInitialiser()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
