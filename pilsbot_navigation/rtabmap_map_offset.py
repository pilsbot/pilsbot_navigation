"""
map -> rtabmap_map for localization.launch.py backend:=rtabmap.

rtabmap with GNSS priors (mapping.launch.py gps:=true map_frame:=rtabmap_map)
maps in rtabmap_map: east-north at its GNSS origin, a fix near where it
started. map is east-north at the site origin (navsat_transform's datum).
Both point east, so map -> rtabmap_map is a translation: fromLL of rtabmap's
GNSS origin, yaw 0 (agreed after the M3 spike, pilsbot/pilsbot_navigation#9).
This node publishes it on /tf_static, the only link between the two; rtabmap
publishes rtabmap_map -> odom, the controller odom -> base_footprint.

- The origin comes from rtabmap's graph (get_map_data; rtabmap_origin.py
  has how): node 1's fix in a new database, the newest session's origin in
  a continued one. Not from the first /fix this node sees.
- The offset is published only once the session's nodes with fixes span
  min_track metres of odometry: before that rtabmap's heading is not fixed
  by the GNSS (the spike: 16 deg off after 2 m, 8 deg after 4 m). While the
  robot stands, node 1 alone already has a fix.
- It is checked again every recheck_period seconds and moved when the
  origin moves (a new session, a reset map, a new datum).

navsat_transform_node (robot_localization 3.5.5) computes its transform,
and so answers fromLL and toLL, only after one message on
odometry/filtered, from which it takes the frame names; with a datum, the
message's pose does not matter. Until navsat answers toLL, this node
publishes such a message without a position (NaN) once per check_period.
navsat then publishes one /gps/filtered with NaN latitude and longitude.
Once the offset is published, the node publishes the robot's pose in map
(map -> base_footprint from tf) on odometry/filtered at up to `rate` Hz,
one message per new transform: navsat_transform's /gps/filtered. tf has no
covariance: the message carries nominal ones (position_variance, the
GNSS's; yaw_variance).

Topics and services (relative; the launch file remaps them):
odometry/filtered out; get_map_data (rtabmap_msgs/GetMap), fromLL and toLL
called.
"""

import math
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from robot_localization.srv import FromLL, ToLL
from rtabmap_msgs.srv import GetMap
import tf2_ros
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from pilsbot_navigation.rtabmap_origin import gnss_origin

# The offset is published again when the origin's fromLL moved by more.
OFFSET_TOLERANCE = 0.01  # m


def navsat_answered(point):
    """Return whether a toLL answer is a position: navsat answers zeros without a transform."""
    return math.isfinite(point.latitude) and math.isfinite(point.longitude) and \
        (point.latitude, point.longitude) != (0.0, 0.0)


class RtabmapMapOffset(Node):

    def __init__(self, **kwargs):
        super().__init__('rtabmap_map_offset', **kwargs)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.rtabmap_frame = self.declare_parameter('rtabmap_frame', 'rtabmap_map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.min_track = self.declare_parameter('min_track', 5.0).value  # m
        self.check_period = self.declare_parameter('check_period', 1.0).value  # s
        self.recheck_period = self.declare_parameter('recheck_period', 10.0).value  # s
        self.rate = self.declare_parameter('rate', 30.0).value  # Hz, odometry/filtered
        self.position_variance = self.declare_parameter(
            'position_variance', 4.0).value  # m^2 per axis: the GNSS error
        self.yaw_variance = self.declare_parameter(
            'yaw_variance', math.radians(5.0) ** 2).value  # rad^2
        # s of wall time: a call not answered by then (rtabmap restarted, a
        # service gone) is given up and made again.
        self.call_timeout = self.declare_parameter('call_timeout', 30.0).value

        self.navsat_ready = False
        self.pending = None  # (call number, wall time) of the service call in flight
        self.calls = 0
        self.offset = None  # (x, y) published
        self.origin = None  # the GnssOrigin it was computed from
        self.last_check = None
        self.last_stamp = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.odometry = self.create_publisher(Odometry, 'odometry/filtered', 10)
        self.map_data = self.create_client(GetMap, 'get_map_data')
        self.from_ll = self.create_client(FromLL, 'fromLL')
        self.to_ll = self.create_client(ToLL, 'toLL')
        self.create_timer(self.check_period, self.check)
        self.create_timer(1.0 / self.rate, self.publish_odometry)
        self.get_logger().info(
            f'placing {self.rtabmap_frame} in {self.map_frame} at rtabmap\'s GNSS origin once '
            f'its fixes span {self.min_track:g} m')

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def call(self, client, request, done, *arguments):
        self.calls += 1
        number = self.calls
        self.pending = (number, time.monotonic())
        future = client.call_async(request)
        future.add_done_callback(
            lambda finished: self.answered(number, finished, done, *arguments))

    def answered(self, number, future, done, *arguments):
        if self.pending is None or self.pending[0] != number:
            return  # given up
        self.pending = None
        try:
            result = future.result()
        except Exception as error:  # noqa: B902 the service's failure, whatever it is
            self.get_logger().warn(f'service call failed: {error}', throttle_duration_sec=10.0)
            return
        if result is not None:
            done(result, *arguments)

    # --- navsat_transform's transform -----------------------------------------------

    def check(self):
        if self.pending is not None:
            if time.monotonic() - self.pending[1] < self.call_timeout:
                return
            self.get_logger().warn(f'no answer in {self.call_timeout:g} s: asking again')
            self.pending = None
        if not self.navsat_ready:
            self.probe_navsat()
            return
        now = self.seconds()
        if self.offset is not None and self.last_check is not None and \
                now - self.last_check < self.recheck_period:
            return
        if not self.map_data.service_is_ready():
            self.get_logger().info('waiting for rtabmap\'s get_map_data',
                                   throttle_duration_sec=10.0)
            return
        self.last_check = now
        request = GetMap.Request()
        # The current session's nodes are in rtabmap's working memory.
        request.global_map = False
        request.optimized = False
        request.graph_only = True
        self.call(self.map_data, request, self.on_map_data)

    def probe_navsat(self):
        if not self.to_ll.service_is_ready():
            self.get_logger().info('waiting for navsat_transform\'s toLL',
                                   throttle_duration_sec=10.0)
            return
        self.call(self.to_ll, ToLL.Request(), self.on_probe)

    def on_probe(self, result):
        if navsat_answered(result.ll_point):
            self.navsat_ready = True
            self.get_logger().info('navsat_transform has its transform')
            return
        self.get_logger().info(
            'navsat_transform has no transform yet (it needs its datum and an '
            'odometry/filtered message): sending the frames', throttle_duration_sec=10.0)
        self.publish_frames()

    def publish_frames(self):
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.child_frame_id = self.base_frame
        position = message.pose.pose.position
        position.x = position.y = position.z = math.nan
        message.pose.pose.orientation.w = 1.0
        self.odometry.publish(message)

    # --- rtabmap's origin and the offset ----------------------------------------------

    def on_map_data(self, result):
        origin = gnss_origin(result.data)
        if origin is None:
            self.get_logger().info('waiting for rtabmap\'s first node with a GNSS fix',
                                   throttle_duration_sec=10.0)
            return
        if origin.extent < self.min_track:
            self.get_logger().info(
                f'rtabmap\'s fixes span {origin.extent:.1f} m of {self.min_track:g} m',
                throttle_duration_sec=10.0)
            return
        request = FromLL.Request()
        request.ll_point.latitude = origin.latitude
        request.ll_point.longitude = origin.longitude
        self.call(self.from_ll, request, self.on_origin_in_map, origin)

    def on_origin_in_map(self, result, origin):
        x, y = result.map_point.x, result.map_point.y
        if not (math.isfinite(x) and math.isfinite(y)):
            self.get_logger().warn(f'fromLL of rtabmap\'s GNSS origin gave ({x}, {y})')
            return
        if self.offset is not None and \
                math.hypot(x - self.offset[0], y - self.offset[1]) <= OFFSET_TOLERANCE:
            self.origin = origin
            return
        moved = self.offset is not None
        self.publish_offset(x, y)
        self.offset, self.origin = (x, y), origin
        self.get_logger().info(
            f'{"moved " if moved else ""}{self.map_frame} -> {self.rtabmap_frame}: '
            f'({x:.2f}, {y:.2f}), rtabmap\'s GNSS origin {origin.latitude:.7f}, '
            f'{origin.longitude:.7f} (session {origin.map_id}, from node {origin.node_id}\'s '
            f'prior at ({origin.prior[0]:.2f}, {origin.prior[1]:.2f}); {origin.priors} priors '
            f'over {origin.extent:.1f} m)')

    def publish_offset(self, x, y):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.rtabmap_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(transform)

    # --- The robot's pose in map, for navsat_transform ----------------------------

    def publish_odometry(self):
        if self.offset is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except tf2_ros.TransformException as error:
            self.get_logger().debug(f'no {self.map_frame} -> {self.base_frame}: {error}')
            return
        stamp = transform.header.stamp
        if (stamp.sec, stamp.nanosec) == self.last_stamp:
            return
        self.last_stamp = (stamp.sec, stamp.nanosec)
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.map_frame
        message.child_frame_id = self.base_frame
        pose = message.pose.pose
        pose.position.x = transform.transform.translation.x
        pose.position.y = transform.transform.translation.y
        pose.position.z = transform.transform.translation.z
        pose.orientation = transform.transform.rotation
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = self.position_variance
        # z, roll and pitch: a ground robot.
        covariance[14] = covariance[21] = covariance[28] = 1e-6
        covariance[35] = self.yaw_variance
        message.pose.covariance = covariance
        self.odometry.publish(message)


def main():
    rclpy.init()
    node = RtabmapMapOffset()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
