"""
The site origin from the first GNSS fix: localization.launch.py datum:=first_fix.

Hands navsat_transform the first fix with a position as its datum through
its datum service (robot_localization/SetDatum), once: latitude and
longitude of the fix, altitude 0 (zero_altitude), yaw 0, so that map's x
axis points east as with a site file. navsat_transform's own first-fix
mode would instead take map's orientation from an absolute IMU heading,
which the BNO085's game rotation vector does not have.

If the service is not offered yet, the first fix is kept and handed over
once it is. Topics and services (relative; the launch file remaps them):
fix in; datum called.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_localization.srv import SetDatum
from sensor_msgs.msg import NavSatFix, NavSatStatus


class FirstFixDatum(Node):

    def __init__(self, **kwargs):
        super().__init__('first_fix_datum', **kwargs)
        self.first_fix = None
        self.call = None
        self.done = False
        self.datum = self.create_client(SetDatum, 'datum')
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.create_timer(0.5, self.hand_over)

    def on_fix(self, fix):
        if self.first_fix is not None:
            return
        if fix.status.status < NavSatStatus.STATUS_FIX or not math.isfinite(fix.latitude) or \
                not math.isfinite(fix.longitude):
            return
        self.first_fix = fix
        self.get_logger().info(
            f'site origin from the first fix: {fix.latitude:.7f}, {fix.longitude:.7f}')
        self.hand_over()

    def hand_over(self):
        if self.done or self.call is not None or self.first_fix is None:
            return
        if not self.datum.service_is_ready():
            self.get_logger().info('waiting for navsat_transform\'s datum service',
                                   throttle_duration_sec=10.0)
            return
        request = SetDatum.Request()
        request.geo_pose.position.latitude = self.first_fix.latitude
        request.geo_pose.position.longitude = self.first_fix.longitude
        request.geo_pose.position.altitude = 0.0
        request.geo_pose.orientation.w = 1.0
        self.call = self.datum.call_async(request)
        self.call.add_done_callback(self.on_handed_over)

    def on_handed_over(self, future):
        if future.result() is None:
            self.get_logger().error(f'setting the datum failed: {future.exception()}; '
                                    'trying again')
            self.call = None
            return
        self.done = True
        self.get_logger().info('datum set')


def main():
    rclpy.init()
    node = FirstFixDatum()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
