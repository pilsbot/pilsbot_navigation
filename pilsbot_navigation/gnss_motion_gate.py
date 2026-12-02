"""
rtabmap's GNSS input: /fix, but only once the robot has moved.

mapping.launch.py gps:=true (and so localization.launch.py
backend:=rtabmap) feeds rtabmap's gps/fix through this node. rtabmap 0.23
takes its GNSS origin from the first fix it stores with a node
(Memory::createSignature) and puts each node with a fix at that fix, as a
prior. While the robot stands, rtabmap keeps node 1 and drops every new
node (RGBD/LinearUpdate), so with every fix passed on, the origin and
node 1's prior were the fix from the start of the standing. The M8's
error drifts on a minute scale: after 70 s of standing in the sim it had
moved by about 5 m, the graph fitted node 1's stale prior against the
drive's, and rtabmap's track bent by up to 23 deg at 10 m and erred by up
to 6.9 m (pilsbot/pilsbot_navigation#19). The robot usually stands for a
while after booting.

The node passes fix on to fix_gated once the odometry (odom, the
controller's odom -> base_footprint) has been more than `threshold` metres
from its start pose (its first pose, or where it jumped to, see below),
and from then on every fix, also through later standstills: rtabmap
drops nodes while the robot stands, and the nodes after a stop carry fresh
fixes. Until then fixes are held back (dropped), also before the first
odometry.

rtabmap_slam 0.23's CoreWrapper attaches to a node only the fix nearest to
the node's stamp, and only within one detection period (1 s at
Rtabmap/DetectionRate 1); it clears its fixes with every update it
processes, also one whose node RGBD/LinearUpdate then drops. Node 1, made
while the robot stands, thus gets no fix, no stale fix reaches a later
node, and the GNSS origin is a fix from the first node after the gate
opened (rtabmap_origin.py finds it from any prior).

threshold (0.5 m) is the heading initialiser's pair spacing
(track_heading.py), at which it counts the antenna at a new place.
Standing odometry does not move at all (wheel encoders, no GNSS), so the
threshold need not cover noise. The cost: rtabmap's first fix, and so its
placement in map (rtabmap_map_offset's min_track, 5 m of fixes), come one
rtabmap node interval after the gate opened, not with node 1. That is
about 1 s (0.6-1.3 m into the drive in the sim) when rtabmap updates at
its detection rate, but longer when it updates slowly: starved of images
(pilsbot/pilsbot_navigation#7), at 0.05-0.25 updates per sim s, the origin
fix came 0.6-22 m into the drive and rtabmap_map was placed after 8-43 m,
against 7-10 m in 6 of 8 routes without the gate at similar rates. The
robot's rtabmap may run slowly too.

The gate measures the odometry against its start pose, so a jump of the
odometry while the robot stands must not open it: a controller reset
(acker_diff_controller's reset() on deactivate/activate sets the odometry
back to 0), or a bag that loops. One step between two odometry messages
longer than the threshold is such a jump (the robot does not drive 0.5 m
between two messages of the controller): the start pose moves to the new
position, with a warning. Non-finite positions are ignored. Once open the
gate stays open, jumps or not.

While fixes arrive but no odometry has (tf-only odometry, a bag without
odom), rtabmap gets no GNSS at all: after NO_ODOMETRY_WARNING_AFTER fixes
held back that way the node warns, throttled.

Other readers of /fix (navsat_transform, first_fix_datum, the heading
initialiser, rtabmap_map_offset, recording) read /fix itself.

Topics (relative; the launch file remaps them): odom, fix in; fix_gated out.
"""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

from pilsbot_navigation.spinning import spin_until_shutdown

# m: the heading initialiser's pair spacing (TrackHeading).
DEFAULT_THRESHOLD = 0.5
# Fixes held back before any odometry after which the node warns (about
# 10 s of the M8's 1 Hz).
NO_ODOMETRY_WARNING_AFTER = 10


class MotionGate:
    """
    Opens once the odometry is more than `threshold` metres from its start pose; stays open.

    A step longer than `threshold` between two positions is a jump (a reset,
    a looping bag): the start pose moves to the new position. Non-finite
    positions are ignored.
    """

    def __init__(self, threshold=DEFAULT_THRESHOLD):
        if not (math.isfinite(threshold) and threshold > 0.0):
            raise ValueError(f'threshold must be a positive distance in metres, not {threshold}')
        self.threshold = threshold
        self.start = None  # (x, y) of the first odometry, or of the latest jump
        self.last = None  # (x, y) of the latest finite odometry
        self.moved = 0.0  # m from start, at the latest finite odometry
        self.jumps = 0
        self.ignored = 0  # non-finite positions
        self.is_open = False

    def odometry(self, x, y):
        """Take an odometry position; return whether it opened the gate."""
        if not (math.isfinite(x) and math.isfinite(y)):
            self.ignored += 1
            return False
        if self.start is None:
            self.start = (x, y)
        elif math.hypot(x - self.last[0], y - self.last[1]) > self.threshold:
            self.jumps += 1
            if not self.is_open:
                self.start = (x, y)
        self.last = (x, y)
        self.moved = math.hypot(x - self.start[0], y - self.start[1])
        if self.is_open or not self.moved > self.threshold:
            return False
        self.is_open = True
        return True


class GnssMotionGate(Node):

    def __init__(self, **kwargs):
        super().__init__('gnss_motion_gate', **kwargs)
        self.gate = MotionGate(self.declare_parameter('threshold', DEFAULT_THRESHOLD).value)
        self.held_back = 0
        self.passed = 0
        self.output = self.create_publisher(NavSatFix, 'fix_gated', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.get_logger().info(
            f'passing fixes on once the odometry has moved {self.gate.threshold:g} m')

    def on_odom(self, message):
        position = message.pose.pose.position
        jumps = self.gate.jumps
        opened = self.gate.odometry(position.x, position.y)
        if self.gate.jumps > jumps and not self.gate.is_open:
            self.get_logger().warn(
                f'the odometry jumped to ({position.x:.2f}, {position.y:.2f}) (a controller '
                'reset, or a looping bag?): measuring the motion from there')
        if opened:
            self.get_logger().info(
                f'the robot moved {self.gate.moved:.2f} m from its start pose: passing every '
                f'fix on from now on ({self.held_back} held back while it stood)')

    def missing_odometry(self):
        """Return whether fixes have been held back long without any odometry."""
        return self.gate.start is None and self.held_back >= NO_ODOMETRY_WARNING_AFTER

    def on_fix(self, fix):
        if not self.gate.is_open:
            self.held_back += 1
            if self.missing_odometry():
                self.get_logger().warn(
                    f'{self.held_back} fixes held back and no odometry yet: rtabmap gets no '
                    'GNSS until the odometry on odom has moved '
                    f'{self.gate.threshold:g} m', throttle_duration_sec=30.0)
            return
        self.passed += 1
        self.output.publish(fix)


def main():
    rclpy.init()
    spin_until_shutdown(GnssMotionGate())
