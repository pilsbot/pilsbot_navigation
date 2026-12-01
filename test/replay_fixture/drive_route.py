#!/usr/bin/env python3
"""
Drive the replay fixture's route in the sim and publish its ground truth.

Started by record_fixture.launch.py next to sim.launch.py and the recorder.
The route (ROUTE) ends each phase by sim time, odometry distance or
odometry yaw, not by wall time. It sets the steering at standstill, the
way the committed fixture was recorded; steering changes at speed are fine
in the sim since pilsbot/pilsbot_simulation#22 (the robot had hit the flat
world's camera boxes), and routes with them are pilsbot_navigation#12's.

Ground truth: Gazebo's poses of the world's models (bridged to
GROUND_TRUTH_INPUT as tf2_msgs/TFMessage, without stamps) are cut down to
the robot's model, stamped with the sim clock on arrival and published on
/ground_truth/pilsbot (geometry_msgs/PoseStamped in Gazebo's world frame,
which is east-north at the site origin like map), at most GROUND_TRUTH_RATE
per second, so the bag stays small.

Exits 0 once the route is driven, 1 when a phase does not complete.
"""
import math
import sys
import time

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage

MODEL = 'pilsbot'
GROUND_TRUTH_INPUT = '/ground_truth/poses'
GROUND_TRUTH_OUTPUT = '/ground_truth/pilsbot'
GROUND_TRUTH_RATE = 50.0  # Hz, sim time
COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
STEERING_AUTHORITY = 1.0
SPEED = 1.0
# Left turn at 1 m/s (negative is left), the angle the spike's block route
# turned with (pilsbot/pilsbot_simulation#19).
LEFT = -0.111
# Commands per second (wall clock).
COMMAND_RATE = 20.0

# (kind, end, steering): 'stand' for `end` seconds of sim time at speed 0,
# 'straight' for `end` metres of odometry, 'turn' for `end` degrees of
# odometry yaw, at SPEED. Spawned heading west on the main road's northern
# lane at (20, 1.8): the first stand lets the controllers activate (5 s) and
# the localisation take in the first fixes. Then west to the crossing with
# the north-south street (x = -13.2), a left turn there onto it, south. The
# turn phase ends at 75 deg: braking with the steering held turns the robot
# by another 15 deg or so.
ROUTE = [
    ('stand', 10.0, 0.0),
    ('straight', 27.0, 0.0),
    ('stand', 3.0, 0.0),
    ('stand', 4.0, LEFT),
    ('turn', 75.0, LEFT),
    ('stand', 3.0, LEFT),
    ('stand', 4.0, 0.0),
    ('straight', 10.0, 0.0),
    ('stand', 3.0, 0.0),
]

ODOM_TIMEOUT = 180.0  # wall seconds until the first /odom
PHASE_TIMEOUT = 120.0  # wall seconds per phase


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class RouteDriver(Node):

    def __init__(self):
        super().__init__('replay_fixture_driver',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.odom = None
        self.driven = 0.0
        self.last_position = None
        self.last_truth = None
        self.truth = None
        self.last_command = 0.0
        self.command = self.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        self.ground_truth = self.create_publisher(PoseStamped, GROUND_TRUTH_OUTPUT, 50)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(TFMessage, GROUND_TRUTH_INPUT, self.on_ground_truth, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, message):
        position = message.pose.pose.position
        if self.last_position is not None:
            self.driven += math.hypot(position.x - self.last_position[0],
                                      position.y - self.last_position[1])
        self.last_position = (position.x, position.y)
        self.odom = message

    def on_ground_truth(self, message):
        now = self.get_clock().now()
        seconds = now.nanoseconds * 1e-9
        if seconds <= 0.0:
            return
        if self.last_truth is not None and seconds - self.last_truth < 1.0 / GROUND_TRUTH_RATE:
            return
        for transform in message.transforms:
            if transform.child_frame_id != MODEL:
                continue
            pose = PoseStamped()
            pose.header.stamp = now.to_msg()
            pose.header.frame_id = 'world'
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            self.ground_truth.publish(pose)
            self.truth = pose
            self.last_truth = seconds

    def send(self, speed, steering):
        if time.monotonic() - self.last_command < 1.0 / COMMAND_RATE:
            return
        self.last_command = time.monotonic()
        message = AckermannDriveStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.drive.speed = speed
        message.drive.steering_angle = steering
        message.drive.steering_angle_velocity = STEERING_AUTHORITY
        self.command.publish(message)

    def spin_until(self, condition, timeout, every=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if every is not None:
                every()
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def run_phase(self, kind, end, steering):
        start_time, start_driven = self.now(), self.driven
        turned = [0.0, yaw_of(self.odom.pose.pose.orientation)]

        def turn_progress():
            yaw = yaw_of(self.odom.pose.pose.orientation)
            turned[0] += angle_difference(yaw, turned[1])
            turned[1] = yaw
            return abs(math.degrees(turned[0]))

        if kind == 'stand':
            done = lambda: self.now() - start_time >= end  # noqa: E731
            speed = 0.0
        elif kind == 'straight':
            done = lambda: self.driven - start_driven >= end  # noqa: E731
            speed = SPEED
        else:
            done = lambda: turn_progress() >= end  # noqa: E731
            speed = SPEED
        return self.spin_until(done, PHASE_TIMEOUT, lambda: self.send(speed, steering))

    def log_truth(self, label):
        if self.truth is None:
            self.get_logger().info(f'{label}: no ground truth yet')
            return
        p = self.truth.pose
        self.get_logger().info(
            f'{label}: odometry {self.driven:.2f} m; ground truth ({p.position.x:.2f}, '
            f'{p.position.y:.2f}), yaw {math.degrees(yaw_of(p.orientation)):.1f} deg')

    def drive(self):
        if not self.spin_until(lambda: self.odom is not None and self.now() > 0.0,
                               ODOM_TIMEOUT):
            self.get_logger().error('no /odom or no /clock')
            return False
        if not self.spin_until(lambda: self.truth is not None, 30.0):
            self.get_logger().error(f'no ground truth on {GROUND_TRUTH_INPUT}')
            return False
        for phase in ROUTE:
            if not self.run_phase(*phase):
                self.log_truth(f'{phase} did not complete')
                return False
            self.log_truth(f'{phase} done')
        self.spin_until(lambda: False, 1.0, lambda: self.send(0.0, 0.0))
        return True


def main():
    rclpy.init()
    node = RouteDriver()
    try:
        ok = node.drive()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
