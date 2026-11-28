# Frame test of /camera/points, headless, run once per pipeline
# (cloud:=depth and cloud:=stereo).
#
# pilsbot_simulation's sim.launch.py in its flat world with the cameras, a
# textured target (test/models/frame_test_target) spawned 3 m ahead of the
# robot, and perception.launch.py. Every point of the cloud is transformed
# with tf into base_footprint at the cloud's stamp and must lie on the
# target's front face within 5 cm: the face's x, and its outline in y and z.
# The face is an L with the high part on the left, so a mirrored or rotated
# cloud fails.
#
# The robot stands still at the origin, so base_footprint is the world frame.
#
# Needs Gazebo Fortress (ign), ros_gz, gz_ros2_control and pilsbot_simulation,
# and takes a few minutes per pipeline. It is skipped where they are missing,
# or with PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo`
# leaves it out as well.
from pathlib import Path
import sys
import time
import unittest

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import numpy as np
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import gazebo_unavailable, launch_file, NothingLeftBehind, \
    partition_actions  # noqa: E402, I100

MODELS = Path(__file__).resolve().parent / 'models'
TARGET = MODELS / 'frame_test_target' / 'model.sdf'

# The target's front face (model.sdf), spawned at x = FACE_X: an L of two
# rectangles (y0, y1, z0, z1) in the plane x = FACE_X.
FACE_X = 3.0
LOW = (-0.8, 0.8, 0.0, 0.5)
TOWER = (0.0, 0.8, 0.5, 1.0)
TOLERANCE = 0.05

# Points that count: above the ground and nearer than the flat world's other
# boxes (12 m ahead, 4 m ahead and 6 m to the left, out of view).
ABOVE_GROUND = 0.05
MAX_RANGE = 6.0
# Spike (pilsbot/pilsbot_simulation#4): 100.0 % within 5 cm for both
# pipelines; the stereo cloud's edges are smeared by a few cm.
ON_FACE_SHARE = 0.99
CLOUDS = 3
# A cloud that sees the target has some 10^5 points on it.
MIN_POINTS = 1000

LEFT_OPTICAL_FRAME = 'oak_left_camera_optical_frame'

# Wall-clock limit: with the cameras the sim runs at about 0.2-0.5 of real
# time, and the robot spawns only once Gazebo runs.
CLOUD_TIMEOUT = 400.0


@launch_testing.parametrize('cloud', ['depth', 'stereo'])
@unittest.skipIf(gazebo_unavailable() is not None, gazebo_unavailable())
@pytest.mark.launch_test
def generate_test_description(cloud):
    return LaunchDescription(partition_actions() + [
        # model:// in the target's texture.
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(MODELS)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(MODELS)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file('pilsbot_simulation', 'sim.launch.py'))),
            launch_arguments={'gui': 'false', 'foxglove': 'false',
                              'cameras': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-file', str(TARGET), '-name', 'frame_test_target',
                        '-x', str(FACE_X), '-y', '0', '-z', '0']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'perception.launch.py'))),
            launch_arguments={'cloud': cloud, 'use_sim_time': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ]), {'cloud': cloud}


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def outside(points, rectangle):
    """Distance of each point's (y, z) from the rectangle, 0 inside."""
    y0, y1, z0, z1 = rectangle
    dy = np.maximum(np.maximum(y0 - points[:, 1], points[:, 1] - y1), 0.0)
    dz = np.maximum(np.maximum(z0 - points[:, 2], points[:, 2] - z1), 0.0)
    return np.hypot(dy, dz)


def in_region(points, y0, y1, z0, z1):
    return (points[:, 1] > y0) & (points[:, 1] < y1) & (points[:, 2] > z0) & (points[:, 2] < z1)


def summary(points):
    if len(points) == 0:
        return 'no points'
    return ', '.join(
        f'{axis} p1 {np.percentile(points[:, i], 1):+.3f} median '
        f'{np.median(points[:, i]):+.3f} p99 {np.percentile(points[:, i], 99):+.3f}'
        for i, axis in enumerate('xyz'))


class TestFrame(unittest.TestCase):
    """Runs in name order: the first test waits for the clouds."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'frame_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60))
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer, cls.node)
        cls.clouds = []
        # depth_image_proc publishes best effort.
        cls.subscription = cls.node.create_subscription(
            PointCloud2, '/camera/points', cls.clouds.append, qos_profile_sensor_data)
        cls.frames = set()
        cls.received = 0
        cls.points = []  # per cloud that sees the target, in base_footprint
        cls.collected = False

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def in_base_footprint(self, cloud):
        transform = self.tf_buffer.lookup_transform(
            'base_footprint', cloud.header.frame_id, Time.from_msg(cloud.header.stamp),
            timeout=Duration(seconds=1.0))
        rotation = rotation_matrix(transform.transform.rotation)
        t = transform.transform.translation
        points = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'),
                                                skip_nans=True)
        points = points[np.isfinite(points).all(axis=1)]
        return points @ rotation.T + np.array([t.x, t.y, t.z])

    def counted(self, points):
        return points[(points[:, 2] > ABOVE_GROUND) &
                      (np.hypot(points[:, 0], points[:, 1]) < MAX_RANGE)]

    def collect(self):
        """Wait for CLOUDS clouds that see the target (it may spawn after the robot)."""
        # Once per run: the tests after a failed wait fail at once.
        type(self).collected = True
        deadline = time.monotonic() + CLOUD_TIMEOUT
        while len(self.points) < CLOUDS and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            while self.clouds:
                cloud = self.clouds.pop(0)
                type(self).received += 1
                self.frames.add(cloud.header.frame_id)
                try:
                    points = self.counted(self.in_base_footprint(cloud))
                except tf2_ros.TransformException as error:
                    self.node.get_logger().info(f'cloud skipped: {error}')
                    continue
                if len(points) >= MIN_POINTS:
                    self.points.append(points)

    def face_points(self):
        if not self.collected:
            self.collect()
        self.assertGreaterEqual(
            len(self.points), CLOUDS,
            f'fewer than {CLOUDS} clouds with {MIN_POINTS} points above the ground within '
            f'{CLOUD_TIMEOUT} s ({self.received} clouds received, frames: '
            f'{sorted(self.frames)})')
        return np.vstack(self.points)

    def test_1_the_cloud_is_in_the_left_cameras_optical_frame(self, cloud):
        # depth: the depth image is aligned to the left camera; stereo: the
        # points are in the left camera.
        self.face_points()

        self.assertEqual(self.frames, {LEFT_OPTICAL_FRAME})

    def test_2_points_lie_on_the_targets_front_face(self, cloud):
        points = self.face_points()

        off_plane = np.abs(points[:, 0] - FACE_X)
        off_outline = np.minimum(outside(points, LOW), outside(points, TOWER))
        on_face = (off_plane <= TOLERANCE) & (off_outline <= TOLERANCE)

        self.assertGreaterEqual(
            on_face.mean(), ON_FACE_SHARE,
            f'{cloud}: {on_face.mean():.1%} of {len(points)} points within {TOLERANCE} m of '
            f'the face; x error mean {np.mean(points[:, 0] - FACE_X):+.4f} m, '
            f'|x error| p95 {np.percentile(off_plane, 95):.4f} m; {summary(points)}')

    def test_3_the_face_is_neither_mirrored_nor_rotated(self, cloud):
        # The tower stands on the left (+y) half. Mirrored in y it would be on
        # the right; upside down, the low part's right half would be missing.
        points = self.face_points()
        share = {
            'tower': in_region(points, 0.1, 0.7, 0.6, 0.9).mean(),
            'low, right half': in_region(points, -0.7, -0.1, 0.1, 0.4).mean(),
            'above the low right half': in_region(points, -0.7, -0.1, 0.6, 0.9).mean(),
        }
        message = f'{cloud}: shares {share}; {summary(points)}'

        self.assertGreater(share['tower'], 0.05, message)
        self.assertGreater(share['low, right half'], 0.05, message)
        self.assertLess(share['above the low right half'], 0.005, message)


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
