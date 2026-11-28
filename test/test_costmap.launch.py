# Costmap test, headless: the local costmap marks a box in front of the robot.
#
# pilsbot_simulation's sim.launch.py in its flat world with the cameras, a
# box (test/models/costmap_test_box) spawned 2 m ahead of the robot,
# perception.launch.py (cloud:=depth) and local_costmap.launch.py. The local
# costmap's grid must mark the box's front face lethal and mark nothing lethal
# elsewhere (the ground in front of the box included), and the box's
# inflation must end at the inflation radius.
#
# The grid is in odom, whose origin is the front pivot's start position, one
# wheelbase ahead of base_footprint (ADR 0002). The test takes the cells into
# base_footprint with tf, so the box's position is relative to the robot.
#
# Needs Gazebo Fortress (ign), ros_gz, gz_ros2_control and pilsbot_simulation,
# and takes a few minutes. It is skipped where they are missing, or with
# PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo` leaves
# it out as well.
from pathlib import Path
import sys
import time
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import gazebo_unavailable, launch_file, NothingLeftBehind, \
    partition_actions  # noqa: E402, I100

BOX = Path(__file__).resolve().parent / 'models' / 'costmap_test_box' / 'model.sdf'

# Positions are in base_footprint (the robot stands at the world's origin).
# The box (model.sdf), spawned with its front face at x = BOX_X: it fills
# x in [BOX_X, BOX_X + 0.4], y in [-0.4, 0.4]. The OAK (some 0.82 m ahead of
# base_footprint) sees the floor from about x = 1.45 on, so the floor in front
# of the box is in view.
BOX_X = 2.0
BOX_OUTLINE = (BOX_X, BOX_X + 0.4, -0.4, 0.4)  # x0, x1, y0, y1
# A cell's centre is within half a cell (0.025 m) of what it covers; the
# depth cloud of the face is exact in the sim.
MARGIN = 0.1
# Rows across the face, clear of its edges, each with a lethal cell near the
# face: a cell apart, y = -0.3, -0.25, ... 0.3.
FACE_ROWS = np.linspace(-0.3, 0.3, 13)
# Between the robot (its footprint ends at x = 0.83) and the box, out of the
# inflation radius (0.55 m) around the face: cost 0. The OAK does not see this
# floor, so it holds no data (see test_3).
FREE = (1.0, BOX_X - 0.55 - 0.05, -0.4, 0.4)

# nav2_costmap_2d's OccupancyGrid values: LETHAL_OBSTACLE (254) is 100,
# FREE_SPACE 0.
LETHAL = 100

GRID_TOPIC = '/costmap/costmap'

# Wall-clock limit: with the cameras the sim runs at about 0.2-0.5 of real
# time, and the robot spawns only once Gazebo runs.
GRID_TIMEOUT = 400.0


@unittest.skipIf(gazebo_unavailable() is not None, gazebo_unavailable())
@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription(partition_actions() + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file('pilsbot_simulation', 'sim.launch.py'))),
            launch_arguments={'gui': 'false', 'foxglove': 'false',
                              'cameras': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-file', str(BOX), '-name', 'costmap_test_box',
                        '-x', str(BOX_X), '-y', '0', '-z', '0']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'perception.launch.py'))),
            launch_arguments={'cloud': 'depth', 'use_sim_time': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'local_costmap.launch.py'))),
            launch_arguments={'use_sim_time': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(q):
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Grid:
    """An OccupancyGrid's cell values and its cells' centres in base_footprint."""

    def __init__(self, message, robot):
        """robot: the transform odom (the grid's frame) -> base_footprint."""
        info = message.info
        self.frame = message.header.frame_id
        self.resolution = info.resolution
        self.values = np.array(message.data, dtype=np.int16).reshape(info.height, info.width)
        origin = info.origin.position
        x, y = np.meshgrid(origin.x + (np.arange(info.width) + 0.5) * info.resolution,
                           origin.y + (np.arange(info.height) + 0.5) * info.resolution)
        t = robot.transform.translation
        yaw = yaw_of(robot.transform.rotation)
        dx, dy = x - t.x, y - t.y
        self.x = np.cos(yaw) * dx + np.sin(yaw) * dy
        self.y = -np.sin(yaw) * dx + np.cos(yaw) * dy
        self.robot = (t.x, t.y, yaw)

    def region(self, x0, x1, y0, y1):
        """Mask of the cells whose centre is in the rectangle."""
        return (self.x >= x0) & (self.x <= x1) & (self.y >= y0) & (self.y <= y1)

    def lethal_cells(self):
        lethal = self.values == LETHAL
        return np.column_stack([self.x[lethal], self.y[lethal]])

    def face_rows_marked(self):
        """Per row across the face: whether a cell near the face is lethal."""
        lethal_near_face = (self.values == LETHAL) & (np.abs(self.x - BOX_X) <= MARGIN)
        return np.array([
            (lethal_near_face & (np.abs(self.y - row) <= 0.6 * self.resolution)).any()
            for row in FACE_ROWS])


def describe(grid):
    robot = 'base_footprint at ({:+.3f}, {:+.3f}, yaw {:+.3f}) in '.format(*grid.robot)
    lethal = grid.lethal_cells()
    if len(lethal) == 0:
        return f'{robot}{grid.frame}: no lethal cells'
    return (f'{robot}{grid.frame}: {len(lethal)} lethal cells (base_footprint) in x '
            f'[{lethal[:, 0].min():+.2f}, {lethal[:, 0].max():+.2f}], y '
            f'[{lethal[:, 1].min():+.2f}, {lethal[:, 1].max():+.2f}]')


class TestCostmap(unittest.TestCase):
    """Runs in name order: the first test waits for the grid."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('costmap_test')
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer, cls.node)
        cls.grids = []
        # The costmap publishes its grid latched (transient local, reliable).
        cls.subscription = cls.node.create_subscription(
            OccupancyGrid, GRID_TOPIC, cls.grids.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.received = 0
        cls.grid = None
        cls.waited = False

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for_the_box(self):
        """Wait for a grid that marks every row across the face; else keep the last one."""
        # Once per run: the tests after a failed wait use the last grid.
        type(self).waited = True
        deadline = time.monotonic() + GRID_TIMEOUT
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            while self.grids:
                message = self.grids.pop(0)
                type(self).received += 1
                try:
                    # The robot stands still: the latest transform will do.
                    robot = self.tf_buffer.lookup_transform(
                        message.header.frame_id, 'base_footprint', Time())
                except tf2_ros.TransformException as error:
                    self.node.get_logger().info(f'grid skipped: {error}')
                    continue
                type(self).grid = Grid(message, robot)
                if self.grid.face_rows_marked().all():
                    return

    def marked_grid(self):
        if not self.waited:
            self.wait_for_the_box()
        self.assertIsNotNone(self.grid, f'no grid on {GRID_TOPIC} within {GRID_TIMEOUT} s')
        return self.grid

    def test_1_the_box_face_is_lethal(self):
        grid = self.marked_grid()
        marked = grid.face_rows_marked()

        self.assertTrue(
            marked.all(),
            f'{marked.sum()} of {len(marked)} rows across the face (y '
            f'{FACE_ROWS[0]:+.2f} to {FACE_ROWS[-1]:+.2f}) have a '
            f'lethal cell within {MARGIN} m of x = {BOX_X} after {self.received} grids; '
            f'{describe(grid)}')

    def test_2_nothing_but_the_box_is_lethal(self):
        # The ground in front of the box (the floor the OAK sees, x 1.45 to
        # 2.0), a rotated or shifted cloud, or the robot itself would mark
        # cells elsewhere. Not a cloud mirrored left-right: the box is centred
        # on y = 0, so that marks the same cells. test_frame.launch.py covers
        # mirroring.
        grid = self.marked_grid()
        x0, x1, y0, y1 = BOX_OUTLINE
        lethal = grid.lethal_cells()
        elsewhere = lethal[(lethal[:, 0] < x0 - MARGIN) | (lethal[:, 0] > x1 + MARGIN) |
                           (lethal[:, 1] < y0 - MARGIN) | (lethal[:, 1] > y1 + MARGIN)]

        self.assertEqual(len(elsewhere), 0,
                         f'lethal cells outside the box, e.g. {elsewhere[:5].tolist()}; '
                         f'{describe(grid)}')

    def test_3_nothing_inflates_into_the_space_in_front_of_the_box(self):
        # A guard against inflation from wrong marks, not a check that the
        # camera saw free floor: the OAK does not see FREE, and the local
        # costmap does not track unknown space, so FREE has cost 0 with no
        # data at all (test_1 fails then). It fails when the box inflates
        # beyond the inflation radius, or when marks elsewhere (the ground
        # further out, the robot itself) inflate into the band.
        grid = self.marked_grid()
        values = grid.values[grid.region(*FREE)]

        self.assertGreater(values.size, 0)
        self.assertEqual(int(values.max()), 0,
                         f'costs in x [{FREE[0]}, {FREE[1]}], y [{FREE[2]}, {FREE[3]}]: '
                         f'{np.unique(values).tolist()}; {describe(grid)}')


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
