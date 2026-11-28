# Costmap test, headless: the local costmap marks a box in front of the robot.
#
# pilsbot_simulation's sim.launch.py in its flat world with the cameras, a
# box (test/models/costmap_test_box) spawned 2 m ahead of the robot,
# perception.launch.py (cloud:=depth) and local_costmap.launch.py. The local
# costmap's grid must mark the box's front face lethal, mark nothing lethal
# elsewhere (the ground in front of the box included), and leave the space
# between the robot and the box free.
#
# The robot stands still at the origin, so odom, the costmap's global frame,
# is the world frame.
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import gazebo_unavailable, launch_file, NothingLeftBehind, \
    partition_actions  # noqa: E402, I100

BOX = Path(__file__).resolve().parent / 'models' / 'costmap_test_box' / 'model.sdf'

# The box (model.sdf), spawned with its front face at x = BOX_X: it fills
# x in [BOX_X, BOX_X + 0.4], y in [-0.4, 0.4]. The OAK (some 0.82 m ahead of
# base_footprint) sees the floor from about x = 1.5 on, so the floor in front
# of the box is in view.
BOX_X = 2.0
BOX_OUTLINE = (BOX_X, BOX_X + 0.4, -0.4, 0.4)  # x0, x1, y0, y1
# A cell's centre is within half a cell (0.025 m) of what it covers; the
# depth cloud of the face is exact in the sim.
MARGIN = 0.1
# Rows across the face, clear of its edges, each with a lethal cell near the
# face.
FACE_ROWS = (-0.3, 0.3)
# Between the robot (its footprint ends at x = 0.83) and the box, out of the
# inflation radius (0.55 m) around the face: free (cost 0).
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


class Grid:
    """An OccupancyGrid as cell values and the cells' centres in its frame."""

    def __init__(self, message):
        info = message.info
        self.frame = message.header.frame_id
        self.values = np.array(message.data, dtype=np.int16).reshape(info.height, info.width)
        resolution = info.resolution
        origin = info.origin.position
        self.x = origin.x + (np.arange(info.width) + 0.5) * resolution
        self.y = origin.y + (np.arange(info.height) + 0.5) * resolution

    def region(self, x0, x1, y0, y1):
        """Mask of the cells whose centre is in the rectangle."""
        xs = (self.x >= x0) & (self.x <= x1)
        ys = (self.y >= y0) & (self.y <= y1)
        return ys[:, np.newaxis] & xs[np.newaxis, :]

    def lethal_cells(self):
        rows, columns = np.nonzero(self.values == LETHAL)
        return np.column_stack([self.x[columns], self.y[rows]])

    def face_rows_marked(self):
        """Per row across the face: whether a cell near the face is lethal."""
        near_face = (self.x >= BOX_X - MARGIN) & (self.x <= BOX_X + MARGIN)
        rows = (self.y >= FACE_ROWS[0]) & (self.y <= FACE_ROWS[1])
        return (self.values[rows][:, near_face] == LETHAL).any(axis=1)


def describe(grid):
    lethal = grid.lethal_cells()
    if len(lethal) == 0:
        return f'frame {grid.frame}: no lethal cells'
    return (f'frame {grid.frame}: {len(lethal)} lethal cells in x '
            f'[{lethal[:, 0].min():+.2f}, {lethal[:, 0].max():+.2f}], y '
            f'[{lethal[:, 1].min():+.2f}, {lethal[:, 1].max():+.2f}]')


class TestCostmap(unittest.TestCase):
    """Runs in name order: the first test waits for the grid."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('costmap_test')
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
        """The first grid that marks every row across the face (or the last one)."""
        # Once per run: the tests after a failed wait use the last grid.
        type(self).waited = True
        deadline = time.monotonic() + GRID_TIMEOUT
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            while self.grids:
                type(self).received += 1
                type(self).grid = Grid(self.grids.pop(0))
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
            f'{marked.sum()} of {len(marked)} rows across the face (y {FACE_ROWS}) have a '
            f'lethal cell within {MARGIN} m of x = {BOX_X} after {self.received} grids; '
            f'{describe(grid)}')

    def test_2_nothing_but_the_box_is_lethal(self):
        # The ground in front of the box, a mirrored or rotated cloud, or the
        # robot itself would mark cells elsewhere.
        grid = self.marked_grid()
        x0, x1, y0, y1 = BOX_OUTLINE
        lethal = grid.lethal_cells()
        elsewhere = lethal[(lethal[:, 0] < x0 - MARGIN) | (lethal[:, 0] > x1 + MARGIN) |
                           (lethal[:, 1] < y0 - MARGIN) | (lethal[:, 1] > y1 + MARGIN)]

        self.assertEqual(len(elsewhere), 0,
                         f'lethal cells outside the box, e.g. {elsewhere[:5].tolist()}; '
                         f'{describe(grid)}')

    def test_3_the_space_in_front_of_the_box_is_free(self):
        grid = self.marked_grid()
        values = grid.values[grid.region(*FREE)]

        self.assertGreater(values.size, 0)
        self.assertEqual(int(values.max()), 0,
                         f'costs in x [{FREE[0]}, {FREE[1]}], y [{FREE[2]}, {FREE[3]}]: '
                         f'{np.unique(values).tolist()}; {describe(grid)}')


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
