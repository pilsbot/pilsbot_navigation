# Mapping test, headless, run once per input (input:=depth and input:=stereo).
#
# pilsbot_simulation's sim.launch.py in its flat world with the cameras, the
# frame test's textured target (test/models/frame_test_target) 3 m ahead of
# the robot, so that the cameras see features, and mapping.launch.py with
# delete_db_on_start:=true on a temporary directory that holds an old,
# unreadable database file. rtabmap must delete it and start a new database,
# put the camera input into its map while the robot stands, add the path
# when the robot drives 0.6 m forward, be the one that publishes map -> odom,
# and its occupancy grid (/map) must mark the target and not the floor in
# front of it.
#
# Needs Gazebo Fortress (ign), ros_gz, gz_ros2_control, pilsbot_simulation
# and rtabmap, and takes a few minutes per input. It is skipped where they
# are missing, or with PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args
# -LE gazebo` leaves it out as well.
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rtabmap_msgs.msg import MapGraph
import tf2_ros
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import gazebo_unavailable, launch_file, NothingLeftBehind, \
    partition_actions  # noqa: E402, I100

MODELS = Path(__file__).resolve().parent / 'models'
TARGET = MODELS / 'frame_test_target' / 'model.sdf'
TARGET_X = 3.0
# The target's front face spans y in [-0.8, 0.8] (model.sdf).
TARGET_ROWS = np.linspace(-0.6, 0.6, 7)
# Positions relative to the robot's start (base_footprint at the world's
# origin, the map's first node). The OAK, 0.82 m ahead of base_footprint,
# sees the floor from about x = 1.45 on (test_costmap.launch.py), up to the
# target; the grid must keep it free of obstacles.
FLOOR = (1.5, TARGET_X - 0.15, -0.7, 0.7)  # x0, x1, y0, y1
# A cell's centre is within half a cell of what it covers.
MARGIN = 0.1
# nav_msgs/OccupancyGrid: 100 occupied.
OCCUPIED = 100

COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
# The gamepad's steering authority (teleop_acker_joy): the controller's
# steering loop is passive at 0.
STEERING_AUTHORITY = 1.0
SPEED = 0.3
DRIVE = 0.6
# rtabmap adds a node per 0.1 m (RGBD/LinearUpdate) at 1 Hz sim time
# (Rtabmap/DetectionRate); the last one may lag the robot by a node.
MAPPED = 0.4
# No turn, no loop: the map must follow the odometry closely.
LATERAL = 0.1
MAP_TO_ODOM_SHIFT = 0.1
MAP_TO_ODOM_YAW = 0.05

# What the temporary directory holds before the launch: not an SQLite file,
# so rtabmap can only start if delete_db_on_start deletes it (without -d it
# stops with "file is not a database").
OLD_DATABASE = b'an old map, not an SQLite database\n'
SQLITE_HEADER = b'SQLite format 3\x00'
RTABMAP_NODE = '/rtabmap/rtabmap'

# Wall-clock limits: with the cameras the sim runs at about 0.2-0.5 of real
# time, the robot spawns only once Gazebo runs, and the controllers activate
# after that. Together, with startup and shutdown, they stay below the
# CTest TIMEOUT in CMakeLists.txt for both inputs.
DATABASE_TIMEOUT = 60.0
FIRST_NODE_TIMEOUT = 400.0
DRIVE_TIMEOUT = 180.0
PATH_TIMEOUT = 120.0


def rtabmap_unavailable():
    for package in ['rtabmap_slam', 'rtabmap_sync']:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            return f'{package} is not installed'
    return None


def unavailable():
    return gazebo_unavailable() or rtabmap_unavailable()


@launch_testing.parametrize('input_', ['depth', 'stereo'])
@unittest.skipIf(unavailable() is not None, unavailable())
@pytest.mark.launch_test
def generate_test_description(input_):
    # A new map each run, away from ~/.ros/rtabmap.db. Removed with the
    # test process. The old file there must go (delete_db_on_start).
    database = tempfile.TemporaryDirectory(prefix='pilsbot_mapping_test_')
    database_path = Path(database.name) / 'rtabmap.db'
    database_path.write_bytes(OLD_DATABASE)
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
                        '-x', str(TARGET_X), '-y', '0', '-z', '0']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'mapping.launch.py'))),
            launch_arguments={'input': input_, 'use_sim_time': 'true',
                              'delete_db_on_start': 'true',
                              'database_path': str(database_path)}.items()),
        launch_testing.actions.ReadyToTest(),
    ]), {'input_': input_, 'database': database, 'database_path': database_path}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def describe(graph):
    if graph is None:
        return 'no map graph'
    poses = ', '.join(f'{i}: ({p.position.x:+.2f}, {p.position.y:+.2f})'
                      for i, p in zip(graph.poses_id, graph.poses))
    return f'{len(graph.poses)} nodes in {graph.header.frame_id}: {poses}'


class TestMapping(unittest.TestCase):
    """Runs in name order: rtabmap maps the standing robot first, then the drive."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'mapping_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer, cls.node)
        cls.graph = None
        cls.grid = None
        cls.odom = None
        # Every (parent, child) seen on /tf and /tf_static that involves the
        # map frame or has odom as child.
        cls.map_odom_links = {'/tf': set(), '/tf_static': set()}
        cls.node.create_subscription(
            TFMessage, '/tf', lambda m: cls.on_tf('/tf', m), 100)
        cls.node.create_subscription(
            TFMessage, '/tf_static', lambda m: cls.on_tf('/tf_static', m),
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.node.create_subscription(MapGraph, '/rtabmap/mapGraph', cls.on_graph, 10)
        # rtabmap latches the grid (transient local, reliable).
        cls.node.create_subscription(
            OccupancyGrid, '/map', cls.on_grid,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.node.create_subscription(Odometry, '/odom', cls.on_odom, 10)
        cls.command = cls.node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_graph(cls, message):
        cls.graph = message

    @classmethod
    def on_grid(cls, message):
        cls.grid = message

    @classmethod
    def on_odom(cls, message):
        cls.odom = message

    @classmethod
    def on_tf(cls, topic, message):
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if 'map' in (parent, child) or child == 'odom':
                cls.map_odom_links[topic].add((parent, child))

    def spin_until(self, condition, timeout, every=None):
        """Spin until condition() is true; call every() about 20 times a second."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if every is not None:
                every()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def drive(self, speed):
        message = AckermannDriveStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.drive.speed = speed
        message.drive.steering_angle = 0.0
        message.drive.steering_angle_velocity = STEERING_AUTHORITY
        self.command.publish(message)

    def stop(self):
        for _ in range(20):
            self.drive(0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def mapped_forward(self):
        """How far the map's last node is ahead of its first, and how far aside."""
        if self.graph is None or not self.graph.poses:
            return 0.0, 0.0
        first, last = self.graph.poses[0].position, self.graph.poses[-1].position
        return last.x - first.x, last.y - first.y

    def test_0_delete_db_on_start_replaced_the_old_database(self, database_path, input_):
        # rtabmap deletes the file when it starts, before any image
        # arrives, and creates a new database; in between there is no file.
        def replaced():
            try:
                with open(database_path, 'rb') as database:
                    return database.read(len(SQLITE_HEADER)) == SQLITE_HEADER
            except FileNotFoundError:
                return False

        self.assertTrue(self.spin_until(replaced, DATABASE_TIMEOUT),
                        f'{input_}: {database_path} still holds the old file')

    def test_1_rtabmap_maps_the_camera_input(self, input_):
        # A node needs a pair of images (synced by the input's sync node),
        # the odometry at their stamp and the camera's transform.
        mapped = self.spin_until(lambda: self.graph is not None and len(self.graph.poses) > 0,
                                 FIRST_NODE_TIMEOUT)

        self.assertTrue(mapped, f'{input_}: no node in the map within {FIRST_NODE_TIMEOUT} s; '
                                f'{describe(self.graph)}')
        self.assertEqual(self.graph.header.frame_id, 'map')

    def test_2_driving_adds_the_path_to_the_map(self, input_):
        self.assertTrue(self.spin_until(lambda: self.odom is not None, 30.0), 'no /odom')
        start = self.odom.pose.pose.position

        def driven():
            position = self.odom.pose.pose.position
            return math.hypot(position.x - start.x, position.y - start.y)

        reached = self.spin_until(lambda: driven() >= DRIVE, DRIVE_TIMEOUT,
                                  every=lambda: self.drive(SPEED))
        self.stop()
        self.assertTrue(reached, f'odom moved {driven():.3f} m of {DRIVE} m')

        self.spin_until(lambda: self.mapped_forward()[0] >= MAPPED, PATH_TIMEOUT)
        forward, lateral = self.mapped_forward()
        self.node.get_logger().info(f'{input_}: {describe(self.graph)}')

        self.assertGreaterEqual(forward, MAPPED, f'{input_}: {describe(self.graph)}')
        self.assertLess(abs(lateral), LATERAL, f'{input_}: {describe(self.graph)}')

    def test_3_rtabmap_publishes_map_to_odom(self, input_):
        found = self.spin_until(lambda: self.tf_buffer.can_transform('map', 'odom', Time()),
                                30.0)
        self.assertTrue(found, f'{input_}: no map -> odom on /tf')
        transform = self.tf_buffer.lookup_transform('map', 'odom', Time()).transform

        # Nothing else publishes map -> odom: since the start, odom's only
        # parent and map's only child on /tf is the other, nothing static
        # involves either, and rtabmap publishes /tf. Humble's TF listeners
        # do not record who sent a transform, so a second dynamic map -> odom
        # beside rtabmap's would still pass.
        self.assertEqual(self.map_odom_links, {'/tf': {('map', 'odom')}, '/tf_static': set()},
                         f'{input_}: transforms with map, or into odom')
        publishers = {f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                      for info in self.node.get_publishers_info_by_topic('/tf')}
        self.assertIn(RTABMAP_NODE, publishers, f'{input_}: /tf publishers {publishers}')

        # A short straight drive needs no correction; a large one means the
        # camera data disagrees with the odometry. A camera frame error that
        # rtabmap does not correct shows in test_4 instead: the grid puts
        # the camera's points into map through the camera's transform.
        shift = math.hypot(transform.translation.x, transform.translation.y)
        yaw = yaw_of(transform.rotation)
        self.node.get_logger().info(f'{input_}: map -> odom shift {shift:.4f} m, yaw {yaw:+.4f}')
        self.assertLess(shift, MAP_TO_ODOM_SHIFT, f'{input_}: map -> odom {transform}')
        self.assertLess(abs(yaw), MAP_TO_ODOM_YAW, f'{input_}: map -> odom {transform}')

    def occupied_cells(self):
        """Centres of the grid's occupied cells, relative to the robot's start."""
        info = self.grid.info
        values = np.array(self.grid.data, dtype=np.int16).reshape(info.height, info.width)
        rows, columns = np.nonzero(values == OCCUPIED)
        # The first node is base_footprint at the start, heading along x.
        start = self.graph.poses[0].position
        x = info.origin.position.x + (columns + 0.5) * info.resolution - start.x
        y = info.origin.position.y + (rows + 0.5) * info.resolution - start.y
        return np.column_stack([x, y])

    def test_4_the_grid_marks_the_target_and_not_the_floor(self, input_):
        # rtabmap must tell the floor from obstacles: /map feeds the global
        # costmap's static layer.
        self.assertTrue(self.spin_until(lambda: self.grid is not None, 30.0), 'no /map')
        self.assertEqual(self.grid.header.frame_id, 'map')
        cells = self.occupied_cells()
        x0, x1, y0, y1 = FLOOR
        on_floor = cells[(cells[:, 0] >= x0) & (cells[:, 0] <= x1) &
                         (cells[:, 1] >= y0) & (cells[:, 1] <= y1)]
        near_face = cells[np.abs(cells[:, 0] - TARGET_X) <= MARGIN]
        marked = [bool((np.abs(near_face[:, 1] - row) <= MARGIN).any()) for row in TARGET_ROWS]
        self.node.get_logger().info(
            f'{input_}: {len(cells)} occupied cells, {len(on_floor)} on the floor, '
            f'{sum(marked)} of {len(marked)} rows across the face marked')

        self.assertEqual(len(on_floor), 0,
                         f'{input_}: occupied cells on the floor in x [{x0}, {x1}], y [{y0}, '
                         f'{y1}], e.g. {on_floor[:5].round(2).tolist()}')
        self.assertTrue(all(marked), f'{input_}: rows across the face (y {TARGET_ROWS.tolist()}) '
                                     f'marked: {marked}')


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
