# bag_tf_filter as a ROS node in this process: the bag's /tf and
# /tf_static as the player publishes them (remapped), against what reaches
# tf. Each test runs the node in its own namespace, so a robot or sim on the
# same ROS_DOMAIN_ID is not disturbed (the node uses relative names; the
# launch file remaps them).
import os
from pathlib import Path
import sys
import time

from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from pilsbot_navigation.bag_tf_filter import BagTfFilter  # noqa: E402, I100
from test_bag_replay import URDF  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.fixture
def ros():
    context = rclpy.Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    namespace = f'/bag_tf_filter_test_{os.getpid()}_{time.monotonic_ns()}'
    yield context, executor, namespace
    # Destroy the nodes before their context: left to the garbage collector
    # after rclpy.shutdown, they can crash the interpreter at exit.
    nodes = executor.get_nodes()
    executor.shutdown()
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown(context=context)


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if condition():
            return True
    return False


def spin_for(executor, seconds):
    spin_until(executor, lambda: False, seconds)


def transform(parent, child, x=0.0, seconds=1):
    t = TransformStamped()
    t.header.stamp.sec = seconds
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = x
    t.transform.rotation.w = 1.0
    return t


def pairs(message):
    return [(t.header.frame_id, t.child_frame_id) for t in message.transforms]


class Player:
    """The test's side: the player's remapped /tf and /tf_static, and what tf receives."""

    def __init__(self, context, executor, namespace):
        self.node = rclpy.create_node('fake_player', namespace=namespace, context=context)
        executor.add_node(self.node)
        self.executor = executor
        self.namespace = namespace
        self.bag_tf = self.node.create_publisher(TFMessage, 'bag/tf', 100)
        self.bag_tf_static = self.node.create_publisher(TFMessage, 'bag/tf_static', LATCHED)
        self.tf = []
        self.tf_static = []
        self.node.create_subscription(TFMessage, 'tf', self.tf.append, 100)
        self.node.create_subscription(TFMessage, 'tf_static', self.tf_static.append, LATCHED)

    def connected(self):
        return self.bag_tf.get_subscription_count() > 0 and \
            self.bag_tf_static.get_subscription_count() > 0

    def late_subscriber(self):
        received = []
        self.node.create_subscription(TFMessage, 'tf_static', received.append, LATCHED)
        return received


def start(context, executor, namespace, joint_states=True):
    node = BagTfFilter(context=context, namespace=namespace, parameter_overrides=[
        Parameter('robot_description', value=URDF),
        Parameter('joint_states', value=joint_states)])
    executor.add_node(node)
    player = Player(context, executor, namespace)
    assert spin_until(executor, player.connected), 'the filter does not subscribe'
    return node, player


def test_the_bags_map_to_odom_does_not_reach_tf(ros):
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf.publish(TFMessage(transforms=[transform('map', 'odom'),
                                                transform('odom', 'base_footprint', 2.0)]))

    assert spin_until(executor, lambda: player.tf), 'nothing reached tf'
    spin_for(executor, 0.2)
    assert [pairs(message) for message in player.tf] == [[('odom', 'base_footprint')]]
    assert player.tf[0].transforms[0].transform.translation.x == 2.0
    assert node.dropped[('map', 'odom')] == 1


def test_a_message_with_nothing_left_is_not_published(ros):
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf.publish(TFMessage(transforms=[transform('map', 'odom')]))
    player.bag_tf.publish(TFMessage(transforms=[transform('odom', 'base_footprint')]))

    assert spin_until(executor, lambda: player.tf)
    spin_for(executor, 0.2)
    assert [pairs(message) for message in player.tf] == [[('odom', 'base_footprint')]]


def test_the_urdfs_frames_from_the_bag_do_not_reach_tf(ros):
    # robot_state_publisher publishes them from the current URDF and the
    # bag's /joint_states.
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf.publish(TFMessage(transforms=[
        transform('steering_axle', 'front_axle'), transform('front_axle', 'front_wheel_left'),
        transform('odom', 'base_footprint')]))

    assert spin_until(executor, lambda: player.tf)
    spin_for(executor, 0.2)
    assert [pairs(message) for message in player.tf] == [[('odom', 'base_footprint')]]


def test_without_joint_states_the_bags_moving_frames_reach_tf(ros):
    context, executor, namespace = ros
    node, player = start(context, executor, namespace, joint_states=False)

    player.bag_tf.publish(TFMessage(transforms=[
        transform('steering_axle', 'front_axle'), transform('odom', 'base_footprint')]))

    assert spin_until(executor, lambda: player.tf)
    assert pairs(player.tf[0]) == [('steering_axle', 'front_axle'), ('odom', 'base_footprint')]


def test_the_bags_static_frames_the_urdf_has_do_not_reach_tf_static(ros):
    # A legacy log's /tf_static: the URDF's frames of its day (the current
    # URDF's are robot_state_publisher's), and a frame the URDF does not have.
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf_static.publish(TFMessage(transforms=[
        transform('base_footprint', 'base_link', 0.5), transform('base_link', 'legacy_mount')]))

    assert spin_until(executor, lambda: player.tf_static), 'nothing reached tf_static'
    assert pairs(player.tf_static[-1]) == [('base_link', 'legacy_mount')]
    assert node.dropped[('base_footprint', 'base_link')] == 1


def test_the_bags_static_frames_add_up_and_stay_latched(ros):
    # Like tf2's StaticTransformBroadcaster: every message on tf_static holds
    # all static transforms so far, the newest per child frame; a late
    # subscriber gets them.
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf_static.publish(TFMessage(transforms=[transform('base_link', 'mount_a', 1.0)]))
    assert spin_until(executor, lambda: player.tf_static)
    player.bag_tf_static.publish(TFMessage(transforms=[transform('base_link', 'mount_b'),
                                                       transform('base_link', 'mount_a', 3.0)]))
    assert spin_until(executor, lambda: len(player.tf_static) >= 2)

    latest = {t.child_frame_id: t.transform.translation.x
              for t in player.tf_static[-1].transforms}
    assert latest == {'mount_a': 3.0, 'mount_b': 0.0}
    late = player.late_subscriber()
    assert spin_until(executor, lambda: late)
    assert sorted(pairs(late[-1])) == [('base_link', 'mount_a'), ('base_link', 'mount_b')]


def test_a_static_message_with_only_urdf_frames_publishes_nothing(ros):
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf_static.publish(TFMessage(transforms=[transform('base_link', 'gps')]))
    spin_for(executor, 0.5)

    assert player.tf_static == []
    assert node.dropped[('base_link', 'gps')] == 1


def test_the_drops_are_counted_per_transform(ros):
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    for _ in range(3):
        player.bag_tf.publish(TFMessage(transforms=[transform('map', 'odom'),
                                                    transform('odom_raw', 'base_link')]))
    assert spin_until(executor, lambda: node.dropped.get(('odom_raw', 'base_link')) == 3)

    assert node.dropped[('map', 'odom')] == 3


def test_frames_with_and_without_a_leading_slash_are_one_transform(ros):
    # TransformFilter strips the slash; so do the counts and the first-drop log.
    context, executor, namespace = ros
    node, player = start(context, executor, namespace)

    player.bag_tf.publish(TFMessage(transforms=[transform('/map', '/odom'),
                                                transform('map', 'odom'),
                                                transform('/base_link', 'gps')]))
    assert spin_until(executor, lambda: sum(node.dropped.values()) == 3)

    assert dict(node.dropped) == {('map', 'odom'): 2, ('base_link', 'gps'): 1}
