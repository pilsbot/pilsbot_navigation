"""
Pass a replayed bag's transforms on to tf, without what the replay publishes itself.

replay.launch.py plays the bag's /tf and /tf_static on bag/tf and
bag/tf_static. This node passes each transform on to tf or tf_static
unless the replay publishes it itself (bag_replay.TransformFilter): the
localisation's map -> odom (and any other transform into odom or into or
out of map), and the current URDF's frames, which robot_state_publisher
publishes. Kept are the controller's odom -> base_footprint and frames the
current URDF does not have.

tf_static is latched like tf2's StaticTransformBroadcaster: every message
holds all the bag's kept static transforms so far, the newest per child
frame. The node logs the first drop of each parent -> child, and warns
when the bag hangs one of the URDF's frames below a frame the URDF does not
have (a legacy log not through the legacy-log converter: odom_raw ->
base_link).

Parameters: robot_description (the URDF, as robot_state_publisher gets it),
joint_states (whether robot_state_publisher gets the bag's /joint_states:
then the URDF's moving frames are its, else the bag's), map_frame,
odom_frame.
"""

from collections import Counter

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from pilsbot_navigation.bag_replay import MAP_FRAME, ODOM_FRAME, TransformFilter

# tf2's static broadcaster's and listener's QoS.
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# The player offers the recorded /tf_static (transient local, as
# robot_state_publisher publishes it); keep every message it has.
BAG_LATCHED = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
TF_DEPTH = 100  # tf2's TransformBroadcaster and listener

WHY = {
    'localization': 'the replay\'s localisation publishes its own',
    'urdf': 'robot_state_publisher publishes the current URDF\'s',
}


class BagTfFilter(Node):

    def __init__(self, **kwargs):
        super().__init__('bag_tf_filter', **kwargs)
        urdf = self.declare_parameter('robot_description', '').value
        if not urdf:
            raise ValueError('bag_tf_filter needs the URDF in parameter robot_description')
        joint_states = self.declare_parameter('joint_states', True).value
        map_frame = self.declare_parameter('map_frame', MAP_FRAME).value
        odom_frame = self.declare_parameter('odom_frame', ODOM_FRAME).value
        self.filter = TransformFilter(urdf, joint_states, map_frame, odom_frame)
        self.dropped = Counter()  # (parent, child) -> count
        self.static = {}  # child frame -> the newest kept static transform
        self.tf = self.create_publisher(TFMessage, 'tf', TF_DEPTH)
        self.tf_static = self.create_publisher(TFMessage, 'tf_static', LATCHED)
        self.create_subscription(TFMessage, 'bag/tf', self.on_tf, TF_DEPTH)
        self.create_subscription(TFMessage, 'bag/tf_static', self.on_tf_static, BAG_LATCHED)

    def kept(self, message):
        kept = []
        first_drops = {}  # why -> [parent -> child dropped for the first time]
        for transform in message.transforms:
            # tf2 takes /map as map: one transform, one count, one log line.
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            why = self.filter.drops(parent, child)
            if why is None:
                kept.append(transform)
                continue
            self.dropped[parent, child] += 1
            if self.dropped[parent, child] > 1:
                continue
            if self.filter.foreign_parent(parent, child):
                self.get_logger().warn(
                    f'the bag has {parent} -> {child}, but {child} is in the current URDF '
                    f'below {self.filter.frames.root}: dropped. A legacy log? Convert it with '
                    'the legacy-log converter first (pilsbot_log_tools\' convert_legacy_bag).')
            else:
                first_drops.setdefault(why, []).append(f'{parent} -> {child}')
        for why, transforms in first_drops.items():
            self.get_logger().info(
                f'dropping the bag\'s {", ".join(transforms)}: {WHY[why]}')
        return kept

    def on_tf(self, message):
        kept = self.kept(message)
        if kept:
            self.tf.publish(TFMessage(transforms=kept))

    def on_tf_static(self, message):
        kept = self.kept(message)
        if not kept:
            return
        for transform in kept:
            self.static[transform.child_frame_id] = transform
        self.tf_static.publish(TFMessage(transforms=list(self.static.values())))


def main():
    rclpy.init()
    node = BagTfFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
