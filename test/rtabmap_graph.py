# rtabmap graphs for the tests: rtabmap_msgs/MapData as rtabmap_slam's
# get_map_data (graph_only) returns it, built node by node, with GNSS
# priors as rtabmap 0.23 makes them (Memory::createSignature): a self link
# of type kPosePrior holding the fix's east-north from the GNSS origin and
# its altitude.
import math

from geometry_msgs.msg import Pose
from rtabmap_msgs.msg import Link, MapData, Node

from wgs84 import enu_to_lat_lon, lat_lon_to_enu

# rtabmap's link types (rtabmap/core/Link.h).
NEIGHBOR, POSE_PRIOR, GRAVITY = 0, 7, 9


def pose(x, y):
    message = Pose()
    message.position.x = x
    message.position.y = y
    message.orientation.w = 1.0
    return message


class Graph:
    """A MapData as get_map_data(graph_only) returns it, built node by node."""

    def __init__(self):
        self.data = MapData()

    def node(self, node_id, map_id, odom, fix=None, error=4.24, altitude=6.75):
        node = Node()
        node.id = node_id
        node.map_id = map_id
        node.pose = pose(*odom)
        if fix is not None:
            node.data.gps.stamp = 100.0 + node_id
            node.data.gps.latitude, node.data.gps.longitude = fix
            node.data.gps.altitude = altitude
            node.data.gps.error = error
        self.data.nodes.append(node)
        self.data.graph.poses_id.append(node_id)
        self.data.graph.poses.append(pose(*odom))
        if len(self.data.nodes) > 1:
            self.link(self.data.nodes[-2].id, node_id, NEIGHBOR)

    def link(self, from_id, to_id, link_type, east=0.0, north=0.0, z=0.0):
        link = Link()
        link.from_id = from_id
        link.to_id = to_id
        link.type = link_type
        link.transform.translation.x = east
        link.transform.translation.y = north
        link.transform.translation.z = z
        link.transform.rotation.w = 1.0
        self.data.graph.links.append(link)

    def prior(self, node_id, origin, fix):
        """Add the GNSS prior rtabmap puts on a node: the fix's east-north from origin."""
        east, north = lat_lon_to_enu(origin, *fix)
        self.link(node_id, node_id, POSE_PRIOR, east, north, 6.75)

    def drive(self, origin, first_id, map_id, start, heading, count, spacing=1.0):
        """Add count nodes spacing m apart from start along heading, each with a fix and prior."""
        for i in range(count):
            odom = (i * spacing, 0.0)
            east = start[0] + i * spacing * math.cos(heading)
            north = start[1] + i * spacing * math.sin(heading)
            fix = enu_to_lat_lon(origin, east, north)
            self.node(first_id + i, map_id, odom, fix)
            self.prior(first_id + i, origin, fix)
