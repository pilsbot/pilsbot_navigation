"""
rtabmap's GNSS origin, from the priors in its graph (for rtabmap_map_offset).

With GNSS priors (mapping.launch.py gps:=true), rtabmap's map frame is
east-north at its GNSS origin: rtabmap 0.23 (Memory::createSignature) puts
every node with a fix at the fix's east-north position from that origin, as
a prior link (type kPosePrior, from == to; x east, y north, z the fix's
altitude), and the graph optimisation pulls the nodes there. The origin is
the first valid fix rtabmap stored with a node in this run
(Memory::_gpsOrigin). rtabmap does not publish it, and it is not always a
node's fix in the database:

- rtabmap takes a new origin in every run, also when it continues a database
  (delete_db_on_start:=false; Memory::clear() resets it): each session's
  priors are relative to its own origin. mapping.launch.py therefore warns
  about gps:=true with a continued database (multi-session mapping with
  GNSS is respecified later, pilsbot/pilsbot_vscode_ws#41, section Later);
  when one is continued, the newest session's origin is the one rtabmap
  uses now. rtabmap (0.23.13, Memory::loadDataFromDb -> loadLastNodes)
  loads the previous session's last nodes into working memory, though, so
  until the new session has nodes the graph's newest node, and with it the
  origin found here, is the previous session's.
- The node that set it may be gone: while the robot stands, rtabmap drops
  each new node (RGBD/LinearUpdate). If node 1 had no fix, the first node
  with one usually is such a node. Under mapping.launch.py gps:=true node 1
  normally has none: rtabmap gets /fix only once the robot has moved
  (gnss_motion_gate.py), and node 1 is made while it stands.

Every prior holds where its fix lies from the origin, though, so the origin
follows from any prior: origin_of() finds the point from which the fix lies
at the prior's east and north. The prior nearest the origin is used (node
1's own, at (0, 0), when node 1 had a fix: then the origin is exactly node
1's fix). Only the newest session's priors count: the session rtabmap maps
now (the newest node's map_id).
"""

from dataclasses import dataclass
import math

# rtabmap::Link::kPosePrior (rtabmap/core/Link.h).
POSE_PRIOR = 7

# WGS84, as rtabmap::GeodeticCoords.
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)


@dataclass(frozen=True)
class GnssOrigin:
    """rtabmap's GNSS origin and the prior it was found from."""

    latitude: float
    longitude: float
    node_id: int  # the node whose prior was used
    map_id: int  # the session
    prior: tuple  # (east, north) of that node's fix from the origin, m
    priors: int  # GNSS priors in the session
    extent: float  # m: how far (by odometry) the session's nodes with priors span


def ecef(latitude, longitude, height):
    phi, lam = math.radians(latitude), math.radians(longitude)
    n = A / math.sqrt(1 - E2 * math.sin(phi) ** 2)
    return ((n + height) * math.cos(phi) * math.cos(lam),
            (n + height) * math.cos(phi) * math.sin(lam),
            (n * (1 - E2) + height) * math.sin(phi))


def east_north(point, latitude, longitude, height):
    """(east, north) of an ECEF point from (latitude, longitude, height)."""
    origin = ecef(latitude, longitude, height)
    dx, dy, dz = (p - o for p, o in zip(point, origin))
    phi, lam = math.radians(latitude), math.radians(longitude)
    east = -math.sin(lam) * dx + math.cos(lam) * dy
    north = -math.sin(phi) * math.cos(lam) * dx - math.sin(phi) * math.sin(lam) * dy + \
        math.cos(phi) * dz
    return east, north


def origin_of(latitude, longitude, altitude, east, north, tolerance=1e-6):
    """
    Return the (latitude, longitude) from which a fix lies at (east, north).

    The origin's altitude is unknown (rtabmap's prior holds the fix's
    altitude, not its height above the origin) and taken as the fix's. That
    is off by the height difference times the distance over the earth's
    radius: 1.6 mm for 10 m at 1 km, nothing for the prior at (0, 0).
    """
    fix = ecef(latitude, longitude, altitude)
    origin = [latitude, longitude]
    for _ in range(20):
        seen_east, seen_north = east_north(fix, origin[0], origin[1], altitude)
        # The fix appears too far east (north) from here: the origin moves east (north).
        d_east, d_north = seen_east - east, seen_north - north
        if math.hypot(d_east, d_north) <= tolerance:
            break
        phi = math.radians(origin[0])
        w = math.sqrt(1 - E2 * math.sin(phi) ** 2)
        meridian = A * (1 - E2) / w ** 3
        prime_vertical = A / w
        origin[0] += math.degrees(d_north / (meridian + altitude))
        origin[1] += math.degrees(d_east / ((prime_vertical + altitude) * math.cos(phi)))
    return origin[0], origin[1]


def has_fix(node):
    gps = node.data.gps
    return gps.stamp > 0.0 and gps.error > 0.0 and \
        all(math.isfinite(value) for value in (gps.latitude, gps.longitude, gps.altitude))


def gnss_origin(map_data):
    """
    Return rtabmap's GNSS origin (GnssOrigin) from a get_map_data answer, or None.

    map_data is an rtabmap_msgs/MapData with the nodes and their links
    (graph_only is enough). None until the newest session has a GNSS prior.
    """
    nodes = {node.id: node for node in map_data.nodes}
    graph_ids = list(map_data.graph.poses_id) or list(nodes)
    newest = max((node_id for node_id in graph_ids if node_id in nodes), default=None)
    if newest is None:
        return None
    session = nodes[newest].map_id
    odometry = {node_id: (pose.position.x, pose.position.y)
                for node_id, pose in zip(map_data.graph.poses_id, map_data.graph.poses)}

    priors = {}
    for link in map_data.graph.links:
        node = nodes.get(link.from_id)
        if link.type != POSE_PRIOR or link.from_id != link.to_id or node is None or \
                node.map_id != session or not has_fix(node):
            continue
        east, north = link.transform.translation.x, link.transform.translation.y
        if math.isfinite(east) and math.isfinite(north):
            priors[node.id] = (east, north)
    if not priors:
        return None

    nearest = min(priors, key=lambda node_id: (math.hypot(*priors[node_id]), node_id))
    gps = nodes[nearest].data.gps
    latitude, longitude = origin_of(gps.latitude, gps.longitude, gps.altitude,
                                    *priors[nearest])

    first = min(priors)
    start = odometry.get(first, (nodes[first].pose.position.x, nodes[first].pose.position.y))
    extent = 0.0
    for node_id in priors:
        x, y = odometry.get(node_id,
                            (nodes[node_id].pose.position.x, nodes[node_id].pose.position.y))
        extent = max(extent, math.hypot(x - start[0], y - start[1]))
    return GnssOrigin(latitude=latitude, longitude=longitude, node_id=nearest, map_id=session,
                      prior=priors[nearest], priors=len(priors), extent=extent)
