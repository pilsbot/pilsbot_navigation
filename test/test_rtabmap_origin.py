# rtabmap's GNSS origin from its graph (pilsbot_navigation.rtabmap_origin),
# which rtabmap_map_offset places in map: the WGS84 arithmetic, and which
# prior of which session it takes. No ROS graph: MapData messages built by
# hand, as rtabmap_slam's get_map_data returns them.
import math
from pathlib import Path
import sys

import numpy as np
import pytest
from rtabmap_msgs.msg import MapData

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.rtabmap_origin import gnss_origin, origin_of  # noqa: E402, I100
from rtabmap_graph import Graph, GRAVITY, POSE_PRIOR  # noqa: E402
from wgs84 import ecef, enu_axes, enu_to_lat_lon, geodetic, lat_lon_to_enu  # noqa: E402

MARKTPLATZ = (53.0758, 8.8072)
EARTH_RADIUS = 6371000.0


def metres_between(a, b):
    """Distance in metres between two (latitude, longitude) a few km apart at most."""
    east, north = lat_lon_to_enu(a, *b)
    return math.hypot(east, north)


# --- origin_of: where a prior's fix lies at the prior's east-north from ---------

def test_a_prior_at_0_0_is_the_origin_itself():
    assert origin_of(53.075625, 8.807006, 6.75, 0.0, 0.0) == (53.075625, 8.807006)


@pytest.mark.parametrize('east, north', [(3.0, 4.0), (-12.5, 31.0), (-120.0, 80.0),
                                         (1500.0, -2000.0)])
def test_the_origin_is_found_from_any_prior(east, north):
    origin = (53.07548, 8.80689)
    # The fix on the ground (height 0, like the origin), below the tangent plane.
    fix = enu_to_lat_lon(origin, east, north, up=-(east ** 2 + north ** 2) / (2 * EARTH_RADIUS))

    found = origin_of(*fix, 0.0, east, north)

    assert metres_between(found, origin) < 1e-4


def test_the_origin_is_found_at_the_fixes_altitude():
    # rtabmap's prior holds east and north from the origin and the fix's
    # altitude, not its height above the origin: the origin's altitude is
    # unknown and taken as the fix's. A fix at 46 m, 175 m from an origin
    # at 40 m: off by 6 m x 175 m / 6371 km = 0.16 mm.
    origin = (53.07548, 8.80689)
    fix_ecef = ecef(*origin, 40.0) + enu_axes(*origin).T @ np.array(
        [150.0, -90.0, 6.0 - (150.0 ** 2 + 90.0 ** 2) / (2 * EARTH_RADIUS)])
    latitude, longitude, altitude = geodetic(*fix_ecef)
    assert altitude == pytest.approx(46.0, abs=0.01)

    found = origin_of(latitude, longitude, altitude, 150.0, -90.0)

    assert metres_between(found, origin) < 3e-4


# --- gnss_origin: which prior, of which session ----------------------------------

def fix_of(node):
    return node.data.gps.latitude, node.data.gps.longitude


def test_no_graph_no_origin():
    assert gnss_origin(MapData()) is None


def test_no_fixes_no_origin():
    graph = Graph()
    for i in range(1, 6):
        graph.node(i, 0, (i - 1.0, 0.0))

    assert gnss_origin(graph.data) is None


def test_node_1s_fix_is_the_origin_of_a_new_database():
    # The usual case: the first node has a fix, rtabmap's origin, at (0, 0).
    graph = Graph()
    origin = enu_to_lat_lon(MARKTPLATZ, -13.0, -19.5)
    graph.drive(origin, 1, 0, (0.0, 0.0), math.pi / 2, 12)

    found = gnss_origin(graph.data)

    assert (found.latitude, found.longitude) == fix_of(graph.data.nodes[0])
    assert found.node_id == 1
    assert found.map_id == 0
    assert found.priors == 12
    assert found.prior == pytest.approx((0.0, 0.0), abs=1e-6)
    assert found.extent == pytest.approx(11.0)


def test_the_origin_of_a_discarded_node_is_found_from_the_others():
    # Node 1 had no fix; rtabmap took its origin from a node it then dropped
    # (the robot stood: RGBD/LinearUpdate). The priors still point at it.
    graph = Graph()
    origin = enu_to_lat_lon(MARKTPLATZ, -13.2, -19.7)
    graph.node(1, 0, (0.0, 0.0))
    graph.drive(origin, 2, 0, (0.4, 1.1), math.pi / 2, 8)

    found = gnss_origin(graph.data)

    assert metres_between((found.latitude, found.longitude), origin) < 1e-4
    # The prior nearest the origin: the smallest correction.
    assert found.node_id == 2
    assert found.prior == pytest.approx((0.4, 1.1))


def test_the_newest_session_decides():
    # A continued database: rtabmap takes a new GNSS origin in every run
    # (Memory::_gpsOrigin is reset at start), and each run's priors are
    # relative to its own. The newest node's session is the one mapped now.
    graph = Graph()
    first = enu_to_lat_lon(MARKTPLATZ, -13.0, -19.5)
    graph.drive(first, 1, 0, (0.0, 0.0), 0.0, 10)
    second = enu_to_lat_lon(MARKTPLATZ, 20.0, 1.8)
    graph.drive(second, 11, 1, (0.0, 0.0), math.pi, 10)

    found = gnss_origin(graph.data)

    assert (found.latitude, found.longitude) == fix_of(graph.data.nodes[10])
    assert metres_between((found.latitude, found.longitude), second) < 1e-4
    assert (found.node_id, found.map_id, found.priors) == (11, 1, 10)


def test_no_origin_until_the_newest_session_has_a_prior():
    # The new run has not stored a fix yet: the old session's origin is not
    # this run's.
    graph = Graph()
    first = enu_to_lat_lon(MARKTPLATZ, -13.0, -19.5)
    graph.drive(first, 1, 0, (0.0, 0.0), 0.0, 10)
    graph.node(11, 1, (0.0, 0.0))
    graph.node(12, 1, (1.0, 0.0))

    assert gnss_origin(graph.data) is None


def test_only_gnss_priors_count():
    # A prior on a node without a fix (a global pose, or saved localisation
    # data) and gravity links are not GNSS priors; a fix rtabmap rejected
    # (error 0: no prior) is not one either.
    graph = Graph()
    origin = enu_to_lat_lon(MARKTPLATZ, 5.0, 5.0)
    graph.node(1, 0, (0.0, 0.0))
    graph.link(1, 1, POSE_PRIOR, 0.0, 0.0)
    graph.link(1, 1, GRAVITY)
    graph.node(2, 0, (1.0, 0.0), origin, error=0.0)
    graph.node(3, 0, (2.0, 0.0), enu_to_lat_lon(origin, 2.0, 0.0))
    graph.prior(3, origin, enu_to_lat_lon(origin, 2.0, 0.0))

    found = gnss_origin(graph.data)

    assert found.node_id == 3
    assert found.priors == 1
    assert metres_between((found.latitude, found.longitude), origin) < 1e-4


@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_fixes_that_are_not_finite_are_skipped(bad):
    graph = Graph()
    origin = enu_to_lat_lon(MARKTPLATZ, 5.0, 5.0)
    graph.node(1, 0, (0.0, 0.0), (bad, 8.8))
    graph.link(1, 1, POSE_PRIOR, 0.0, 0.0)

    assert gnss_origin(graph.data) is None

    graph.drive(origin, 2, 0, (0.0, 0.0), 0.0, 3)
    assert gnss_origin(graph.data).node_id == 2


def test_the_extent_is_how_far_the_priors_odometry_spans():
    # How far apart (by odometry) the session's nodes with priors are: the
    # offset node publishes only once rtabmap's heading is fixed by them.
    graph = Graph()
    origin = enu_to_lat_lon(MARKTPLATZ, -13.0, -19.5)
    graph.drive(origin, 1, 0, (0.0, 0.0), 0.0, 4, spacing=0.5)

    assert gnss_origin(graph.data).extent == pytest.approx(1.5)
