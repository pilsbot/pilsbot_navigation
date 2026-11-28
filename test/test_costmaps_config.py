# config/costmaps.yaml: frames, footprint and observation sources of both
# costmaps.
from pathlib import Path

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
COSTMAPS = PACKAGE / 'config' / 'costmaps.yaml'

CLOUD = '/camera/points'
OBSERVATION_LAYERS = {
    'global_costmap': 'obstacle_layer',
    'local_costmap': 'stvl_layer',
}
COSTMAP_NAMES = sorted(OBSERVATION_LAYERS)


def costmap(name):
    """Return the ros__parameters of one costmap, as Nav2 nests them (<name>/<name>)."""
    return yaml.safe_load(COSTMAPS.read_text())[name][name]['ros__parameters']


def footprint(name):
    # Nav2 takes the polygon as a string, [[x, y], ...].
    return yaml.safe_load(costmap(name)['footprint'])


def contains(polygon, point):
    """Whether point is inside the polygon or on its edge (ray casting)."""
    x, y = point
    inside = False
    for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y0 > y) != (y1 > y):
            if x <= x0 + (y - y0) * (x1 - x0) / (y1 - y0):
                inside = not inside
    return inside


def robot_profile_geometry():
    try:
        share = Path(get_package_share_directory('pilsbot_description'))
    except PackageNotFoundError:
        pytest.skip('pilsbot_description is not installed')
    return yaml.safe_load((share / 'profiles' / 'pilsbot.yaml').read_text())['geometry']


@pytest.mark.parametrize('name', COSTMAP_NAMES)
def test_the_robot_base_frame_is_base_footprint(name):
    # base_footprint: the rear axle centre on the ground (ADR 0002), the
    # frame the controller's odometry moves.
    assert costmap(name)['robot_base_frame'] == 'base_footprint'


@pytest.mark.parametrize('name', COSTMAP_NAMES)
def test_a_footprint_polygon_instead_of_a_robot_radius(name):
    assert 'robot_radius' not in costmap(name)
    polygon = footprint(name)
    assert len(polygon) >= 4
    assert all(len(point) == 2 for point in polygon)


def test_both_costmaps_have_the_same_footprint():
    assert footprint('global_costmap') == footprint('local_costmap')


@pytest.mark.parametrize('name', COSTMAP_NAMES)
def test_the_footprint_holds_the_wheels_of_the_robot_profile(name):
    # Steering straight ahead: each wheel's front and rear edge on its
    # centre line, the origin at the rear axle centre.
    geometry = robot_profile_geometry()
    radius = geometry['wheel_radius']
    wheels = []
    for x, track in [(0.0, geometry['rear_track']),
                     (geometry['wheelbase'], geometry['front_track'])]:
        for y in [track / 2, -track / 2]:
            wheels += [(x - radius, y), (x + radius, y)]
    polygon = footprint(name)

    assert [w for w in wheels if not contains(polygon, w)] == []


@pytest.mark.parametrize('name', COSTMAP_NAMES)
def test_the_footprint_is_around_the_origin_and_ahead_of_it(name):
    # The origin is the rear axle, so most of the robot is ahead (+x).
    polygon = footprint(name)
    assert contains(polygon, (0.0, 0.0))
    xs = [x for x, _ in polygon]
    assert max(xs) > -2 * min(xs) > 0


@pytest.mark.parametrize('name', COSTMAP_NAMES)
def test_every_observation_source_has_its_section_and_reads_the_cloud(name):
    layer = costmap(name)[OBSERVATION_LAYERS[name]]
    sources = layer['observation_sources'].split()

    assert sources
    for source in sources:
        assert source in layer, f'{name}: observation source {source} has no section'
        assert layer[source]['topic'] == CLOUD
        assert layer[source]['data_type'] == 'PointCloud2'


@pytest.mark.parametrize('name', COSTMAP_NAMES)
def test_the_ground_is_no_obstacle(name):
    # Ground points of the cloud must not mark: the lowest obstacle height is
    # above the ground's noise.
    layer = costmap(name)[OBSERVATION_LAYERS[name]]
    for source in layer['observation_sources'].split():
        assert layer[source]['min_obstacle_height'] >= 0.05


def test_the_local_costmap_holds_the_cameras_marking_range():
    # The rolling window is centred on base_footprint; the OAK sits some 0.8 m
    # ahead of it and marks up to obstacle_range beyond.
    local = costmap('local_costmap')
    marking_range = local['stvl_layer']['pointcloud']['obstacle_range']
    camera_x = max(x for x, _ in footprint('local_costmap'))

    assert min(local['width'], local['height']) / 2 >= camera_x + marking_range


def test_the_local_frustum_is_the_oak_d_lite_depth_field_of_view():
    # OAK-D Lite stereo (OV7251) at mjpeg_node's 400p: HFOV 73 deg, and the
    # 400-row VFOV that follows from it, as in pilsbot_description's depth
    # sensor (hfov 1.27 rad, 640 x 400).
    source = costmap('local_costmap')['stvl_layer']['pointcloud']

    assert source['horizontal_fov_angle'] == pytest.approx(1.27, abs=0.01)
    assert source['vertical_fov_angle'] == pytest.approx(0.864, abs=0.01)
