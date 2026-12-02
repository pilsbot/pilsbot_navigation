# What mapping.launch.py starts. The launch description is expanded
# without starting anything.
from pathlib import Path
import sys

from launch_ros.actions import Node
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from launch_expansion import evaluate, expand as expand_launch_file, launch_log, \
    merged_parameters, warnings_in  # noqa: E402, I100

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / 'launch' / 'mapping.launch.py'

RTABMAP = ('rtabmap_slam', 'rtabmap')
RGBD_SYNC = ('rtabmap_sync', 'rgbd_sync')
STEREO_SYNC = ('rtabmap_sync', 'stereo_sync')
GATE = ('pilsbot_navigation', 'gnss_motion_gate.py')
# Where the sync node hands the paired images to rtabmap.
RGBD_IMAGE = '/rtabmap/rgbd_image'
# Where the motion gate hands rtabmap the fixes (gps:=true).
GATED_FIX = '/rtabmap/fix_gated'


def expand(**arguments):
    return expand_launch_file(LAUNCH_FILE, **arguments)


class Started:
    """A Node action's package, executable, name and what it is given."""

    def __init__(self, context, node):
        # Humble's launch_ros has no public accessors before the node runs.
        self.package = node.node_package
        self.executable = node.node_executable
        self.name = evaluate(context, node._Node__node_name)
        self.namespace = evaluate(context, node._Node__node_namespace)
        self.remappings = {evaluate(context, source): evaluate(context, target)
                           for source, target in node._Node__remappings or []}
        self.parameters = merged_parameters(context, node._Node__parameters)
        self.arguments = [evaluate(context, argument)
                          for argument in node._Node__arguments or []]


def nodes(**arguments):
    """{(package, executable): Started} of every node the launch starts."""
    context, actions = expand(**arguments)
    started = {}
    for action in actions:
        assert isinstance(action, Node), f'not a node: {action}'
        node = Started(context, action)
        assert (node.package, node.executable) not in started
        started[node.package, node.executable] = node
    return started


def rtabmap(**arguments):
    return nodes(**arguments)[RTABMAP]


def rtabmap_with_gps(**arguments):
    """Return rtabmap with gps:=true on a new database (delete_db_on_start:=true)."""
    return rtabmap(gps='true', delete_db_on_start='true', **arguments)


# --- What runs ---------------------------------------------------------------

def test_depth_is_the_default_input():
    assert set(nodes()) == {RGBD_SYNC, RTABMAP}


def test_stereo_input_pairs_the_images_with_stereo_sync():
    assert set(nodes(input='stereo')) == {STEREO_SYNC, RTABMAP}


@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_no_visual_odometry_and_no_viewer(input_):
    # Odometry is the controller's (visual_odometry: false): no rtabmap_odom
    # node. No rtabmap_viz either: headless on the robot and in tests.
    packages = {package for package, _ in nodes(input=input_)}

    assert 'rtabmap_odom' not in packages
    assert 'rtabmap_viz' not in packages


@pytest.mark.parametrize('gps', ['false', 'true'])
@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_the_nodes_share_the_rtabmap_namespace(input_, gps):
    for node in nodes(input=input_, gps=gps, delete_db_on_start='true').values():
        assert node.namespace == 'rtabmap'


@pytest.mark.parametrize('value', ['', 'rgbd', 'Stereo'])
def test_an_unknown_input_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"input"'):
        expand(input=value)


# --- Inputs ------------------------------------------------------------------

def test_depth_pairs_the_left_image_with_the_depth_image():
    # The OAK's depth is aligned to the left camera (pilsbot_depthai#4), so
    # the left image and its camera_info describe both.
    assert nodes(input='depth')[RGBD_SYNC].remappings == {
        'rgb/image': '/camera/left/image_rect',
        'rgb/camera_info': '/camera/left/camera_info',
        'depth/image': '/camera/stereo/depth',
        'rgbd_image': RGBD_IMAGE,
    }


def test_stereo_pairs_the_rectified_left_and_right_images():
    assert nodes(input='stereo')[STEREO_SYNC].remappings == {
        'left/image_rect': '/camera/left/image_rect',
        'left/camera_info': '/camera/left/camera_info',
        'right/image_rect': '/camera/right/image_rect',
        'right/camera_info': '/camera/right/camera_info',
        'rgbd_image': RGBD_IMAGE,
    }


@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_rtabmap_reads_only_the_paired_images(input_):
    node = rtabmap(input=input_)

    assert node.remappings['rgbd_image'] == RGBD_IMAGE
    assert node.parameters['subscribe_rgbd'] is True
    assert node.parameters['rgbd_cameras'] == 1
    for other in ['subscribe_depth', 'subscribe_rgb', 'subscribe_stereo', 'subscribe_scan',
                  'subscribe_scan_cloud', 'subscribe_odom_info']:
        assert node.parameters[other] is False, other


# --- Pairing the images (sync) --------------------------------------------------

SYNC_NODES = {'depth': RGBD_SYNC, 'stereo': STEREO_SYNC}


@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_the_images_are_paired_approximately_by_default(input_):
    # The real OAK-D may not stamp the images of a pair identically
    # (pilsbot/pilsbot_depthai#5); the sim does, where both work.
    parameters = nodes(input=input_)[SYNC_NODES[input_]].parameters

    assert parameters['approx_sync'] is True


@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_the_approximate_tolerance_fits_15_hz_cameras(input_):
    # Wider than the old 0.001 s, below half a 15 Hz frame period (0.033 s),
    # so an image never pairs with the neighbouring frame's partner.
    interval = nodes(input=input_)[SYNC_NODES[input_]].parameters['approx_sync_max_interval']

    assert 0.001 < interval < 0.5 / 15


@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_sync_exact_pairs_the_images_on_identical_stamps(input_):
    parameters = nodes(input=input_, sync='exact')[SYNC_NODES[input_]].parameters

    assert parameters['approx_sync'] is False


@pytest.mark.parametrize('value', ['', 'approx', 'true'])
def test_an_unknown_sync_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"sync"'):
        expand(sync=value)


# --- Frames and odometry --------------------------------------------------------

@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_rtabmap_maps_base_footprint_on_the_controllers_odom_frame(input_):
    # map -> odom by rtabmap, odom -> base_footprint by the controller
    # (enable_odom_tf). With odom_frame_id set, rtabmap takes the odometry
    # from that transform at each image's stamp.
    parameters = rtabmap(input=input_).parameters

    assert parameters['frame_id'] == 'base_footprint'
    assert parameters['odom_frame_id'] == 'odom'
    assert parameters['map_frame_id'] == 'map'
    assert parameters['publish_tf'] is True


def test_the_occupancy_grid_is_on_map_for_the_global_costmap():
    # costmaps.yaml's static_layer reads the default /map.
    assert rtabmap().remappings['map'] == '/map'


def test_rtabmap_maps_in_the_plane():
    # A ground robot: x, y and yaw only.
    assert rtabmap().parameters['Reg/Force3DoF'] == 'true'


def test_the_grid_tells_ground_from_obstacles_by_height_like_the_costmaps():
    # Normals segmentation, rtabmap's default, marked the floor from some
    # 2 m ahead as obstacles in the sim. The heights are costmaps.yaml's
    # min/max_obstacle_height, in base_footprint.
    parameters = rtabmap().parameters

    assert parameters['Grid/NormalsSegmentation'] == 'false'
    assert parameters['Grid/MaxGroundHeight'] == '0.1'
    assert parameters['Grid/MaxObstacleHeight'] == '2.0'


def test_the_grid_drops_isolated_points():
    # Without the normals' clustering, single stereo outliers above the
    # floor would mark cells.
    parameters = rtabmap().parameters

    assert float(parameters['Grid/NoiseFilteringRadius']) > 0


# --- The database ---------------------------------------------------------------

def test_the_database_is_kept_by_default():
    assert '-d' not in rtabmap().arguments


def test_delete_db_on_start_starts_a_new_map():
    assert '-d' in rtabmap(delete_db_on_start='true').arguments


@pytest.mark.parametrize('value', ['', 'True', 'yes'])
def test_an_unknown_delete_db_on_start_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"delete_db_on_start"'):
        expand(delete_db_on_start=value)


def test_the_database_is_rtabmaps_default_file():
    assert rtabmap().parameters['database_path'] == '~/.ros/rtabmap.db'


def test_database_path_sets_the_database_file():
    parameters = rtabmap(database_path='/tmp/test_map.db').parameters

    assert parameters['database_path'] == '/tmp/test_map.db'


@pytest.mark.parametrize('arguments', [{}, {'delete_db_on_start': 'false'}])
def test_gps_continues_a_database_with_one_warning(tmp_path, arguments):
    # rtabmap 0.23 takes a new GNSS origin in every run: Memory::clear()
    # resets Memory::_gpsOrigin, and Memory::createSignature() sets it from
    # the first fix it stores (rtabmap 0.23.14, corelib/src/Memory.cpp). A
    # continued database keeps the earlier sessions' priors, relative to
    # their own origins; once a loop closure joins the sessions, the
    # optimiser fits priors that disagree by the distance between the two
    # origins (pilsbot/pilsbot_navigation#9). Allowed with a warning until
    # multi-session mapping with GNSS is respecified
    # (pilsbot/pilsbot_vscode_ws#41, section Later).
    with launch_log(tmp_path) as records:
        started = rtabmap(gps='true', **arguments)

    assert '-d' not in started.arguments
    assert started.parameters['Optimizer/PriorsIgnored'] == 'false'
    [warning] = warnings_in(records)
    for consequence in ['delete_db_on_start:=false', 'new GNSS origin in every run',
                        'loop closure', 'distance between the origins',
                        "rtabmap's map frame (map)", 'newest session', 'respecified later']:
        assert consequence in warning


@pytest.mark.parametrize('arguments', [
    {'gps': 'true', 'delete_db_on_start': 'true'},
    {},  # gps:=false continues the database: no GNSS origin to take
    {'delete_db_on_start': 'true'},
])
def test_no_warning_unless_gnss_priors_meet_a_continued_database(tmp_path, arguments):
    with launch_log(tmp_path) as records:
        rtabmap(**arguments)

    assert warnings_in(records) == []


def test_gps_maps_into_a_new_database():
    assert '-d' in rtabmap_with_gps().arguments


# --- Sim time ------------------------------------------------------------------

@pytest.mark.parametrize('gps', ['false', 'true'])
@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_wall_time_by_default(input_, gps):
    for node in nodes(input=input_, gps=gps, delete_db_on_start='true').values():
        assert node.parameters['use_sim_time'] is False


@pytest.mark.parametrize('gps', ['false', 'true'])
@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_use_sim_time_reaches_every_node(input_, gps):
    for node in nodes(input=input_, gps=gps, delete_db_on_start='true',
                      use_sim_time='true').values():
        assert node.parameters['use_sim_time'] is True


@pytest.mark.parametrize('value', ['', 'True', 'yes'])
def test_an_unknown_use_sim_time_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"use_sim_time"'):
        expand(use_sim_time=value)


# --- The optimiser and GNSS priors (localization.launch.py backend:=rtabmap) ------

@pytest.mark.parametrize('gps', ['false', 'true'])
def test_the_graph_is_optimised_with_g2o(gps):
    # GTSAM, this build's default (Optimizer/Strategy 2), flipped the graph
    # with GNSS priors and an unknown start heading in the M3 spike (an 83 m
    # / 41 deg jump at standstill); g2o did not (pilsbot/pilsbot_navigation#9).
    assert rtabmap(gps=gps, delete_db_on_start='true').parameters['Optimizer/Strategy'] == '1'


def test_without_gps_rtabmap_ignores_priors_and_reads_no_fixes():
    started = nodes()
    node = started[RTABMAP]

    assert node.parameters['Optimizer/PriorsIgnored'] == 'true'
    # rtabmap always subscribes to gps/fix: left at /rtabmap/gps/fix, where
    # nothing publishes.
    assert 'gps/fix' not in node.remappings
    assert GATE not in started


def test_gps_puts_the_fixes_into_the_graph_as_priors():
    node = rtabmap_with_gps()

    assert node.parameters['Optimizer/PriorsIgnored'] == 'false'


@pytest.mark.parametrize('input_', ['depth', 'stereo'])
def test_gps_adds_the_motion_gate(input_):
    assert set(nodes(input=input_, gps='true', delete_db_on_start='true')) == \
        {SYNC_NODES[input_], RTABMAP, GATE}


def test_rtabmap_gets_fix_only_once_the_robot_has_moved():
    # The robot often stands for a while after booting. rtabmap keeps node 1
    # and drops new nodes while it stands (RGBD/LinearUpdate), so a fix from
    # the start of the standing would set rtabmap's GNSS origin and node 1's
    # prior; the M8's error drifts meanwhile (5 m in the sim's 70 s,
    # pilsbot/pilsbot_navigation#19). The gate passes /fix on once the
    # controller's odometry has moved 0.5 m from its start pose, and from
    # then on every fix.
    started = nodes(gps='true', delete_db_on_start='true')
    gate = started[GATE]

    assert started[RTABMAP].remappings['gps/fix'] == GATED_FIX
    assert gate.name == 'gnss_motion_gate'
    assert gate.remappings == {'fix': '/fix', 'odom': '/odom', 'fix_gated': GATED_FIX}
    assert gate.parameters['threshold'] == 0.5


@pytest.mark.parametrize('gps', ['false', 'true'])
def test_loop_closures_are_searched_near_the_gnss_position(gps):
    # Rtabmap/LoopGPS (rtabmap's default, explicit here): loop closure
    # candidates only within RGBD/LocalRadius of the current GNSS position,
    # against places that look alike far apart. Without fixes it does nothing.
    assert rtabmap(gps=gps, delete_db_on_start='true').parameters['Rtabmap/LoopGPS'] == \
        'true'


@pytest.mark.parametrize('value', ['', 'True', 'yes'])
def test_an_unknown_gps_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"gps"'):
        expand(gps=value)


def test_map_is_the_default_map_frame():
    assert rtabmap_with_gps().parameters['map_frame_id'] == 'map'


def test_map_frame_renames_rtabmaps_map_frame():
    # localization.launch.py backend:=rtabmap: rtabmap's GNSS frame is east-
    # north at its own GNSS origin, rtabmap_map; map is the site's frame.
    assert rtabmap_with_gps(map_frame='rtabmap_map').parameters['map_frame_id'] == \
        'rtabmap_map'


@pytest.mark.parametrize('value', ['', 'odom', 'base_footprint'])
def test_map_frame_must_be_a_map_frame(value):
    with pytest.raises(RuntimeError, match='map_frame'):
        expand(map_frame=value)
