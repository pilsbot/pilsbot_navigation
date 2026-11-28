# What perception.launch.py starts. The launch description is expanded
# without starting anything.
from pathlib import Path
import sys

from launch_ros.actions import ComposableNodeContainer
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from launch_expansion import evaluate, expand as expand_launch_file, \
    merged_parameters  # noqa: E402, I100

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / 'launch' / 'perception.launch.py'

CLOUD = '/camera/points'
DEPTH = 'depth_image_proc::PointCloudXyzNode'
DISPARITY = 'stereo_image_proc::DisparityNode'
STEREO_CLOUD = 'stereo_image_proc::PointCloudNode'


def expand(**arguments):
    return expand_launch_file(LAUNCH_FILE, **arguments)


def container(**arguments):
    context, actions = expand(**arguments)
    [found] = [a for a in actions if isinstance(a, ComposableNodeContainer)]
    return context, found


def composable_nodes(**arguments):
    """{plugin: (remappings, parameters)} of the nodes in the one container."""
    context, found = container(**arguments)
    # Humble's launch_ros has no public accessor for the descriptions.
    descriptions = found._ComposableNodeContainer__composable_node_descriptions
    loaded = {}
    for description in descriptions:
        plugin = evaluate(context, description.node_plugin)
        assert plugin not in loaded
        remappings = {evaluate(context, source): evaluate(context, target)
                      for source, target in description.remappings or []}
        loaded[plugin] = (remappings, merged_parameters(context, description.parameters))
    return loaded


def remappings(plugin, **arguments):
    return composable_nodes(**arguments)[plugin][0]


def parameters(plugin, **arguments):
    return composable_nodes(**arguments)[plugin][1]


# --- The pipelines -----------------------------------------------------------

def test_depth_is_the_default():
    assert set(composable_nodes()) == {DEPTH}


def test_depth_runs_depth_image_proc_on_the_depth_image():
    # camera_info needs its own rule: image_transport derives it from the
    # image topic before remapping (/camera/camera_info without the rule).
    assert remappings(DEPTH, cloud='depth') == {
        'image_rect': '/camera/stereo/depth',
        'camera_info': '/camera/stereo/camera_info',
        'points': CLOUD,
    }


def test_stereo_runs_disparity_and_point_cloud_of_stereo_image_proc():
    assert set(composable_nodes(cloud='stereo')) == {DISPARITY, STEREO_CLOUD}


def test_stereo_disparity_reads_the_rectified_pair():
    assert remappings(DISPARITY, cloud='stereo') == {
        'left/image_rect': '/camera/left/image_rect',
        'left/camera_info': '/camera/left/camera_info',
        'right/image_rect': '/camera/right/image_rect',
        'right/camera_info': '/camera/right/camera_info',
        'disparity': '/camera/disparity',
    }


def test_stereo_point_cloud_reads_the_disparity_and_publishes_the_cloud():
    # The cloud's colour comes from the left image (mono on the OAK-D).
    assert remappings(STEREO_CLOUD, cloud='stereo') == {
        'left/image_rect_color': '/camera/left/image_rect',
        'left/camera_info': '/camera/left/camera_info',
        'right/camera_info': '/camera/right/camera_info',
        'disparity': '/camera/disparity',
        'points2': CLOUD,
    }


@pytest.mark.parametrize('cloud', ['depth', 'stereo'])
def test_one_container_of_rclcpp_components(cloud):
    context, found = container(cloud=cloud)

    assert found.node_package == 'rclcpp_components'
    assert found.node_executable.startswith('component_container')


@pytest.mark.parametrize('value', ['', 'points', 'Depth'])
def test_an_unknown_cloud_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"cloud"'):
        expand(cloud=value)


# --- Sync of the stereo pair ---------------------------------------------------

def test_the_stereo_pair_is_synced_approximately_by_default():
    # The real OAK-D does not stamp both images identically
    # (pilsbot/pilsbot_depthai#5); the sim does, where both work.
    for plugin in [DISPARITY, STEREO_CLOUD]:
        assert parameters(plugin, cloud='stereo')['approximate_sync'] is True


def test_sync_exact_syncs_the_stereo_pair_on_identical_stamps():
    for plugin in [DISPARITY, STEREO_CLOUD]:
        assert parameters(plugin, cloud='stereo', sync='exact')['approximate_sync'] is False


@pytest.mark.parametrize('value', ['', 'approx', 'true'])
def test_an_unknown_sync_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"sync"'):
        expand(sync=value)


# --- Sim time ------------------------------------------------------------------

@pytest.mark.parametrize('cloud', ['depth', 'stereo'])
def test_wall_time_by_default(cloud):
    for _, node_parameters in composable_nodes(cloud=cloud).values():
        assert node_parameters['use_sim_time'] is False


@pytest.mark.parametrize('cloud', ['depth', 'stereo'])
def test_use_sim_time_reaches_every_node_and_the_container(cloud):
    for _, node_parameters in composable_nodes(cloud=cloud, use_sim_time='true').values():
        assert node_parameters['use_sim_time'] is True
    context, found = container(cloud=cloud, use_sim_time='true')
    # Node._Node__parameters: no public accessor in Humble's launch_ros.
    assert merged_parameters(context, found._Node__parameters)['use_sim_time'] is True


@pytest.mark.parametrize('value', ['', 'True', 'yes'])
def test_an_unknown_use_sim_time_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"use_sim_time"'):
        expand(use_sim_time=value)
