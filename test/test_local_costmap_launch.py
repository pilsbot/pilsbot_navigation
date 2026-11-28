# What local_costmap.launch.py starts. The launch description is expanded
# without starting anything.
from pathlib import Path
import sys

from launch_ros.actions import Node
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from launch_expansion import expand as expand_launch_file, \
    merged_parameters  # noqa: E402, I100

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / 'launch' / 'local_costmap.launch.py'
COSTMAPS = PACKAGE / 'config' / 'costmaps.yaml'

# Humble's standalone nav2_costmap_2d names its node /costmap/costmap,
# whatever the launch says.
COSTMAP_NODE = 'costmap/costmap'


def expand(**arguments):
    return expand_launch_file(LAUNCH_FILE, **arguments)


def nodes(**arguments):
    """Return the context and {(package, executable): Node}."""
    context, actions = expand(**arguments)
    found = {}
    for action in actions:
        assert isinstance(action, Node), action
        key = (action.node_package, action.node_executable)
        assert key not in found
        found[key] = action
    return context, found


def parameters(key, **arguments):
    context, found = nodes(**arguments)
    # Node._Node__parameters: no public accessor in Humble's launch_ros.
    return merged_parameters(context, found[key]._Node__parameters)


COSTMAP = ('nav2_costmap_2d', 'nav2_costmap_2d')
LIFECYCLE_MANAGER = ('nav2_lifecycle_manager', 'lifecycle_manager')


def local_costmap_parameters():
    return yaml.safe_load(COSTMAPS.read_text())['local_costmap']['local_costmap'][
        'ros__parameters']


def flattened(parameters, prefix=''):
    """Nested parameter dicts as ROS parameter names (dots)."""
    flat = {}
    for key, value in parameters.items():
        if isinstance(value, dict):
            flat.update(flattened(value, f'{prefix}{key}.'))
        else:
            flat[f'{prefix}{key}'] = value
    return flat


def test_the_standalone_costmap_and_a_lifecycle_manager():
    _, found = nodes()

    assert set(found) == {COSTMAP, LIFECYCLE_MANAGER}


def test_the_costmap_gets_the_local_costmap_parameters_of_costmaps_yaml():
    loaded = flattened(parameters(COSTMAP))
    expected = flattened(local_costmap_parameters())
    expected.pop('use_sim_time')  # the launch argument's

    assert {name: loaded.get(name) for name in expected} == expected


def test_the_lifecycle_manager_starts_the_costmap():
    manager = parameters(LIFECYCLE_MANAGER)

    assert manager['node_names'] == [COSTMAP_NODE]
    assert manager['autostart'] is True


def test_the_lifecycle_manager_does_not_wait_for_a_bond():
    # The costmap node creates no bond (nav2_costmap_2d 1.1); with a bond
    # timeout the manager aborts the bringup after activating it.
    assert parameters(LIFECYCLE_MANAGER)['bond_timeout'] == 0.0


@pytest.mark.parametrize('key', [COSTMAP, LIFECYCLE_MANAGER])
def test_wall_time_by_default(key):
    assert parameters(key)['use_sim_time'] is False


@pytest.mark.parametrize('key', [COSTMAP, LIFECYCLE_MANAGER])
def test_use_sim_time_reaches_both_nodes(key):
    assert parameters(key, use_sim_time='true')['use_sim_time'] is True


@pytest.mark.parametrize('value', ['', 'True', 'yes'])
def test_an_unknown_use_sim_time_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"use_sim_time"'):
        expand(use_sim_time=value)
