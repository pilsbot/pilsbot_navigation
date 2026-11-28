"""
The local costmap on its own, without the rest of Nav2: for tests and Foxglove.

nav2_costmap_2d's standalone node with the local_costmap parameters of
config/costmaps.yaml, and a nav2_lifecycle_manager that configures and
activates it. It needs /camera/points (perception.launch.py) and the
odom -> base_footprint transform (the controller's odometry).

Humble's standalone node always names itself /costmap/costmap, so its grid is
on /costmap/costmap (nav_msgs/OccupancyGrid), with /costmap/costmap_updates,
/costmap/costmap_raw and /costmap/published_footprint beside it. In a full
Nav2 bringup the same costmap is /local_costmap/local_costmap.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# nav2_costmap_2d's main() (Humble): Costmap2DROS("costmap"), which puts
# itself into the namespace of its name and overrides any remapping.
COSTMAP_NODE = 'costmap/costmap'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='true in the simulation.'),
        OpaqueFunction(function=launch_setup),
    ])


def local_costmap_parameters():
    """Return the local costmap's ros__parameters, for a node not named local_costmap."""
    # Beside launch/, installed or in the source tree.
    path = Path(__file__).parent.parent / 'config' / 'costmaps.yaml'
    return yaml.safe_load(path.read_text())['local_costmap']['local_costmap']['ros__parameters']


def launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'

    costmap = Node(
        package='nav2_costmap_2d', executable='nav2_costmap_2d', output='screen',
        parameters=[local_costmap_parameters(), {'use_sim_time': use_sim_time}])

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_costmap', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': [COSTMAP_NODE],
            # The costmap node creates no bond (nav2_costmap_2d 1.1): with a
            # bond timeout the manager aborts the bringup after activating it.
            'bond_timeout': 0.0,
        }])

    return [costmap, lifecycle_manager]
