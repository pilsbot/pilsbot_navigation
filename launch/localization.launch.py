"""
Localisation: the robot in a georeferenced map from GNSS, odometry and the IMU.

map is east-north at the site origin (x east, y north, UTM zone 32N scale),
the same under every backend. One node publishes map -> odom; the
controller keeps odom -> base_footprint.

backend:=ekf: one robot_localization EKF in map (ekf_filter_node, output
/odometry/global) fuses /odom (forward speed, lateral speed 0, yaw rate),
the IMU's yaw rate (/imu/data) and GNSS positions (/fix through
navsat_transform_node and gnss_odometry_guard, /odometry/gps);
config/localization.yaml has the
parameters and their sources. navsat_transform_node (navsat_transform)
serves /fromLL and /toLL and publishes /gps/filtered. Without
start_heading, the heading initialiser finds the start heading from the
GNSS track after 20 m and resets the EKF once (/set_pose).

backend:=rtabmap (the default by the spec): not implemented yet,
pilsbot/pilsbot_navigation#9.

site: a site file in config/sites/ by name (default bremen_marktplatz), or
a path to one; its latitude and longitude are the site origin (navsat's
datum). datum:=first_fix takes the site origin from the first GNSS fix
instead (first_fix_datum).
"""

import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

CONFIG = Path(__file__).resolve().parent.parent / 'config'
SITES = CONFIG / 'sites'
SITE_KEYS = {'name', 'latitude', 'longitude'}

YAW = 5  # in robot_localization's state vector
STATE_SIZE = 15
# The yaw variance with start_heading: (5 deg)^2, as the heading
# initialiser's reset (agreed after the spike).
START_HEADING_VARIANCE = math.radians(5.0) ** 2

# navsat_transform_node's IMU input with datum:=first_fix: no topic.
UNUSED_IMU = '/navsat_transform/unused_imu'
# navsat_transform_node's GNSS positions in map, before gnss_odometry_guard.
UNGUARDED_GNSS = '/navsat_transform/odometry/gps'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'backend', default_value='rtabmap', choices=['rtabmap', 'ekf'],
            description='rtabmap: rtabmap with GNSS priors (not implemented yet, '
                        'pilsbot/pilsbot_navigation#9). ekf: robot_localization on '
                        'odometry, IMU and GNSS, no cameras.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='true in the simulation and for bag replay.'),
        DeclareLaunchArgument(
            'site', default_value='bremen_marktplatz',
            description='The site origin: a file in config/sites/ by name, or a path to a '
                        'site file (latitude, longitude).'),
        DeclareLaunchArgument(
            'datum', default_value='site', choices=['site', 'first_fix'],
            description='site: the site origin from the site file. first_fix: from the first '
                        'GNSS fix (site is ignored).'),
        DeclareLaunchArgument(
            'start_heading', default_value='',
            description='The robot\'s heading at the start, degrees, east-north (0 east, 90 '
                        'north). Empty: unknown, found from the GNSS track after 20 m.'),
        OpaqueFunction(function=launch_setup),
    ])


def known_sites():
    return sorted(path.stem for path in SITES.glob('*.yaml'))


def site_origin(site):
    """(latitude, longitude) of a site: a name in config/sites/ or a path."""
    path = Path(site) if ('/' in site or site.endswith('.yaml')) else SITES / f'{site}.yaml'
    if not path.is_file():
        raise RuntimeError(f'site:="{site}": no site file {path}. Sites in {SITES}: '
                           f'{", ".join(known_sites())}.')
    content = yaml.safe_load(path.read_text())
    if not isinstance(content, dict):
        raise RuntimeError(f'Site file {path}: needs latitude and longitude.')
    unknown = set(content) - SITE_KEYS
    if unknown:
        # A yaw, e.g., would rotate map away from east-north.
        raise RuntimeError(f'Site file {path}: unknown keys {", ".join(sorted(unknown))} '
                           f'(known: {", ".join(sorted(SITE_KEYS))}).')
    origin = []
    for key, limit in (('latitude', 90.0), ('longitude', 180.0)):
        value = content.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or \
                not math.isfinite(value) or abs(value) > limit:
            raise RuntimeError(f'Site file {path}: {key} must be degrees within +-{limit:g}, '
                               f'not {value!r}.')
        origin.append(float(value))
    return tuple(origin)


def start_heading(value):
    """Return the start_heading argument in radians, or None when empty."""
    if value == '':
        return None
    try:
        degrees = float(value)
    except ValueError:
        degrees = math.nan
    if not math.isfinite(degrees):
        raise RuntimeError(
            f'Launch argument "start_heading" must be empty or degrees (e.g. 90), not '
            f'"{value}".')
    return math.radians(degrees)


def node_parameters(name):
    return yaml.safe_load((CONFIG / 'localization.yaml').read_text())[name]['ros__parameters']


def ekf_node(use_sim_time, heading):
    parameters = node_parameters('ekf_filter_node')
    if heading is not None:
        state = list(parameters['initial_state'])
        state[YAW] = heading
        covariance = list(parameters['initial_estimate_covariance'])
        covariance[YAW * STATE_SIZE + YAW] = START_HEADING_VARIANCE
        parameters.update(initial_state=state, initial_estimate_covariance=covariance)
    return Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[parameters, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odometry/global')])


def navsat_node(use_sim_time, origin):
    parameters = node_parameters('navsat_transform')
    remappings = [('gps/fix', '/fix'), ('odometry/filtered', '/odometry/global'),
                  ('odometry/gps', UNGUARDED_GNSS), ('gps/filtered', '/gps/filtered')]
    if origin is None:
        # first_fix_datum hands over the datum through /datum. Until then
        # navsat_transform must not compute a transform of its own: it would
        # take map's heading from an IMU, so it gets none. With
        # wait_for_datum and no datum it would use latitude 0, longitude 0.
        parameters['wait_for_datum'] = False
        remappings.append(('imu', UNUSED_IMU))
    else:
        # The datum's third value is map's yaw: 0, x east.
        parameters['datum'] = [origin[0], origin[1], 0.0]
    return Node(
        package='robot_localization', executable='navsat_transform_node',
        name='navsat_transform', output='screen',
        parameters=[parameters, {'use_sim_time': use_sim_time}],
        remappings=remappings)


def gnss_odometry_guard_node(use_sim_time):
    # Drops the (0, 0) positions navsat_transform publishes for fixes it
    # cannot place (no map -> base_footprint yet), before the EKF fuses them.
    return Node(
        package='pilsbot_navigation', executable='gnss_odometry_guard.py',
        name='gnss_odometry_guard', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('odometry/gps_unchecked', UNGUARDED_GNSS), ('odometry/gps', '/odometry/gps')])


def heading_initialiser_node(use_sim_time):
    return Node(
        package='pilsbot_navigation', executable='heading_initialiser.py',
        name='heading_initialiser', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'distance': 20.0,
                     'yaw_variance': START_HEADING_VARIANCE}],
        remappings=[('odom', '/odom'), ('fix', '/fix'), ('odometry/gps', '/odometry/gps'),
                    ('fromLL', '/fromLL'), ('set_pose', '/set_pose')])


def first_fix_datum_node(use_sim_time):
    return Node(
        package='pilsbot_navigation', executable='first_fix_datum.py',
        name='first_fix_datum', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('fix', '/fix'), ('datum', '/datum')])


def launch_setup(context):
    if LaunchConfiguration('backend').perform(context) == 'rtabmap':
        raise RuntimeError(
            'backend:=rtabmap is not implemented yet (pilsbot/pilsbot_navigation#9); '
            'use backend:=ekf.')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    heading = start_heading(LaunchConfiguration('start_heading').perform(context))
    first_fix = LaunchConfiguration('datum').perform(context) == 'first_fix'
    origin = None if first_fix else site_origin(LaunchConfiguration('site').perform(context))

    nodes = [ekf_node(use_sim_time, heading), navsat_node(use_sim_time, origin),
             gnss_odometry_guard_node(use_sim_time)]
    if heading is None:
        nodes.append(heading_initialiser_node(use_sim_time))
    if first_fix:
        nodes.append(first_fix_datum_node(use_sim_time))
    return nodes
