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

backend:=rtabmap (default): mapping.launch.py with /fix as priors in
rtabmap's graph (gps:=true; g2o), its map frame renamed rtabmap_map.
rtabmap publishes rtabmap_map -> odom; rtabmap_map_offset publishes
map -> rtabmap_map, fromLL of rtabmap's GNSS origin, once rtabmap's fixes
span 5 m, and the robot's pose in map as /odometry/filtered, from which
navsat_transform_node computes its transform (fromLL, toLL) and
/gps/filtered. rtabmap finds the heading from its GNSS priors: no heading
initialiser, and no start_heading. rtabmap starts a new database in every
run (delete_db_on_start:=true; it takes a new GNSS origin in every run, and
a continued database's priors are relative to the old one), by default
~/.ros/rtabmap_localization.db, not mapping.launch.py's map.
mapping.launch.py's arguments input, sync and database_path pass through;
gps and map_frame are this file's.

site: a site file in config/sites/ by name (default bremen_marktplatz), or
a path to one; its latitude and longitude are the site origin (navsat's
datum). datum:=first_fix takes the site origin from the first GNSS fix
instead (first_fix_datum).

Names: the nodes read the sensors at the root (/fix, /odom, /imu/data);
everything else they offer and use is relative, so under PushRosNamespace
the whole localisation moves into the namespace. tf stays /tf: beside
another localisation, backend:=ekf publish_tf:=false runs the EKF without
map -> odom (the localisation test's reference EKF beside rtabmap).
"""

import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

LAUNCH = Path(__file__).resolve().parent
CONFIG = LAUNCH.parent / 'config'
SITES = CONFIG / 'sites'
SITE_KEYS = {'name', 'latitude', 'longitude'}

YAW = 5  # in robot_localization's state vector
STATE_SIZE = 15
# The yaw variance with start_heading: (5 deg)^2, as the heading
# initialiser's reset (agreed after the spike).
START_HEADING_VARIANCE = math.radians(5.0) ** 2

# The sensors, at the root also under a pushed namespace.
FIX = '/fix'
ODOM = '/odom'
# navsat_transform_node's IMU input with datum:=first_fix: no topic.
UNUSED_IMU = 'navsat_transform/unused_imu'
# navsat_transform_node's GNSS positions in map, before gnss_odometry_guard
# (backend:=ekf; no reader under rtabmap).
UNGUARDED_GNSS = 'navsat_transform/odometry/gps'
# The robot's pose in map for navsat_transform_node: the EKF's output
# (ekf), or rtabmap_map_offset's from tf (rtabmap).
ROBOT_IN_MAP = {'ekf': 'odometry/global', 'rtabmap': 'odometry/filtered'}
# rtabmap's service (mapping.launch.py's nodes are under /rtabmap).
GET_MAP_DATA = '/rtabmap/rtabmap/get_map_data'
# rtabmap's map frame under backend:=rtabmap.
RTABMAP_MAP = 'rtabmap_map'
# backend:=rtabmap's database, deleted at every start: not mapping.launch.py's
# map (~/.ros/rtabmap.db).
RTABMAP_DATABASE = '~/.ros/rtabmap_localization.db'
# mapping.launch.py's arguments that the include sets.
MAPPING_ARGUMENTS = {'gps': 'true', 'map_frame': RTABMAP_MAP}
# m of odometry rtabmap's fixes must span before rtabmap_map is placed in
# map: rtabmap's heading from its GNSS priors was 16 deg off after 2 m, 8
# deg after 4 m in the M3 spike's 90 deg run (pilsbot/pilsbot_navigation#9).
MIN_TRACK = 5.0


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'backend', default_value='rtabmap', choices=['rtabmap', 'ekf'],
            description='rtabmap: rtabmap on the cameras and odometry with GNSS priors '
                        '(mapping.launch.py\'s arguments apply). ekf: robot_localization on '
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
            'publish_tf', default_value='true', choices=['true', 'false'],
            description='backend:=ekf: false runs the EKF without map -> odom, beside another '
                        'localisation (under a namespace).'),
        DeclareLaunchArgument(
            'start_heading', default_value='',
            description='backend:=ekf: the robot\'s heading at the start, degrees, east-north '
                        '(0 east, 90 north). Empty: unknown, found from the GNSS track after '
                        '20 m.'),
        # mapping.launch.py's, with other defaults under backend:=rtabmap.
        DeclareLaunchArgument(
            'delete_db_on_start', default_value='true', choices=['true', 'false'],
            description='backend:=rtabmap: must be true (a new map in every run): rtabmap '
                        'takes a new GNSS origin in every run.'),
        DeclareLaunchArgument(
            'database_path', default_value=RTABMAP_DATABASE,
            description='backend:=rtabmap: rtabmap\'s database, deleted at the start.'),
        OpaqueFunction(function=launch_setup),
        # After launch_setup, which stops the launch on a wrong argument.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(LAUNCH / 'mapping.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              **MAPPING_ARGUMENTS}.items(),
            condition=LaunchConfigurationEquals('backend', 'rtabmap')),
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


def ekf_node(use_sim_time, heading, publish_tf):
    parameters = node_parameters('ekf_filter_node')
    parameters['publish_tf'] = publish_tf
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
        remappings=[('odometry/filtered', ROBOT_IN_MAP['ekf'])])


def navsat_node(use_sim_time, origin, backend):
    parameters = node_parameters('navsat_transform')
    remappings = [('gps/fix', FIX), ('odometry/filtered', ROBOT_IN_MAP[backend]),
                  ('odometry/gps', UNGUARDED_GNSS)]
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
        remappings=[('odometry/gps_unchecked', UNGUARDED_GNSS)])


def heading_initialiser_node(use_sim_time):
    return Node(
        package='pilsbot_navigation', executable='heading_initialiser.py',
        name='heading_initialiser', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'distance': 20.0,
                     'yaw_variance': START_HEADING_VARIANCE}],
        remappings=[('odom', ODOM), ('fix', FIX)])


def first_fix_datum_node(use_sim_time):
    return Node(
        package='pilsbot_navigation', executable='first_fix_datum.py',
        name='first_fix_datum', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('fix', FIX)])


def rtabmap_map_offset_node(use_sim_time):
    return Node(
        package='pilsbot_navigation', executable='rtabmap_map_offset.py',
        name='rtabmap_map_offset', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'map_frame': 'map',
                     'rtabmap_frame': RTABMAP_MAP, 'base_frame': 'base_footprint',
                     'min_track': MIN_TRACK}],
        remappings=[('get_map_data', GET_MAP_DATA),
                    ('odometry/filtered', ROBOT_IN_MAP['rtabmap'])])


def check_arguments(context, backend, heading):
    """Stop the launch on arguments that would be ignored or that break rtabmap's map."""
    # Given on the command line (or by an including launch file): the
    # include below would overwrite them.
    given = sorted(set(MAPPING_ARGUMENTS) & set(context.launch_configurations))
    if given:
        raise RuntimeError(
            f'{", ".join(given)}: localization.launch.py sets '
            f'{" ".join(f"{name}:={value}" for name, value in MAPPING_ARGUMENTS.items())} '
            f'for mapping.launch.py; leave {" and ".join(given)} out.')
    if backend != 'rtabmap':
        return
    if heading is not None:
        raise RuntimeError(
            'start_heading is for backend:=ekf: rtabmap takes the heading from its GNSS priors '
            'and would ignore it. Leave it empty, or pass backend:=ekf.')
    if LaunchConfiguration('publish_tf').perform(context) != 'true':
        raise RuntimeError(
            'publish_tf:=false is for backend:=ekf: rtabmap_map -> odom is rtabmap\'s, and '
            'nothing else would give odom its parent.')
    if LaunchConfiguration('delete_db_on_start').perform(context) != 'true':
        # mapping.launch.py refuses it too, but only after this file's
        # nodes have started.
        raise RuntimeError(
            'backend:=rtabmap needs delete_db_on_start:=true: rtabmap (0.23) takes a new GNSS '
            'origin in every run, and the priors already in a continued database are relative '
            'to the old one.')


def launch_setup(context):
    backend = LaunchConfiguration('backend').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    heading = start_heading(LaunchConfiguration('start_heading').perform(context))
    check_arguments(context, backend, heading)
    first_fix = LaunchConfiguration('datum').perform(context) == 'first_fix'
    origin = None if first_fix else site_origin(LaunchConfiguration('site').perform(context))

    nodes = [navsat_node(use_sim_time, origin, backend)]
    if backend == 'ekf':
        publish_tf = LaunchConfiguration('publish_tf').perform(context) == 'true'
        nodes += [ekf_node(use_sim_time, heading, publish_tf),
                  gnss_odometry_guard_node(use_sim_time)]
        if heading is None:
            nodes.append(heading_initialiser_node(use_sim_time))
    else:
        # mapping.launch.py, included after this function, adds rtabmap.
        nodes.append(rtabmap_map_offset_node(use_sim_time))
    if first_fix:
        nodes.append(first_fix_datum_node(use_sim_time))
    return nodes
