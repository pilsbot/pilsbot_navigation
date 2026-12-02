# What localization.launch.py starts, with which parameters, for every
# argument. The launch description is expanded without starting anything.
# The numbers are the ones agreed after the M3 spike
# (pilsbot/pilsbot_navigation#8, latest comment).
import math
from pathlib import Path
import sys

from launch_ros.actions import Node
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from launch_expansion import evaluate, expand as expand_launch_file, launch_log, \
    merged_parameters, warnings_in  # noqa: E402, I100

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / 'launch' / 'localization.launch.py'
SITES = PACKAGE / 'config' / 'sites'

EKF = ('robot_localization', 'ekf_node')
NAVSAT = ('robot_localization', 'navsat_transform_node')
HEADING_INITIALISER = ('pilsbot_navigation', 'heading_initialiser.py')
FIRST_FIX_DATUM = ('pilsbot_navigation', 'first_fix_datum.py')
GNSS_GUARD = ('pilsbot_navigation', 'gnss_odometry_guard.py')
OFFSET = ('pilsbot_navigation', 'rtabmap_map_offset.py')
RTABMAP = ('rtabmap_slam', 'rtabmap')
RGBD_SYNC = ('rtabmap_sync', 'rgbd_sync')
STEREO_SYNC = ('rtabmap_sync', 'stereo_sync')
GATE = ('pilsbot_navigation', 'gnss_motion_gate.py')
# mapping.launch.py's nodes (backend:=rtabmap), under /rtabmap.
MAPPING_NODES = {RTABMAP, RGBD_SYNC, STEREO_SYNC, GATE}
# rtabmap's GNSS input: /fix through the motion gate.
GATED_FIX = '/rtabmap/fix_gated'
BACKENDS = ['rtabmap', 'ekf']
# navsat_transform's GNSS positions before the guard.
UNGUARDED = '/navsat_transform/odometry/gps'
# The sensors, which stay at the root when the launch is pushed into a
# namespace.
SENSORS = {'/fix', '/odom', '/imu/data'}
# Where the localisation test runs a reference EKF beside rtabmap.
REFERENCE = '/ekf_reference'

# robot_localization's state vector.
X, Y, Z, ROLL, PITCH, YAW, VX, VY, VZ, VROLL, VPITCH, VYAW, AX, AY, AZ = range(15)
MARKTPLATZ = [53.0758, 8.8072, 0.0]
START_HEADING_VARIANCE = math.radians(5.0) ** 2


def expand(**arguments):
    return expand_launch_file(LAUNCH_FILE, **arguments)


class Started:
    """A Node action's package, executable, name and what it is given."""

    def __init__(self, context, node):
        self.package = node.node_package
        self.executable = node.node_executable
        self.name = evaluate(context, node._Node__node_name)
        namespace = node._Node__node_namespace
        self.namespace = None if namespace is None else evaluate(context, namespace)
        self.remappings = {evaluate(context, source): evaluate(context, target)
                           for source, target in node._Node__remappings or []}
        self.parameters = merged_parameters(context, node._Node__parameters)
        self.arguments = [evaluate(context, argument)
                          for argument in node._Node__arguments or []]

    def resolve(self, name, namespace='/'):
        """Return the topic or service the node's name means, in a pushed namespace."""
        return in_namespace(self.remappings.get(name, name), namespace)


def in_namespace(name, namespace='/'):
    """Return a ROS name resolved in a namespace (an absolute name stays)."""
    return name if name.startswith('/') else f'{namespace.rstrip("/")}/{name}'


def nodes(**arguments):
    """{(package, executable): Started} of every node the launch starts (default ekf)."""
    arguments.setdefault('backend', 'ekf')
    if arguments['backend'] is None:
        del arguments['backend']  # the launch file's default
    context, actions = expand(**arguments)
    started = {}
    for action in actions:
        assert isinstance(action, Node), f'not a node: {action}'
        node = Started(context, action)
        assert (node.package, node.executable) not in started
        started[node.package, node.executable] = node
    return started


# The topics and services each node uses, by their names in the node.
NAVSAT_NAMES = ['gps/fix', 'odometry/filtered', 'odometry/gps', 'gps/filtered', 'fromLL',
                'toLL', 'datum']
NAMES = {
    EKF: ['odometry/filtered', 'set_pose'],
    NAVSAT: NAVSAT_NAMES + ['imu'],
    GNSS_GUARD: ['odometry/gps_unchecked', 'odometry/gps'],
    HEADING_INITIALISER: ['odom', 'fix', 'odometry/gps', 'fromLL', 'set_pose'],
    FIRST_FIX_DATUM: ['fix', 'datum'],
    OFFSET: ['get_map_data', 'fromLL', 'toLL', 'odometry/filtered', 'fix'],
}


def ekf(**arguments):
    return nodes(**arguments)[EKF]


def navsat(**arguments):
    return nodes(**arguments)[NAVSAT]


def rtabmap_nodes(**arguments):
    return nodes(backend='rtabmap', **arguments)


def diagonal(matrix):
    assert len(matrix) == 15 * 15
    for row in range(15):
        for column in range(15):
            if row != column:
                assert matrix[row * 15 + column] == 0, (row, column)
    return [matrix[i * 16] for i in range(15)]


def flags(*true):
    """Return a 15-entry robot_localization *_config with only the given states true."""
    return [index in true for index in range(15)]


# --- Backends -------------------------------------------------------------------

def test_rtabmap_is_the_default_backend():
    assert set(nodes(backend=None)) == {RTABMAP, RGBD_SYNC, GATE, NAVSAT, OFFSET}


def test_the_ekf_backend_runs_one_ekf_navsat_transform_and_the_heading_initialiser():
    assert set(nodes(backend='ekf')) == {EKF, NAVSAT, GNSS_GUARD, HEADING_INITIALISER}


@pytest.mark.parametrize('value', ['', 'EKF', 'ukf'])
def test_an_unknown_backend_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"backend"'):
        expand(backend=value)


@pytest.mark.parametrize('backend', BACKENDS)
def test_the_localisation_nodes_are_in_the_root_namespace(backend):
    # /fromLL, /toLL, /set_pose and /datum are the services and topic the
    # spec names; rtabmap's nodes are mapping.launch.py's, under /rtabmap.
    for key, node in nodes(backend=backend, datum='first_fix').items():
        if key in MAPPING_NODES:
            assert node.namespace == 'rtabmap'
        else:
            assert node.namespace in ('', '/', None), key


# --- The EKF (ekf_filter_node) ------------------------------------------------------

def test_one_ekf_in_map_publishes_map_to_odom():
    # The controller keeps odom -> base_footprint; the EKF in map publishes
    # map -> odom only.
    node = ekf()
    parameters = node.parameters

    assert node.name == 'ekf_filter_node'
    assert parameters['world_frame'] == 'map'
    assert parameters['map_frame'] == 'map'
    assert parameters['odom_frame'] == 'odom'
    assert parameters['base_link_frame'] == 'base_footprint'
    assert parameters['publish_tf'] is True


def test_publish_tf_false_runs_the_ekf_without_map_to_odom():
    # Beside another node that gives odom its parent, e.g. as the reference
    # beside backend:=rtabmap in the localisation test.
    assert ekf(publish_tf='false').parameters['publish_tf'] is False


@pytest.mark.parametrize('value', ['', 'True', 'no'])
def test_an_unknown_publish_tf_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"publish_tf"'):
        expand(backend='ekf', publish_tf=value)


def test_publish_tf_is_for_the_ekf_backend():
    # rtabmap's map -> odom is the rtabmap backend's only one.
    with pytest.raises(RuntimeError, match=r'publish_tf.*backend:=ekf'):
        expand(backend='rtabmap', publish_tf='false')


def test_the_ekf_runs_in_the_plane_at_30_hz():
    parameters = ekf().parameters

    assert parameters['two_d_mode'] is True
    assert parameters['frequency'] == 30.0


def test_the_ekf_output_is_odometry_global():
    assert ekf().resolve('odometry/filtered') == '/odometry/global'


def test_the_ekf_fuses_odometry_vx_vy_and_yaw_rate():
    # vy = 0 is the nonholonomic constraint (decision 2 after the spike).
    parameters = ekf().parameters

    assert parameters['odom0'] == '/odom'
    assert parameters['odom0_config'] == flags(VX, VY, VYAW)
    assert parameters['odom0_differential'] is False
    assert parameters['odom0_relative'] is False


def test_the_ekf_fuses_the_imus_yaw_rate_only():
    # Game rotation vector: no absolute yaw; roll and pitch do not matter
    # in two_d_mode; the accelerometer is not fused.
    parameters = ekf().parameters

    assert parameters['imu0'] == '/imu/data'
    assert parameters['imu0_config'] == flags(VYAW)


def test_the_ekf_fuses_gnss_positions_from_navsat_transform():
    parameters = ekf().parameters

    assert in_namespace(parameters['odom1']) == '/odometry/gps'
    assert parameters['odom1_config'] == flags(X, Y)


def test_the_ekf_smooths_lagged_gnss_over_two_seconds():
    # odometry/gps lags by up to a navsat period; the filter rewinds.
    parameters = ekf().parameters

    assert parameters['smooth_lagged_data'] is True
    assert parameters['history_length'] == 2.0


def test_the_agreed_process_noise():
    noise = diagonal(ekf().parameters['process_noise_covariance'])

    assert noise[X] == noise[Y] == 0.01
    assert noise[YAW] == 1e-3
    assert noise[VX] == 0.025
    assert noise[VYAW] == 0.02
    assert all(value > 0 for value in noise)


def test_an_unknown_start_heading_starts_the_filter_at_0_with_a_wide_yaw_variance():
    parameters = ekf().parameters
    covariance = diagonal(parameters['initial_estimate_covariance'])

    assert parameters['initial_state'] == [0.0] * 15
    assert covariance[X] == covariance[Y] == 1e4
    assert covariance[YAW] == 10.0


@pytest.mark.parametrize('degrees', ['90', '180', '-45.5', '0'])
def test_start_heading_sets_the_filters_initial_yaw_and_skips_the_initialiser(degrees):
    started = nodes(start_heading=degrees)
    parameters = started[EKF].parameters
    covariance = diagonal(parameters['initial_estimate_covariance'])

    assert HEADING_INITIALISER not in started
    assert parameters['initial_state'][YAW] == pytest.approx(math.radians(float(degrees)))
    assert [value for i, value in enumerate(parameters['initial_state']) if i != YAW] == \
        [0.0] * 14
    assert covariance[YAW] == pytest.approx(START_HEADING_VARIANCE)
    assert covariance[X] == covariance[Y] == 1e4


@pytest.mark.parametrize('value', ['east', 'nan', 'inf', '90deg'])
def test_an_invalid_start_heading_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='start_heading'):
        expand(backend='ekf', start_heading=value)


# --- navsat_transform -------------------------------------------------------------

def test_navsat_transform_takes_the_site_origin_as_its_datum():
    node = navsat()
    parameters = node.parameters

    assert node.name == 'navsat_transform'
    assert parameters['wait_for_datum'] is True
    assert parameters['datum'] == MARKTPLATZ


def test_navsat_transform_keeps_map_east_north_with_utm_scale():
    # yaw_offset is added to the datum's yaw; use_local_cartesian is broken
    # in robot_localization 3.5.5 (UTM 32N agreed); no map -> utm frame.
    parameters = navsat().parameters

    assert parameters['yaw_offset'] == 0.0
    assert parameters['magnetic_declination_radians'] == 0.0
    assert parameters['use_odometry_yaw'] is False
    assert parameters['use_local_cartesian'] is False
    assert parameters['broadcast_cartesian_transform'] is False


def test_navsat_transform_flattens_and_publishes_the_filtered_position():
    parameters = navsat().parameters

    assert parameters['zero_altitude'] is True
    assert parameters['publish_filtered_gps'] is True
    assert parameters['frequency'] == 30.0


def test_navsat_transform_reads_fix_and_the_ekf_and_feeds_the_guard():
    node = navsat()

    assert {name: node.resolve(name) for name in NAVSAT_NAMES} == {
        'gps/fix': '/fix',
        'odometry/filtered': '/odometry/global',
        'odometry/gps': UNGUARDED,
        'gps/filtered': '/gps/filtered',
        'fromLL': '/fromLL',
        'toLL': '/toLL',
        'datum': '/datum',
    }


@pytest.mark.parametrize('arguments', [{}, {'start_heading': '90'}, {'datum': 'first_fix'}])
def test_the_gnss_guard_passes_navsats_positions_on_to_the_ekf(arguments):
    # navsat_transform publishes (0, 0) for a fix it cannot place (no
    # map -> base_footprint at the fix's stamp, e.g. before the controller
    # runs); the guard drops those.
    node = nodes(**arguments)[GNSS_GUARD]

    assert node.name == 'gnss_odometry_guard'
    assert node.resolve('odometry/gps_unchecked') == UNGUARDED
    assert node.resolve('odometry/gps') == '/odometry/gps'


# --- Sites and datum:=first_fix --------------------------------------------------

def test_bremen_marktplatz_is_the_default_site():
    site = yaml.safe_load((SITES / 'bremen_marktplatz.yaml').read_text())

    assert (site['latitude'], site['longitude']) == (53.0758, 8.8072)
    assert navsat(site='bremen_marktplatz').parameters['datum'] == MARKTPLATZ


def test_every_shipped_site_file_loads():
    files = sorted(SITES.glob('*.yaml'))

    assert files, 'no site files'
    for path in files:
        datum = navsat(site=path.stem).parameters['datum']
        assert datum[2] == 0.0, f'{path.name}: map must point east'


def test_a_site_file_by_path(tmp_path):
    site = tmp_path / 'hof.yaml'
    site.write_text('name: Hof\nlatitude: 53.1\nlongitude: 8.85\n')

    assert navsat(site=str(site)).parameters['datum'] == [53.1, 8.85, 0.0]


def test_an_unknown_site_names_the_known_ones():
    with pytest.raises(RuntimeError, match='bremen_marktplatz'):
        expand(backend='ekf', site='atlantis')


@pytest.mark.parametrize('content, problem', [
    ('latitude: 53.1\n', 'longitude'),
    ('latitude: 53.1\nlongitude: east\n', 'longitude'),
    ('latitude: 91.0\nlongitude: 8.8\n', 'latitude'),
    ('latitude: 53.1\nlongitude: 8.8\nyaw: 0.5\n', 'yaw'),
    ('- 53.1\n- 8.8\n', 'latitude'),
])
def test_a_broken_site_file_fails_the_launch(tmp_path, content, problem):
    site = tmp_path / 'broken.yaml'
    site.write_text(content)

    with pytest.raises(RuntimeError, match=problem):
        expand(backend='ekf', site=str(site))


def test_datum_first_fix_takes_the_origin_from_the_first_fix():
    started = nodes(datum='first_fix')
    parameters = started[NAVSAT].parameters

    assert FIRST_FIX_DATUM in started
    # first_fix_datum hands navsat_transform the datum through /datum.
    # navsat_transform's own first-fix mode would take map's orientation
    # from an absolute IMU heading, which the game rotation vector has not:
    # its IMU input stays unconnected.
    assert parameters['wait_for_datum'] is False
    assert 'datum' not in parameters
    assert started[NAVSAT].resolve('imu') == '/navsat_transform/unused_imu'
    assert started[FIRST_FIX_DATUM].resolve('fix') == '/fix'
    assert started[FIRST_FIX_DATUM].resolve('datum') == '/datum'


def test_datum_site_is_the_default():
    assert FIRST_FIX_DATUM not in nodes()
    assert 'imu' not in navsat().remappings


@pytest.mark.parametrize('value', ['', 'first', 'Site'])
def test_an_unknown_datum_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"datum"'):
        expand(backend='ekf', datum=value)


# --- The heading initialiser ---------------------------------------------------------

def test_the_heading_initialiser_resets_the_ekf_after_20_m():
    node = nodes()[HEADING_INITIALISER]

    assert node.name == 'heading_initialiser'
    assert node.parameters['distance'] == 20.0
    assert node.parameters['yaw_variance'] == pytest.approx(START_HEADING_VARIANCE)
    assert {name: node.resolve(name) for name in
            ['odom', 'fix', 'odometry/gps', 'fromLL', 'set_pose']} == {
        'odom': '/odom',
        'fix': '/fix',
        'odometry/gps': '/odometry/gps',
        'fromLL': '/fromLL',
        'set_pose': '/set_pose',
    }


@pytest.mark.parametrize('arguments', [{}, {'datum': 'first_fix'}, {'start_heading': '90'}])
def test_the_ekf_backend_runs_in_a_pushed_namespace_on_the_root_sensors(arguments):
    # Included under PushRosNamespace (the localisation test runs it so,
    # with publish_tf:=false, as a reference beside backend:=rtabmap), the
    # EKF's nodes connect to each other inside the namespace and read the
    # sensors at the root. tf is always /tf.
    started = nodes(backend='ekf', **arguments)
    names = {(key, name): node.resolve(name, REFERENCE)
             for key, node in started.items() for name in NAMES[key]}
    names.update({(EKF, parameter): in_namespace(started[EKF].parameters[parameter], REFERENCE)
                  for parameter in ['odom0', 'imu0', 'odom1']})
    inside = {name for name in names.values() if name.startswith(REFERENCE + '/')}

    assert set(names.values()) - inside == SENSORS
    # What one node offers, another uses.
    assert names[EKF, 'odometry/filtered'] == names[NAVSAT, 'odometry/filtered'] == \
        f'{REFERENCE}/odometry/global'
    assert names[NAVSAT, 'odometry/gps'] == names[GNSS_GUARD, 'odometry/gps_unchecked']
    assert names[GNSS_GUARD, 'odometry/gps'] == names[EKF, 'odom1'] == \
        f'{REFERENCE}/odometry/gps'
    assert names[NAVSAT, 'fromLL'] == f'{REFERENCE}/fromLL'
    assert names[EKF, 'set_pose'] == f'{REFERENCE}/set_pose'
    if HEADING_INITIALISER in started:
        assert names[HEADING_INITIALISER, 'odometry/gps'] == names[EKF, 'odom1']
        assert names[HEADING_INITIALISER, 'fromLL'] == names[NAVSAT, 'fromLL']
        assert names[HEADING_INITIALISER, 'set_pose'] == names[EKF, 'set_pose']
    if FIRST_FIX_DATUM in started:
        assert names[FIRST_FIX_DATUM, 'datum'] == names[NAVSAT, 'datum'] == \
            f'{REFERENCE}/datum'


# --- Sim time -----------------------------------------------------------------------

@pytest.mark.parametrize('backend', BACKENDS)
@pytest.mark.parametrize('arguments', [{}, {'datum': 'first_fix'}])
def test_wall_time_by_default(backend, arguments):
    for node in nodes(backend=backend, **arguments).values():
        assert node.parameters['use_sim_time'] is False


@pytest.mark.parametrize('backend', BACKENDS)
@pytest.mark.parametrize('arguments', [{}, {'datum': 'first_fix'}])
def test_use_sim_time_reaches_every_node(backend, arguments):
    for node in nodes(backend=backend, use_sim_time='true', **arguments).values():
        assert node.parameters['use_sim_time'] is True


@pytest.mark.parametrize('value', ['', 'True', 'yes'])
def test_an_unknown_use_sim_time_value_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"use_sim_time"'):
        expand(backend='ekf', use_sim_time=value)


# --- backend:=rtabmap --------------------------------------------------------------

def test_the_rtabmap_backend_runs_rtabmap_navsat_transform_and_the_offset():
    # No EKF, no heading initialiser (rtabmap finds the heading from its
    # GNSS priors), no GNSS guard (nothing fuses navsat's odometry/gps).
    assert set(rtabmap_nodes()) == {RTABMAP, RGBD_SYNC, GATE, NAVSAT, OFFSET}


def test_rtabmap_maps_with_gnss_priors_in_rtabmap_map():
    # mapping.launch.py gps:=true map_frame:=rtabmap_map; rtabmap publishes
    # rtabmap_map -> odom, the offset node map -> rtabmap_map.
    node = rtabmap_nodes()[RTABMAP]
    parameters = node.parameters

    assert parameters['map_frame_id'] == 'rtabmap_map'
    assert parameters['odom_frame_id'] == 'odom'
    assert parameters['frame_id'] == 'base_footprint'
    assert parameters['publish_tf'] is True
    assert parameters['Optimizer/PriorsIgnored'] == 'false'
    assert parameters['Optimizer/Strategy'] == '1'


@pytest.mark.parametrize('arguments', [{}, {'datum': 'first_fix'}])
def test_only_rtabmap_gets_fix_through_the_motion_gate(arguments):
    # rtabmap gets /fix only once the robot has moved
    # (pilsbot/pilsbot_navigation#19): a fix from the start of a long
    # standing would be its GNSS origin and node 1's prior. Every other
    # reader of /fix sees every fix: navsat_transform, first_fix_datum (the
    # datum is the first fix, where the robot stands), rtabmap_map_offset
    # (it compares rtabmap's track with the fixes), and the reference EKF
    # beside rtabmap in the localisation test and recording, which read
    # /fix themselves.
    started = rtabmap_nodes(**arguments)

    assert started[RTABMAP].remappings['gps/fix'] == GATED_FIX
    assert started[GATE].remappings['fix'] == '/fix'
    assert started[GATE].remappings['fix_gated'] == GATED_FIX
    assert started[GATE].remappings['odom'] == '/odom'
    assert started[NAVSAT].resolve('gps/fix') == '/fix'
    assert started[OFFSET].resolve('fix') == '/fix'
    if FIRST_FIX_DATUM in started:
        assert started[FIRST_FIX_DATUM].resolve('fix') == '/fix'
    # The gated fixes go from the gate to rtabmap only.
    assert {key for key, node in started.items()
            if GATED_FIX in node.remappings.values()} == {RTABMAP, GATE}


@pytest.mark.parametrize('arguments, check', [
    ({'input': 'stereo'}, lambda started: STEREO_SYNC in started and RGBD_SYNC not in started),
    ({'sync': 'exact'}, lambda started: started[RGBD_SYNC].parameters['approx_sync'] is False),
    ({'delete_db_on_start': 'true'}, lambda started: '-d' in started[RTABMAP].arguments),
    ({'database_path': '/tmp/m.db'},
     lambda started: started[RTABMAP].parameters['database_path'] == '/tmp/m.db'),
])
def test_mapping_launch_arguments_reach_rtabmap(arguments, check):
    assert check(rtabmap_nodes(**arguments))


def test_rtabmap_starts_a_new_database_by_default(tmp_path):
    # rtabmap 0.23 takes a new GNSS origin in every run, and a continued
    # database's earlier priors are relative to their own origins
    # (test_mapping_launch.py, test_gps_continues_a_database_with_one_warning).
    with launch_log(tmp_path) as records:
        started = rtabmap_nodes()

    assert '-d' in started[RTABMAP].arguments
    assert warnings_in(records) == []


def test_rtabmap_maps_into_its_own_database_by_default():
    # Deleted at every start: not mapping.launch.py's map (~/.ros/rtabmap.db).
    assert rtabmap_nodes()[RTABMAP].parameters['database_path'] == \
        '~/.ros/rtabmap_localization.db'


def test_rtabmap_continues_a_database_with_one_warning(tmp_path):
    # Allowed until multi-session mapping with GNSS is respecified
    # (pilsbot/pilsbot_vscode_ws#41, section Later). mapping.launch.py,
    # included with gps:=true, logs the warning; this file adds none of its
    # own. rtabmap loads the previous session's last nodes into working
    # memory (rtabmap 0.23.13, Memory::loadDataFromDb -> loadLastNodes), so
    # get_map_data's graph is the previous session's until the new one has
    # nodes, and rtabmap_map_offset may place rtabmap_map at its origin.
    # The warning says so.
    with launch_log(tmp_path) as records:
        started = rtabmap_nodes(delete_db_on_start='false')

    assert '-d' not in started[RTABMAP].arguments
    assert {NAVSAT, OFFSET, RTABMAP} <= set(started)
    [warning] = warnings_in(records)
    for consequence in ['delete_db_on_start:=false', 'new GNSS origin in every run',
                        'distance between the origins', 'rtabmap_map_offset places rtabmap_map',
                        'newest session', 'previous session\'s origin',
                        'span min_track (5 m)', 'respecified later']:
        assert consequence in warning


def test_the_ekf_backend_does_not_warn_about_delete_db_on_start(tmp_path):
    with launch_log(tmp_path) as records:
        nodes(backend='ekf', delete_db_on_start='false')

    assert warnings_in(records) == []


MAPPING_ARGUMENTS = [('gps', 'true'), ('gps', 'false'), ('map_frame', 'map'),
                     ('map_frame', 'rtabmap_map')]


@pytest.mark.parametrize('argument, value', MAPPING_ARGUMENTS)
def test_mapping_launch_arguments_set_here_are_refused(argument, value):
    # mapping.launch.py declares them, so `--show-args` lists them, but the
    # include always sets gps:=true map_frame:=rtabmap_map: a value given
    # would be silently ignored.
    with pytest.raises(RuntimeError, match=f'{argument}.*localization.launch.py sets'):
        expand(backend='rtabmap', **{argument: value})


@pytest.mark.parametrize('argument, value', MAPPING_ARGUMENTS)
def test_the_ekf_backend_ignores_mapping_launch_arguments(argument, value):
    # backend:=ekf includes no mapping.launch.py. Humble's includes do not
    # scope launch arguments, so a parent launch file's gps or map_frame
    # (e.g. its own, or mapping.launch.py's defaults after including it)
    # reaches this file without the user giving it.
    assert EKF in nodes(backend='ekf', **{argument: value})


def test_the_offset_node_places_rtabmap_map_in_map():
    node = rtabmap_nodes()[OFFSET]

    assert node.name == 'rtabmap_map_offset'
    assert node.parameters['map_frame'] == 'map'
    assert node.parameters['rtabmap_frame'] == 'rtabmap_map'
    assert node.parameters['base_frame'] == 'base_footprint'
    assert node.parameters['odom_frame'] == 'odom'
    # rtabmap's heading is fixed by the GNSS from some metres on (the spike:
    # 8 deg off after 4 m).
    assert node.parameters['min_track'] == 5.0
    # And only where rtabmap's last up to 10 m lie on the fixes: within
    # 30 deg and 10 m (the GNSS errors alone stay within them,
    # test_track_agreement.py).
    assert node.parameters['agreement_track'] == 10.0
    assert node.parameters['max_heading_difference'] == 30.0
    assert node.parameters['max_distance'] == 10.0
    assert {name: node.resolve(name) for name in NAMES[OFFSET]} == {
        'get_map_data': '/rtabmap/rtabmap/get_map_data',
        'fromLL': '/fromLL',
        'toLL': '/toLL',
        'odometry/filtered': '/odometry/filtered',
        'fix': '/fix',
    }


def test_navsat_transform_reads_the_offset_nodes_robot_pose():
    # Its transform (fromLL, toLL) needs one odometry/filtered; its
    # /gps/filtered is that pose as a fix. Its odometry/gps has no reader.
    node = rtabmap_nodes()[NAVSAT]

    assert {name: node.resolve(name) for name in NAVSAT_NAMES} == {
        'gps/fix': '/fix',
        'odometry/filtered': '/odometry/filtered',
        'odometry/gps': UNGUARDED,
        'gps/filtered': '/gps/filtered',
        'fromLL': '/fromLL',
        'toLL': '/toLL',
        'datum': '/datum',
    }


@pytest.mark.parametrize('arguments', [{}, {'site': 'bremen_marktplatz'}, {'datum': 'first_fix'}])
def test_navsat_transform_is_configured_alike_under_both_backends(arguments):
    # map means the same under both backends.
    assert rtabmap_nodes(**arguments)[NAVSAT].parameters == navsat(**arguments).parameters


def test_rtabmap_with_datum_first_fix():
    started = rtabmap_nodes(datum='first_fix')

    assert FIRST_FIX_DATUM in started
    assert started[NAVSAT].parameters['wait_for_datum'] is False
    assert started[NAVSAT].resolve('imu') == '/navsat_transform/unused_imu'


@pytest.mark.parametrize('degrees', ['90', '0'])
def test_start_heading_is_for_the_ekf_backend(degrees):
    # rtabmap takes its heading from the GNSS priors; a start heading would
    # be silently ignored.
    with pytest.raises(RuntimeError, match=r'start_heading.*backend:=ekf'):
        expand(backend='rtabmap', start_heading=degrees)
