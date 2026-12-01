# What replay.launch.py starts, for bags with and without the IMU and the
# localisation's topics. The launch description is expanded without
# starting anything; the bags are written here, empty but with their topics.
from pathlib import Path
import sys

from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler, TimerAction
from launch_ros.actions import Node
import pytest
import rosbag2_py

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from launch_expansion import evaluate, expand as expand_launch_file, \
    expand_with_includes, merged_parameters  # noqa: E402, I100
from pilsbot_navigation.bag_replay import BAG_PREFIX, BAG_TF, BAG_TF_STATIC, \
    CLOCK_RATE, LOCALIZATION_TOPICS  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / 'launch' / 'replay.launch.py'
FIXTURE = PACKAGE / 'test' / 'data' / 'replay_citysim_block'

# A Kohlfahrt log from the Humble robot, recorded while the localisation ran.
HUMBLE_KOHLFAHRT_LOG = {
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/robot_description': 'std_msgs/msg/String',
    '/joint_states': 'sensor_msgs/msg/JointState',
    '/odom': 'nav_msgs/msg/Odometry',
    '/fix': 'sensor_msgs/msg/NavSatFix',
    '/imu/data': 'sensor_msgs/msg/Imu',
    '/gps/filtered': 'sensor_msgs/msg/NavSatFix',
    '/odometry/global': 'nav_msgs/msg/Odometry',
}
# A legacy log after the legacy-log converter: odometry and GNSS.
CONVERTED_LEGACY_LOG = {topic: kind for topic, kind in HUMBLE_KOHLFAHRT_LOG.items()
                        if topic not in ('/imu/data', '/gps/filtered', '/odometry/global')}
# recording.yaml's commands group, as log_kohl.launch.py groups:=all records it.
COMMANDS = {
    '/joy': 'sensor_msgs/msg/Joy',
    '/pilsbot_velocity_controller/cmd_vel': 'ackermann_msgs/msg/AckermannDriveStamped',
    '/cmd/headlight': 'std_msgs/msg/Bool',
    '/lighting/brake': 'std_msgs/msg/Bool',
}


def write_bag(path, topics):
    """Write an MCAP bag directory with the given topics and no messages."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, kind in topics.items():
        writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind,
                                                     serialization_format='cdr'))
    del writer  # closes the bag and writes metadata.yaml
    return path


@pytest.fixture
def humble_kohlfahrt_log(tmp_path):
    return write_bag(tmp_path / 'kohlfahrt', HUMBLE_KOHLFAHRT_LOG)


@pytest.fixture
def converted_legacy_log(tmp_path):
    return write_bag(tmp_path / 'legacy', CONVERTED_LEGACY_LOG)


@pytest.fixture
def bag_with_commands(tmp_path):
    return write_bag(tmp_path / 'commands', {**HUMBLE_KOHLFAHRT_LOG, **COMMANDS})


@pytest.fixture
def no_domain(monkeypatch):
    # The tests' own environment must not decide the domain warning.
    monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)


class Launched:
    """What the launch file starts for some arguments."""

    def __init__(self, **arguments):
        arguments.setdefault('foxglove', 'false')
        # The included localization.launch.py is expanded in place: its
        # nodes are among the actions, the include among the includes.
        self.context, self.actions, self.includes = expand_with_includes(LAUNCH_FILE,
                                                                         **arguments)

    def of_type(self, kind):
        return [action for action in self.actions if isinstance(action, kind)]

    def node(self, executable):
        found = [node for node in self.of_type(Node) if node.node_executable == executable]
        assert len(found) == 1, [node.node_executable for node in self.of_type(Node)]
        return found[0]

    def parameters(self, executable):
        return merged_parameters(self.context, self.node(executable)._Node__parameters)

    def remappings(self, executable):
        return {evaluate(self.context, source): evaluate(self.context, target)
                for source, target in self.node(executable)._Node__remappings or []}

    def localization(self):
        [include] = self.includes
        source = include.launch_description_source
        path = evaluate(self.context, source._LaunchDescriptionSource__location)
        arguments = {evaluate(self.context, name): evaluate(self.context, value)
                     for name, value in include.launch_arguments}
        return Path(path), arguments

    def player(self):
        [timer] = self.of_type(TimerAction)
        [player] = [action for action in timer.actions if isinstance(action, ExecuteProcess)]
        return timer, [evaluate(self.context, part) for part in player.cmd]

    def play_option(self, name, count=1):
        _, cmd = self.player()
        index = cmd.index(name)
        return cmd[index + 1:index + 1 + count]

    def play_list(self, name):
        _, cmd = self.player()
        if name not in cmd:
            return []
        index = cmd.index(name)
        values = []
        for part in cmd[index + 1:]:
            if part.startswith('--'):
                break
            values.append(part)
        return values

    def played_topics(self):
        return self.play_list('--topics')

    def player_remaps(self):
        return dict(part.split(':=') for part in self.play_list('--remap'))

    def executables(self):
        return [node.node_executable for node in self.of_type(Node)]

    def messages(self):
        return [evaluate(self.context, action.msg) for action in self.of_type(LogInfo)]


# --- Arguments ----------------------------------------------------------------------

def test_the_bag_is_required():
    with pytest.raises(RuntimeError, match='bag:='):
        Launched()


def test_a_missing_bag_stops_the_launch(tmp_path):
    with pytest.raises(RuntimeError, match='no bag'):
        Launched(bag=str(tmp_path / 'nothing'))


@pytest.mark.parametrize('missing', ['/fix', '/odom', '/tf'])
def test_a_bag_without_what_the_localisation_needs_stops_the_launch(tmp_path, missing):
    path = write_bag(tmp_path / 'bag',
                     {t: k for t, k in HUMBLE_KOHLFAHRT_LOG.items() if t != missing})

    with pytest.raises(RuntimeError, match=missing):
        Launched(bag=str(path))


@pytest.mark.parametrize('name, value', [
    ('rate', '0'), ('rate', 'fast'), ('start_offset', '-3'), ('delay', '-1'),
    ('exclude_topics', 'imu/data'),
    ('foxglove_port', '0'), ('foxglove_port', '65536'), ('foxglove_port', '8765.9'),
    ('foxglove_port', '8765.0'), ('foxglove_port', 'port'), ('foxglove_port', '')])
def test_bad_values_stop_the_launch(humble_kohlfahrt_log, name, value):
    with pytest.raises(RuntimeError, match=name):
        Launched(bag=str(humble_kohlfahrt_log), foxglove='true', **{name: value})


@pytest.mark.parametrize('name, value', [
    ('covariances', 'foxy'), ('recorded_epe', 'foxy'), ('commands', 'yes')])
def test_choices_stop_the_launch(humble_kohlfahrt_log, name, value):
    with pytest.raises(Exception, match=name):
        Launched(bag=str(humble_kohlfahrt_log), **{name: value})


# --- The player ------------------------------------------------------------------------

def test_the_bag_is_played_with_the_clock(humble_kohlfahrt_log):
    timer, cmd = Launched(bag=str(humble_kohlfahrt_log)).player()

    assert cmd[:4] == ['ros2', 'bag', 'play', str(humble_kohlfahrt_log)]
    assert cmd[cmd.index('--clock') + 1] == str(CLOCK_RATE)


def test_playback_starts_after_the_delay(humble_kohlfahrt_log):
    # The localisation subscribes first, or it misses the first messages.
    launched = Launched(bag=str(humble_kohlfahrt_log), delay='4.5')
    timer, _ = launched.player()
    period = timer.period
    if not isinstance(period, float):
        period = float(evaluate(launched.context, period))

    assert period == 4.5


def test_a_humble_kohlfahrt_log_is_played_without_the_localisation_and_robot_description(
        humble_kohlfahrt_log):
    played = Launched(bag=str(humble_kohlfahrt_log)).played_topics()

    assert sorted(played) == ['/fix', '/imu/data', '/joint_states', '/odom', '/tf',
                              '/tf_static']


def test_a_converted_legacy_log_is_played_without_imu(converted_legacy_log):
    launched = Launched(bag=str(converted_legacy_log))

    assert sorted(launched.played_topics()) == ['/fix', '/joint_states', '/odom', '/tf',
                                                '/tf_static']
    assert any('/imu/data' in message and 'odometry and GNSS' in message
               for message in launched.messages())


def test_exclude_topics_leaves_the_imu_out_of_a_humble_kohlfahrt_log(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log), exclude_topics='/imu/data')

    assert '/imu/data' not in launched.played_topics()
    assert any('/imu/data' in message for message in launched.messages())


def test_the_bags_tf_goes_to_the_filter(humble_kohlfahrt_log):
    remaps = Launched(bag=str(humble_kohlfahrt_log)).player_remaps()

    assert remaps['/tf'] == BAG_TF
    assert remaps['/tf_static'] == BAG_TF_STATIC


# --- Commands to the robot ------------------------------------------------------------

def test_commands_to_the_robot_are_not_played(bag_with_commands):
    launched = Launched(bag=str(bag_with_commands))

    assert set(launched.played_topics()) & set(COMMANDS) == set()
    assert any('/joy' in message and 'commands' in message for message in launched.messages())


def test_commands_true_plays_them_out_of_the_robots_reach(bag_with_commands):
    launched = Launched(bag=str(bag_with_commands), commands='true')
    remaps = launched.player_remaps()

    assert set(COMMANDS) <= set(launched.played_topics())
    for topic in COMMANDS:
        assert remaps[topic] == f'{BAG_PREFIX}{topic}'


# --- The covariances ------------------------------------------------------------------

def controller_config():
    from ament_index_python.packages import get_package_share_directory, \
        PackageNotFoundError
    import yaml
    try:
        share = Path(get_package_share_directory('pilsbot_control'))
    except PackageNotFoundError:
        pytest.skip('pilsbot_control is not installed')
    config = yaml.safe_load((share / 'config' / 'acker_diff_controller.yaml').read_text())
    return config['pilsbot_velocity_controller']['ros__parameters']


def test_odometry_and_fixes_get_the_current_covariances_by_default(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log))
    remaps = launched.player_remaps()
    parameters = launched.parameters('bag_covariances.py')
    controller = controller_config()

    assert remaps['/odom'] == f'{BAG_PREFIX}/odom'
    assert remaps['/fix'] == f'{BAG_PREFIX}/fix'
    assert launched.remappings('bag_covariances.py') == {
        'bag/odom': f'{BAG_PREFIX}/odom', 'bag/fix': f'{BAG_PREFIX}/fix',
        'odom': '/odom', 'fix': '/fix'}
    assert parameters['use_sim_time'] is True
    assert parameters['twist_covariance_diagonal'] == \
        pytest.approx(controller['twist_covariance_diagonal'])
    assert parameters['pose_covariance_diagonal'] == \
        pytest.approx(controller['pose_covariance_diagonal'])
    # Every bag so far: nmea_navsat_driver's default epe.
    assert parameters['recorded_epe'] == 'driver_default'


def test_recorded_epe_passes_to_bag_covariances(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log), recorded_epe='current')

    assert launched.parameters('bag_covariances.py')['recorded_epe'] == 'current'


def test_the_launch_names_the_epe_it_assumes_and_what_a_newer_bag_needs(humble_kohlfahrt_log):
    # The bag cannot tell which epe it was recorded with: the launch says
    # what it assumes, and what a bag recorded with today's epe
    # (pilsbot/pilsbot_gnss_receiver#2 on the robot) would get by mistake.
    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log)).messages())

    assert 'recorded_epe:=driver_default' in messages
    assert '4 m, SBAS 0.1 m' in messages
    assert 'pilsbot/pilsbot_gnss_receiver#2' in messages
    assert 'recorded_epe:=current' in messages
    # (2.1 / 4)^2 and (1.7 / 0.1)^2.
    assert 'x 0.276' in messages
    assert 'x 289' in messages


def test_recorded_epe_current_names_the_epe_it_assumes(humble_kohlfahrt_log):
    messages = '\n'.join(
        Launched(bag=str(humble_kohlfahrt_log), recorded_epe='current').messages())

    assert 'recorded_epe:=current' in messages
    assert '2.1 m, SBAS 1.7 m' in messages
    assert 'recorded_epe:=driver_default' in messages


def test_covariances_recorded_plays_odometry_and_fixes_as_they_are(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log), covariances='recorded')
    remaps = launched.player_remaps()

    assert 'bag_covariances.py' not in launched.executables()
    assert '/odom' not in remaps
    assert '/fix' not in remaps
    assert any('recorded covariances' in message for message in launched.messages())


# --- Warnings -------------------------------------------------------------------------

def test_a_start_offset_warns_of_the_static_frames_before_it(humble_kohlfahrt_log):
    # Humble's player skips everything before the offset, /tf_static too.
    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log), start_offset='30').messages())

    assert '/tf_static' in messages and 'start_offset' in messages


def test_no_warning_of_static_frames_from_the_start(humble_kohlfahrt_log):
    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log)).messages())

    assert 'start_offset' not in messages


def test_the_default_domain_warns_that_the_robot_may_get_the_replay(humble_kohlfahrt_log,
                                                                    no_domain):
    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log)).messages())

    assert 'ROS_DOMAIN_ID' in messages and 'ROS_LOCALHOST_ONLY' in messages


@pytest.mark.parametrize('variable, value', [('ROS_DOMAIN_ID', '64'),
                                             ('ROS_LOCALHOST_ONLY', '1')])
def test_an_own_domain_does_not_warn(humble_kohlfahrt_log, no_domain, monkeypatch, variable,
                                     value):
    monkeypatch.setenv(variable, value)

    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log)).messages())

    assert 'ROS_LOCALHOST_ONLY' not in messages


@pytest.mark.parametrize('value', ['0', ''])
def test_domain_0_is_the_default_domain(humble_kohlfahrt_log, no_domain, monkeypatch, value):
    monkeypatch.setenv('ROS_DOMAIN_ID', value)

    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log)).messages())

    assert 'ROS_LOCALHOST_ONLY' in messages


def test_rate_and_start_offset_pass_to_the_player(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log), rate='0.5', start_offset='20')

    assert launched.play_option('--rate') == ['0.5']
    assert launched.play_option('--start-offset') == ['20.0']


def test_the_end_of_the_bag_is_reported(humble_kohlfahrt_log):
    handlers = Launched(bag=str(humble_kohlfahrt_log)).of_type(RegisterEventHandler)

    assert len(handlers) == 1


def test_what_is_not_played_is_logged(humble_kohlfahrt_log):
    messages = '\n'.join(Launched(bag=str(humble_kohlfahrt_log)).messages())

    for topic in ['/gps/filtered', '/odometry/global', '/robot_description']:
        assert topic in messages


# --- The current URDF's frames -----------------------------------------------------

def test_robot_state_publisher_publishes_the_current_urdf_in_bag_time(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log))
    parameters = launched.parameters('robot_state_publisher')

    assert parameters['use_sim_time'] is True
    description = parameters['robot_description']
    for frame in ['base_footprint', 'gps', 'imu_link']:
        assert f'<link name="{frame}"' in description


def test_robot_state_publisher_reads_the_bags_joint_states(humble_kohlfahrt_log):
    remappings = Launched(bag=str(humble_kohlfahrt_log)).remappings('robot_state_publisher')

    assert remappings.get('joint_states', '/joint_states') == '/joint_states'


def test_the_tf_filter_knows_the_urdf_and_whether_the_bag_has_joint_states(
        tmp_path, humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log))
    parameters = launched.parameters('bag_tf_filter.py')

    assert parameters['use_sim_time'] is True
    assert parameters['robot_description'] == \
        launched.parameters('robot_state_publisher')['robot_description']
    assert parameters['joint_states'] is True

    without = write_bag(tmp_path / 'no_joints',
                        {t: k for t, k in HUMBLE_KOHLFAHRT_LOG.items() if t != '/joint_states'})
    assert Launched(bag=str(without)).parameters('bag_tf_filter.py')['joint_states'] is False


def test_the_tf_filter_reads_the_played_tf_and_publishes_tf(humble_kohlfahrt_log):
    remappings = Launched(bag=str(humble_kohlfahrt_log)).remappings('bag_tf_filter.py')

    assert remappings == {'bag/tf': BAG_TF, 'bag/tf_static': BAG_TF_STATIC,
                          'tf': '/tf', 'tf_static': '/tf_static'}


def test_robot_profile_selects_the_urdf(humble_kohlfahrt_log, tmp_path):
    with pytest.raises(Exception, match='no_such_profile'):
        Launched(bag=str(humble_kohlfahrt_log),
                 robot_profile=str(tmp_path / 'no_such_profile.yaml'))


# --- The localisation -------------------------------------------------------------------

def test_the_localisation_is_the_ekf_backend_in_bag_time(humble_kohlfahrt_log):
    path, arguments = Launched(bag=str(humble_kohlfahrt_log)).localization()

    assert path == PACKAGE / 'launch' / 'localization.launch.py'
    assert arguments['backend'] == 'ekf'
    assert arguments['use_sim_time'] == 'true'


def test_site_datum_and_start_heading_pass_to_the_localisation(humble_kohlfahrt_log):
    _, arguments = Launched(bag=str(humble_kohlfahrt_log), site='/sites/elsewhere.yaml',
                            datum='first_fix', start_heading='90').localization()

    assert arguments['site'] == '/sites/elsewhere.yaml'
    assert arguments['datum'] == 'first_fix'
    assert arguments['start_heading'] == '90'


def test_the_localisation_defaults_are_the_localisation_launch_files(humble_kohlfahrt_log):
    _, arguments = Launched(bag=str(humble_kohlfahrt_log)).localization()

    assert arguments['site'] == 'bremen_marktplatz'
    assert arguments['datum'] == 'site'
    assert arguments['start_heading'] == ''


# The topics this package's localisation nodes publish, by their names in
# the node (localization.launch.py remaps them; a played copy would be a
# second publisher).
LOCALIZATION_OUTPUTS = {
    'ekf_node': ['odometry/filtered'],
    'navsat_transform_node': ['gps/filtered', 'odometry/gps'],
    'gnss_odometry_guard.py': ['odometry/gps'],
    'heading_initialiser.py': ['set_pose'],
    'rtabmap_map_offset.py': ['odometry/filtered'],
}


def published_topics(context, nodes):
    """Return the root-namespace topics the localisation's nodes publish."""
    topics = set()
    for node in nodes:
        remappings = {evaluate(context, source): evaluate(context, target)
                      for source, target in node._Node__remappings or []}
        for name in LOCALIZATION_OUTPUTS.get(node.node_executable, []):
            target = remappings.get(name, name)
            topics.add(target if target.startswith('/') else f'/{target}')
    return topics


def test_the_replay_runs_the_ekf_localisation_with_map_to_odom(humble_kohlfahrt_log):
    # localization.launch.py, included without a GroupAction, sees the
    # replay's launch configurations: its checks and defaults must still
    # give the EKF that publishes map -> odom, and no rtabmap.
    launched = Launched(bag=str(humble_kohlfahrt_log))
    executables = launched.executables()

    for executable in ['ekf_node', 'navsat_transform_node', 'gnss_odometry_guard.py',
                       'heading_initialiser.py']:
        assert executable in executables
    assert 'rtabmap_map_offset.py' not in executables
    assert not [node for node in launched.of_type(Node)
                if node.node_package.startswith('rtabmap')]
    parameters = launched.parameters('ekf_node')
    assert parameters['publish_tf'] is True
    assert parameters['use_sim_time'] is True
    assert launched.parameters('navsat_transform_node')['use_sim_time'] is True


def test_nothing_the_replayed_localisation_publishes_is_played(tmp_path):
    # A bag recorded with -a holds every topic of the live localisation.
    recorded = {topic: 'nav_msgs/msg/Odometry' for topic in LOCALIZATION_TOPICS}
    path = write_bag(tmp_path / 'all', {**recorded, **HUMBLE_KOHLFAHRT_LOG})
    launched = Launched(bag=str(path))
    published = published_topics(launched.context, launched.of_type(Node))

    assert {'/odometry/global', '/gps/filtered', '/odometry/gps',
            '/navsat_transform/odometry/gps', '/set_pose'} <= published
    assert published <= set(LOCALIZATION_TOPICS)
    assert not published & set(launched.played_topics())


@pytest.mark.parametrize('backend', ['ekf', 'rtabmap'])
def test_bag_replay_knows_what_either_backend_publishes(backend):
    # A bag recorded while backend:=rtabmap ran holds its robot in map
    # (/odometry/filtered): the replay's EKF must not get a copy of it.
    context, actions = expand_launch_file(PACKAGE / 'launch' / 'localization.launch.py',
                                          backend=backend)
    nodes = [action for action in actions if isinstance(action, Node)]
    published = published_topics(context, nodes)

    assert published
    assert published <= set(LOCALIZATION_TOPICS)


# --- Foxglove -----------------------------------------------------------------------------

def test_foxglove_bridge_is_off_with_foxglove_false(humble_kohlfahrt_log):
    executables = [node.node_executable
                   for node in Launched(bag=str(humble_kohlfahrt_log)).of_type(Node)]

    assert 'foxglove_bridge' not in executables


def test_foxglove_bridge_shows_the_replay_read_only(humble_kohlfahrt_log):
    launched = Launched(bag=str(humble_kohlfahrt_log), foxglove='true', foxglove_port='8790')
    parameters = launched.parameters('foxglove_bridge')

    assert parameters['use_sim_time'] is True
    assert parameters['port'] == 8790
    assert Launched(bag=str(humble_kohlfahrt_log), foxglove='true', foxglove_port='65535') \
        .parameters('foxglove_bridge')['port'] == 65535
    assert parameters['capabilities'] == ['connectionGraph', 'assets']


def test_foxglove_is_on_by_default(humble_kohlfahrt_log):
    context, actions = expand_launch_file(LAUNCH_FILE, bag=str(humble_kohlfahrt_log))

    assert any(isinstance(action, Node) and action.node_executable == 'foxglove_bridge'
               for action in actions)


# --- The test bag ---------------------------------------------------------------------------

def test_the_test_bag_replays_with_the_imu():
    launched = Launched(bag=str(FIXTURE))

    assert '/imu/data' in launched.played_topics()
    assert '/ground_truth/pilsbot' in launched.played_topics()
    assert launched.parameters('bag_tf_filter.py')['joint_states'] is True
    # It holds the sim's drive commands: never played.
    assert '/pilsbot_velocity_controller/cmd_vel' not in launched.played_topics()
