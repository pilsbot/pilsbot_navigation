# What replay.launch.py starts, for bags with and without the IMU and the
# localisation's topics. The launch description is expanded without
# starting anything; the bags are written here, empty but with their topics.
from pathlib import Path
import sys

from launch.actions import ExecuteProcess, IncludeLaunchDescription, LogInfo, \
    RegisterEventHandler, TimerAction
from launch_ros.actions import Node
import pytest
import rosbag2_py

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from launch_expansion import evaluate, expand as expand_launch_file, \
    merged_parameters  # noqa: E402, I100
from pilsbot_navigation.bag_replay import BAG_TF, BAG_TF_STATIC, \
    CLOCK_RATE  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE / 'launch' / 'replay.launch.py'
FIXTURE = PACKAGE / 'test' / 'data' / 'replay_citysim_block'

NEW_BAG = {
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
OLD_BAG = {topic: kind for topic, kind in NEW_BAG.items()
           if topic not in ('/imu/data', '/gps/filtered', '/odometry/global')}


def write_bag(path, topics):
    """An MCAP bag directory with the given topics and no messages."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, kind in topics.items():
        writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind,
                                                     serialization_format='cdr'))
    del writer  # closes the bag and writes metadata.yaml
    return path


@pytest.fixture
def new_bag(tmp_path):
    return write_bag(tmp_path / 'new', NEW_BAG)


@pytest.fixture
def old_bag(tmp_path):
    return write_bag(tmp_path / 'old', OLD_BAG)


class Launched:
    """What the launch file starts for some arguments."""

    def __init__(self, **arguments):
        arguments.setdefault('foxglove', 'false')
        self.context, self.actions = expand_launch_file(LAUNCH_FILE, **arguments)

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
        [include] = self.of_type(IncludeLaunchDescription)
        path = include.launch_description_source.location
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

    def played_topics(self):
        _, cmd = self.player()
        index = cmd.index('--topics')
        topics = []
        for part in cmd[index + 1:]:
            if part.startswith('--'):
                break
            topics.append(part)
        return topics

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
    path = write_bag(tmp_path / 'bag', {t: k for t, k in NEW_BAG.items() if t != missing})

    with pytest.raises(RuntimeError, match=missing):
        Launched(bag=str(path))


@pytest.mark.parametrize('name, value', [('rate', '0'), ('rate', 'fast'),
                                          ('start_offset', '-3'), ('delay', '-1'),
                                          ('exclude_topics', 'imu/data')])
def test_bad_values_stop_the_launch(new_bag, name, value):
    with pytest.raises(RuntimeError, match=name):
        Launched(bag=str(new_bag), **{name: value})


# --- The player ------------------------------------------------------------------------

def test_the_bag_is_played_with_the_clock(new_bag):
    timer, cmd = Launched(bag=str(new_bag)).player()

    assert cmd[:4] == ['ros2', 'bag', 'play', str(new_bag)]
    assert cmd[cmd.index('--clock') + 1] == str(CLOCK_RATE)


def test_playback_starts_after_the_delay(new_bag):
    # The localisation subscribes first, or it misses the first messages.
    launched = Launched(bag=str(new_bag), delay='4.5')
    timer, _ = launched.player()
    period = timer.period
    if not isinstance(period, float):
        period = float(evaluate(launched.context, period))

    assert period == 4.5


def test_a_new_bag_is_played_without_the_localisation_and_robot_description(new_bag):
    played = Launched(bag=str(new_bag)).played_topics()

    assert sorted(played) == ['/fix', '/imu/data', '/joint_states', '/odom', '/tf',
                              '/tf_static']


def test_an_old_bag_is_played_without_imu(old_bag):
    launched = Launched(bag=str(old_bag))

    assert sorted(launched.played_topics()) == ['/fix', '/joint_states', '/odom', '/tf',
                                                '/tf_static']
    assert any('/imu/data' in message and 'odometry and GNSS' in message
               for message in launched.messages())


def test_exclude_topics_leaves_the_imu_out_of_a_new_bag(new_bag):
    launched = Launched(bag=str(new_bag), exclude_topics='/imu/data')

    assert '/imu/data' not in launched.played_topics()
    assert any('/imu/data' in message for message in launched.messages())


def test_the_bags_tf_goes_to_the_filter(new_bag):
    remaps = Launched(bag=str(new_bag)).play_option('--remap', 2)

    assert remaps == [f'/tf:={BAG_TF}', f'/tf_static:={BAG_TF_STATIC}']


def test_rate_and_start_offset_pass_to_the_player(new_bag):
    launched = Launched(bag=str(new_bag), rate='0.5', start_offset='20')

    assert launched.play_option('--rate') == ['0.5']
    assert launched.play_option('--start-offset') == ['20.0']


def test_the_end_of_the_bag_is_reported(new_bag):
    handlers = Launched(bag=str(new_bag)).of_type(RegisterEventHandler)

    assert len(handlers) == 1


def test_what_is_not_played_is_logged(new_bag):
    messages = '\n'.join(Launched(bag=str(new_bag)).messages())

    for topic in ['/gps/filtered', '/odometry/global', '/robot_description']:
        assert topic in messages


# --- The current URDF's frames -----------------------------------------------------

def test_robot_state_publisher_publishes_the_current_urdf_in_bag_time(new_bag):
    launched = Launched(bag=str(new_bag))
    parameters = launched.parameters('robot_state_publisher')

    assert parameters['use_sim_time'] is True
    description = parameters['robot_description']
    for frame in ['base_footprint', 'gps', 'imu_link']:
        assert f'<link name="{frame}"' in description


def test_robot_state_publisher_reads_the_bags_joint_states(new_bag):
    remappings = Launched(bag=str(new_bag)).remappings('robot_state_publisher')

    assert remappings.get('joint_states', '/joint_states') == '/joint_states'


def test_the_tf_filter_knows_the_urdf_and_whether_the_bag_has_joint_states(tmp_path,
                                                                            new_bag):
    launched = Launched(bag=str(new_bag))
    parameters = launched.parameters('bag_tf_filter.py')

    assert parameters['use_sim_time'] is True
    assert parameters['robot_description'] == \
        launched.parameters('robot_state_publisher')['robot_description']
    assert parameters['joint_states'] is True

    without = write_bag(tmp_path / 'no_joints',
                        {t: k for t, k in NEW_BAG.items() if t != '/joint_states'})
    assert Launched(bag=str(without)).parameters('bag_tf_filter.py')['joint_states'] is False


def test_the_tf_filter_reads_the_played_tf_and_publishes_tf(new_bag):
    remappings = Launched(bag=str(new_bag)).remappings('bag_tf_filter.py')

    assert remappings == {'bag/tf': BAG_TF, 'bag/tf_static': BAG_TF_STATIC,
                          'tf': '/tf', 'tf_static': '/tf_static'}


def test_robot_profile_selects_the_urdf(new_bag, tmp_path):
    with pytest.raises(Exception, match='no_such_profile'):
        Launched(bag=str(new_bag), robot_profile=str(tmp_path / 'no_such_profile.yaml'))


# --- The localisation -------------------------------------------------------------------

def test_the_localisation_is_the_ekf_backend_in_bag_time(new_bag):
    path, arguments = Launched(bag=str(new_bag)).localization()

    assert path == PACKAGE / 'launch' / 'localization.launch.py'
    assert arguments['backend'] == 'ekf'
    assert arguments['use_sim_time'] == 'true'


def test_site_datum_and_start_heading_pass_to_the_localisation(new_bag):
    _, arguments = Launched(bag=str(new_bag), site='/sites/elsewhere.yaml',
                            datum='first_fix', start_heading='90').localization()

    assert arguments['site'] == '/sites/elsewhere.yaml'
    assert arguments['datum'] == 'first_fix'
    assert arguments['start_heading'] == '90'


def test_the_localisation_defaults_are_the_localisation_launch_files(new_bag):
    _, arguments = Launched(bag=str(new_bag)).localization()

    assert arguments['site'] == 'bremen_marktplatz'
    assert arguments['datum'] == 'site'
    assert arguments['start_heading'] == ''


# --- Foxglove -----------------------------------------------------------------------------

def test_foxglove_bridge_is_off_with_foxglove_false(new_bag):
    executables = [node.node_executable for node in Launched(bag=str(new_bag)).of_type(Node)]

    assert 'foxglove_bridge' not in executables


def test_foxglove_bridge_shows_the_replay_read_only(new_bag):
    launched = Launched(bag=str(new_bag), foxglove='true', foxglove_port='8790')
    parameters = launched.parameters('foxglove_bridge')

    assert parameters['use_sim_time'] is True
    assert parameters['port'] == 8790
    assert parameters['capabilities'] == ['connectionGraph', 'assets']


def test_foxglove_is_on_by_default(new_bag):
    context, actions = expand_launch_file(LAUNCH_FILE, bag=str(new_bag))

    assert any(isinstance(action, Node) and action.node_executable == 'foxglove_bridge'
               for action in actions)


# --- The test bag ---------------------------------------------------------------------------

def test_the_test_bag_replays_with_the_imu():
    launched = Launched(bag=str(FIXTURE))

    assert '/imu/data' in launched.played_topics()
    assert '/ground_truth/pilsbot' in launched.played_topics()
    assert launched.parameters('bag_tf_filter.py')['joint_states'] is True
