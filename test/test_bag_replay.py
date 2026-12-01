# The bag replay's decisions, without a ROS graph: which of a bag's topics
# are played, the `ros2 bag play` command, which of the bag's transforms
# the replay publishes itself (the current URDF, the localisation), and the
# contract with pilsbot_bringup's recording.yaml.
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation import bag_replay  # noqa: E402, I100
from pilsbot_navigation.bag_replay import Bag, BAG_PREFIX, BAG_TF, BAG_TF_STATIC, \
    LOCALIZATION_TOPICS, TransformFilter  # noqa: E402

FIXTURE = Path(__file__).resolve().parent / 'data' / 'replay_citysim_block'

# A Kohlfahrt log from the Humble robot: recorded with `log_kohl.launch.py
# groups:=all` while the localisation ran (the topics of recording.yaml,
# without the camera).
HUMBLE_KOHLFAHRT_LOG_TOPICS = {
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/robot_description': 'std_msgs/msg/String',
    '/joint_states': 'sensor_msgs/msg/JointState',
    '/dynamic_joint_states': 'control_msgs/msg/DynamicJointState',
    '/odom': 'nav_msgs/msg/Odometry',
    '/rosout': 'rcl_interfaces/msg/Log',
    '/fix': 'sensor_msgs/msg/NavSatFix',
    '/imu/data': 'sensor_msgs/msg/Imu',
    '/gps/filtered': 'sensor_msgs/msg/NavSatFix',
    '/odometry/global': 'nav_msgs/msg/Odometry',
}

URDF = """<?xml version="1.0"?>
<robot name="pilsbot">
  <link name="base_footprint"/>
  <link name="base_link"/>
  <link name="gps"/>
  <link name="imu_link"/>
  <link name="steering_axle"/>
  <link name="front_axle"/>
  <link name="front_wheel_left"/>
  <joint name="base_footprint_joint" type="fixed">
    <parent link="base_footprint"/><child link="base_link"/>
  </joint>
  <joint name="gps_joint" type="fixed">
    <parent link="base_link"/><child link="gps"/>
  </joint>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/><child link="imu_link"/>
  </joint>
  <joint name="steering_axle_mount_joint" type="fixed">
    <parent link="base_link"/><child link="steering_axle"/>
  </joint>
  <joint name="steering_axle_joint" type="revolute">
    <parent link="steering_axle"/><child link="front_axle"/>
    <limit lower="-1.58" upper="1.58" effort="1" velocity="1"/>
  </joint>
  <joint name="front_wheel_left_joint" type="continuous">
    <parent link="front_axle"/><child link="front_wheel_left"/>
  </joint>
</robot>
"""


def bag(topics=None):
    topics = HUMBLE_KOHLFAHRT_LOG_TOPICS if topics is None else topics
    return Bag(uri='/bags/kohl', storage_id='', topics=dict(topics))


# --- Which topics are played -------------------------------------------------------

def test_the_localisation_topics_are_not_played():
    # The replay's own localisation publishes them; a played copy would be a
    # second publisher with the recorded (old) estimate.
    played = bag_replay.played_topics(bag())

    for topic in ['/gps/filtered', '/odometry/global']:
        assert topic not in played


@pytest.mark.parametrize('topic', [
    '/odometry/gps',  # the EKF fuses it: a played copy would be fused twice
    '/navsat_transform/odometry/gps',
    '/set_pose',  # would reset the replay's EKF to the recorded pose
    '/datum',  # would move map (datum:=first_fix)
    '/odometry/filtered',  # backend:=rtabmap's robot in map
])
def test_every_topic_the_localisation_publishes_is_not_played(topic):
    # Bags recorded with `ros2 bag record -a` hold them too.
    assert topic in LOCALIZATION_TOPICS
    assert topic not in bag_replay.played_topics(
        bag({**HUMBLE_KOHLFAHRT_LOG_TOPICS, topic: 'x/msg/Y'}))


@pytest.mark.parametrize('topic', ['/robot_description', '/clock', '/parameter_events'])
def test_what_the_replay_publishes_itself_is_not_played(topic):
    # robot_state_publisher publishes the current URDF, the player /clock.
    assert topic not in bag_replay.played_topics(
        bag({**HUMBLE_KOHLFAHRT_LOG_TOPICS, topic: 'x/msg/Y'}))


@pytest.mark.parametrize('topic', [
    # recording.yaml's commands group
    '/joy', '/pilsbot_velocity_controller/cmd_vel', '/pilsbot_velocity_controller/cmd_vel_out',
    '/cmd/headlight', '/cmd/turn_left', '/cmd/flash', '/lighting/indicator/left',
    '/lighting/party',
    # and what a bag recorded with -a may have: other drive commands, the
    # gamepad's rumble and LEDs, new lights
    '/cmd_vel', '/cmd_vel_unstamped', '/pilsbot_velocity_controller/cmd_vel_unstamped',
    '/joy/set_feedback', '/cmd/hazard', '/lighting/fog',
])
def test_commands_to_the_robot_are_not_played(topic):
    # The desktop and the robot share the default ROS_DOMAIN_ID on the same
    # LAN: a played command would drive the robot or switch its lights.
    assert bag_replay.is_command(topic)
    assert topic not in bag_replay.played_topics(
        bag({**HUMBLE_KOHLFAHRT_LOG_TOPICS, topic: 'x/msg/Y'}))


@pytest.mark.parametrize('topic', ['/odom', '/fix', '/imu/data', '/joint_states',
                                   '/dynamic_joint_states', '/rosout', '/joystick_status',
                                   '/lighting_status', '/commands_seen'])
def test_what_only_looks_like_a_command_is_not_one(topic):
    assert not bag_replay.is_command(topic)


def test_commands_true_plays_the_commands_under_the_bag_prefix():
    # To look at them in Foxglove, out of reach of the robot's nodes.
    topics = {**HUMBLE_KOHLFAHRT_LOG_TOPICS, '/joy': 'sensor_msgs/msg/Joy',
              '/pilsbot_velocity_controller/cmd_vel': 'ackermann_msgs/msg/AckermannDriveStamped'}

    played = bag_replay.played_topics(bag(topics), commands=True)
    remaps = bag_replay.player_remaps(played, commands=True)

    assert '/joy' in played
    assert remaps['/joy'] == f'{BAG_PREFIX}/joy'
    assert remaps['/pilsbot_velocity_controller/cmd_vel'] == \
        f'{BAG_PREFIX}/pilsbot_velocity_controller/cmd_vel'
    assert '/joy' not in bag_replay.player_remaps(played, commands=False)


def test_skipped_commands_are_named():
    topics = {**HUMBLE_KOHLFAHRT_LOG_TOPICS, '/joy': 'sensor_msgs/msg/Joy'}

    assert '/joy' in bag_replay.skipped_topics(bag(topics))
    assert '/joy' not in bag_replay.skipped_topics(bag(topics), commands=True)
    assert bag_replay.command_topics(bag(topics)) == ['/joy']


def test_everything_else_in_the_bag_is_played():
    assert bag_replay.played_topics(bag()) == sorted([
        '/tf', '/tf_static', '/joint_states', '/dynamic_joint_states', '/odom', '/rosout',
        '/fix', '/imu/data'])


def test_a_converted_legacy_log_without_imu_and_localisation_plays_what_it_has():
    topics = {name: kind for name, kind in HUMBLE_KOHLFAHRT_LOG_TOPICS.items()
              if name not in ('/imu/data', '/gps/filtered', '/odometry/global')}

    assert bag_replay.played_topics(bag(topics)) == sorted([
        '/tf', '/tf_static', '/joint_states', '/dynamic_joint_states', '/odom', '/rosout',
        '/fix'])


def test_exclude_leaves_out_more_topics():
    played = bag_replay.played_topics(bag(), exclude=['/imu/data', '/rosout'])

    assert '/imu/data' not in played
    assert '/rosout' not in played
    assert '/odom' in played


def test_excluding_a_topic_the_bag_does_not_have_is_fine():
    assert bag_replay.played_topics(bag(), exclude=['/camera/points']) == \
        bag_replay.played_topics(bag())


def test_skipped_topics_name_what_the_bag_has_and_is_not_played():
    assert bag_replay.skipped_topics(bag(), exclude=['/imu/data']) == \
        ['/gps/filtered', '/imu/data', '/odometry/global', '/robot_description']


@pytest.mark.parametrize('required', ['/tf', '/odom', '/fix'])
def test_the_localisation_needs_the_tf_tree_odometry_and_gnss(required):
    # /tf: odom -> base_footprint; /odom: the EKF's motion; /fix: map.
    assert bag_replay.missing_topics(bag()) == []
    topics = {name: kind for name, kind in HUMBLE_KOHLFAHRT_LOG_TOPICS.items() if name != required}

    assert bag_replay.missing_topics(bag(topics)) == [required]


def test_tf_static_is_not_required():
    # The current URDF gives the robot's static frames.
    topics = {name: kind for name, kind in HUMBLE_KOHLFAHRT_LOG_TOPICS.items()
              if name != '/tf_static'}

    assert bag_replay.missing_topics(bag(topics)) == []


def test_excluding_a_required_topic_makes_it_missing():
    assert bag_replay.missing_topics(bag(), exclude=['/fix']) == ['/fix']


@pytest.mark.parametrize('text, topics', [
    ('', []),
    ('/imu/data', ['/imu/data']),
    (' /imu/data , /rosout ', ['/imu/data', '/rosout']),
    ('/imu/data,', ['/imu/data']),
])
def test_topic_lists_are_comma_separated(text, topics):
    assert bag_replay.parse_topics(text) == topics


@pytest.mark.parametrize('text', ['imu/data', '/imu/data /rosout', '/imu data'])
def test_topic_lists_take_absolute_names_only(text):
    with pytest.raises(ValueError, match='absolute topic names'):
        bag_replay.parse_topics(text)


# --- The ros2 bag play command ------------------------------------------------------

def command(**overrides):
    arguments = {'bag': bag(), 'topics': ['/fix', '/odom', '/tf', '/tf_static'],
                 'rate': 1.0, 'start_offset': 0.0}
    arguments.update(overrides)
    arguments.setdefault('remaps', bag_replay.player_remaps(arguments['topics']))
    return bag_replay.play_command(**arguments)


def option(cmd, name, count=1):
    index = cmd.index(name)
    return cmd[index + 1:index + 1 + count]


def remap_option(cmd):
    """Return the --remap option's from:=to pairs as a dict."""
    index = cmd.index('--remap')
    pairs = {}
    for part in cmd[index + 1:]:
        if part.startswith('--'):
            break
        source, target = part.split(':=')
        pairs[source] = target
    return pairs


def test_the_player_publishes_the_clock_from_the_bags_time():
    cmd = command()

    assert cmd[:4] == ['ros2', 'bag', 'play', '/bags/kohl']
    assert option(cmd, '--clock') == [str(bag_replay.CLOCK_RATE)]
    assert bag_replay.CLOCK_RATE >= 100  # the EKF runs at 30 Hz


def test_the_player_plays_only_the_chosen_topics():
    assert option(command(), '--topics', 4) == ['/fix', '/odom', '/tf', '/tf_static']


def test_the_bags_tf_is_played_to_the_filter():
    remaps = remap_option(command())

    assert remaps['/tf'] == BAG_TF
    assert remaps['/tf_static'] == BAG_TF_STATIC


def test_the_bags_odometry_and_fixes_are_played_to_bag_covariances():
    # It publishes /odom and /fix with the current covariances.
    remaps = remap_option(command())

    assert remaps['/odom'] == f'{BAG_PREFIX}/odom'
    assert remaps['/fix'] == f'{BAG_PREFIX}/fix'


def test_with_the_recorded_covariances_odometry_and_fixes_are_played_as_they_are():
    topics = ['/fix', '/odom', '/tf', '/tf_static']
    remaps = remap_option(command(remaps=bag_replay.player_remaps(topics, covariances=False)))

    assert '/odom' not in remaps
    assert '/fix' not in remaps
    assert remaps['/tf'] == BAG_TF


def test_without_remaps_there_is_no_remap_option():
    assert '--remap' not in command(remaps={})


def test_the_rate_and_start_offset_pass_through():
    cmd = command(rate=2.5, start_offset=12.0)

    assert option(cmd, '--rate') == ['2.5']
    assert option(cmd, '--start-offset') == ['12.0']


def test_a_single_file_bag_names_its_storage():
    cmd = command(bag=Bag(uri='/bags/kohl_0.mcap', storage_id='mcap',
                          topics=HUMBLE_KOHLFAHRT_LOG_TOPICS))

    assert cmd[3] == '/bags/kohl_0.mcap'
    assert option(cmd, '--storage') == ['mcap']


def test_a_bag_directory_lets_the_player_find_its_storage():
    assert '--storage' not in command()


def test_the_player_ignores_the_keyboard():
    # The launch has no terminal for it; pause with the player's services.
    assert '--disable-keyboard-controls' in command()


@pytest.mark.parametrize('rate', [0.0, -1.0, float('nan'), float('inf')])
def test_the_rate_must_be_positive(rate):
    with pytest.raises(ValueError, match='rate'):
        command(rate=rate)


@pytest.mark.parametrize('offset', [-1.0, float('nan')])
def test_the_start_offset_must_not_be_negative(offset):
    with pytest.raises(ValueError, match='start_offset'):
        command(start_offset=offset)


# --- Reading a bag's topics -----------------------------------------------------------

def test_a_bag_directory_is_read_from_its_metadata():
    recorded = bag_replay.read_bag(FIXTURE)

    assert recorded.uri == str(FIXTURE)
    assert recorded.storage_id == ''
    assert recorded.topics['/fix'] == 'sensor_msgs/msg/NavSatFix'
    assert recorded.topics['/tf'] == 'tf2_msgs/msg/TFMessage'


def test_a_single_mcap_file_is_a_bag_too():
    path = FIXTURE / 'replay_citysim_block_0.mcap'

    recorded = bag_replay.read_bag(path)

    assert recorded.uri == str(path)
    assert recorded.storage_id == 'mcap'
    assert '/odom' in recorded.topics


def test_a_missing_bag_says_so(tmp_path):
    with pytest.raises(FileNotFoundError, match='no bag'):
        bag_replay.read_bag(tmp_path / 'nothing')


def test_a_directory_without_a_bag_says_so(tmp_path):
    with pytest.raises(ValueError, match='not a bag'):
        bag_replay.read_bag(tmp_path)


def test_a_file_that_is_not_a_bag_says_so(tmp_path):
    path = tmp_path / 'notes.txt'
    path.write_text('hello')

    with pytest.raises(ValueError, match='not a bag'):
        bag_replay.read_bag(path)


# --- The robot's frames from the current URDF -------------------------------------

def test_the_urdf_gives_the_root_and_the_fixed_and_moving_frames():
    frames = bag_replay.robot_frames(URDF)

    assert frames.root == 'base_footprint'
    assert frames.fixed == {'base_link', 'gps', 'imu_link', 'steering_axle'}
    assert frames.moving == {'front_axle', 'front_wheel_left'}


def test_a_urdf_needs_one_root():
    two_roots = URDF.replace('<link name="gps"/>', '<link name="gps"/><link name="loose"/>')

    with pytest.raises(ValueError, match='one root'):
        bag_replay.robot_frames(two_roots)


def test_the_real_urdf_has_the_gnss_and_imu_frames():
    try:
        get_package_share_directory('pilsbot_description')
    except PackageNotFoundError:
        pytest.skip('pilsbot_description is not installed')
    frames = bag_replay.robot_frames(bag_replay.current_urdf('pilsbot'))

    assert frames.root == 'base_footprint'
    assert {'base_link', 'gps', 'imu_link'} <= frames.fixed
    assert 'steering_axle' in frames.fixed
    assert 'front_axle' in frames.moving


# --- Which of the bag's transforms are dropped --------------------------------------

def test_map_to_odom_from_the_bag_is_dropped():
    # The replay's EKF is the only publisher of map -> odom.
    assert TransformFilter(URDF, joint_states=True).drops('map', 'odom') == 'localization'


@pytest.mark.parametrize('parent, child', [
    ('rtabmap_map', 'odom'),  # backend:=rtabmap: odom's parent is rtabmap's frame
    ('map', 'rtabmap_map'),  # and the offset node's map -> rtabmap_map
    ('map', 'utm'),  # navsat_transform's broadcast_cartesian_transform
    ('utm', 'map'),
])
def test_every_transform_of_the_localisation_is_dropped(parent, child):
    assert TransformFilter(URDF, joint_states=True).drops(parent, child) == 'localization'


def test_odom_to_base_footprint_from_the_bag_is_kept():
    # The controller's odometry: the localisation needs it, nothing in the
    # replay publishes it.
    assert TransformFilter(URDF, joint_states=True).drops('odom', 'base_footprint') is None


def test_the_urdfs_fixed_frames_from_the_bag_are_dropped():
    # robot_state_publisher publishes the current URDF's on /tf_static.
    keep = TransformFilter(URDF, joint_states=True)

    for parent, child in [('base_footprint', 'base_link'), ('base_link', 'gps'),
                          ('base_link', 'imu_link')]:
        assert keep.drops(parent, child) == 'urdf'


def test_with_joint_states_the_urdfs_moving_frames_from_the_bag_are_dropped():
    # robot_state_publisher publishes them from the bag's /joint_states.
    keep = TransformFilter(URDF, joint_states=True)

    assert keep.drops('steering_axle', 'front_axle') == 'urdf'
    assert keep.drops('front_axle', 'front_wheel_left') == 'urdf'


def test_without_joint_states_the_moving_frames_come_from_the_bag():
    # robot_state_publisher has nothing to compute them from.
    keep = TransformFilter(URDF, joint_states=False)

    assert keep.drops('steering_axle', 'front_axle') is None
    assert keep.drops('base_link', 'gps') == 'urdf'


def test_frames_the_urdf_does_not_know_are_kept():
    # E.g. a static transform publisher's sensor frame in a legacy log.
    assert TransformFilter(URDF, joint_states=True).drops('base_link', 'legacy_mount') is None


def test_a_urdf_frame_under_a_foreign_parent_is_reported():
    # A legacy log not through the legacy-log converter: odom_raw -> base_link.
    keep = TransformFilter(URDF, joint_states=True)

    assert keep.drops('odom_raw', 'base_link') == 'urdf'
    assert keep.foreign_parent('odom_raw', 'base_link')
    assert not keep.foreign_parent('base_footprint', 'base_link')
    assert not keep.foreign_parent('map', 'odom')


def test_leading_slashes_do_not_matter():
    keep = TransformFilter(URDF, joint_states=True)

    assert keep.drops('/map', '/odom') == 'localization'
    assert keep.drops('/base_link', '/gps') == 'urdf'
    assert keep.drops('/odom', '/base_footprint') is None


# --- The contract with pilsbot_bringup's recording.yaml ---------------------------

def recording_config():
    try:
        share = Path(get_package_share_directory('pilsbot_bringup'))
    except PackageNotFoundError:
        pytest.skip('pilsbot_bringup is not installed')
    return yaml.safe_load((share / 'config' / 'recording.yaml').read_text())


def test_the_recorded_localisation_group_is_not_played():
    # recording.yaml: "A replay that runs its own localisation ... must not
    # play these topics".
    group = recording_config()['groups']['localization']

    assert group
    assert set(group) <= set(LOCALIZATION_TOPICS)


def test_the_recorded_commands_group_is_never_played_under_its_names():
    # The robot's drive commands, gamepad and lights: on the robot's
    # ROS_DOMAIN_ID a replay would drive it (pilsbot/pilsbot_navigation#14).
    group = recording_config()['groups']['commands']
    recorded = {topic: 'x/msg/Y' for topic in group}

    assert group
    for topic in group:
        assert bag_replay.is_command(topic), topic
    played = bag_replay.played_topics(bag({**HUMBLE_KOHLFAHRT_LOG_TOPICS, **recorded}))
    assert set(played) & set(group) == set()
    remaps = bag_replay.player_remaps(group, commands=True)
    for topic in group:
        assert remaps[topic] == f'{BAG_PREFIX}{topic}', topic


def test_every_other_recorded_group_is_played_where_the_bag_has_it():
    groups = recording_config()['groups']
    recorded = {topic: 'x/msg/Y' for name, topics in groups.items() for topic in topics}

    played = set(bag_replay.played_topics(bag(recorded)))

    for name, topics in groups.items():
        if name in ('localization', 'commands'):
            continue
        for topic in topics:
            assert topic in played or topic == '/robot_description', (name, topic)


# --- The test bag (test/data) -------------------------------------------------------

def test_the_test_bag_was_recorded_with_the_localisation_and_the_imu():
    # So the replay test sees the localisation's topics and map -> odom in
    # the bag, and the IMU to fuse.
    topics = bag_replay.read_bag(FIXTURE).topics

    for topic in ['/odom', '/fix', '/imu/data', '/tf', '/tf_static', '/joint_states',
                  '/robot_description', '/gps/filtered', '/odometry/global',
                  '/ground_truth/pilsbot']:
        assert topic in topics, topic
    assert '/clock' not in topics  # as on the robot


def test_the_test_bag_is_small():
    size = sum(path.stat().st_size for path in FIXTURE.iterdir())

    assert size < 20e6
