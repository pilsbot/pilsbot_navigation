"""
Replay a bag with the localisation: localization.launch.py backend:=ekf on a recorded drive.

    ros2 launch pilsbot_navigation replay.launch.py bag:=<bag directory or .mcap file>

`ros2 bag play --clock` plays the bag with its own time as /clock; every
node runs with use_sim_time. robot_state_publisher publishes the current
URDF (hardware:=real, robot_profile), with its moving frames from the bag's
/joint_states, so old bags get the frames they lack (gps, imu_link).
localization.launch.py backend:=ekf runs on the bag's /odom, /fix and, if
the bag has it, /imu/data (without, the EKF fuses odometry and GNSS only).

Exactly one publisher of each: the player leaves out what the replay
publishes itself (the localisation's topics, /robot_description, /clock;
pilsbot_navigation/bag_replay.py), and plays the bag's /tf and /tf_static
to bag_tf_filter, which drops map -> odom and the URDF's frames from them
and passes the rest on (the controller's odom -> base_footprint, frames
the URDF does not have). exclude_topics leaves out more, e.g. /imu/data to
compare a new bag with and without the IMU.

Foxy bags need pilsbot_log_tools' convert_legacy_bag first (Humble's
frames and messages). foxglove_bridge (foxglove:=true, read-only) shows
the replay; when the bag has played, the localisation keeps running until
Ctrl-C.
"""

import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, \
    IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from pilsbot_navigation import bag_replay

LAUNCH = Path(__file__).resolve().parent
# foxglove_bridge only shows data: no publishing, no service calls, no
# parameters (pilsbot_bringup's read-only default).
FOXGLOVE_READ_ONLY = ['connectionGraph', 'assets']
FOXGLOVE_NO_CLIENT_TOPICS = ['(?!)']


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'bag', default_value='',
            description='The bag: a bag directory, or a single .mcap or .db3 file.'),
        DeclareLaunchArgument(
            'rate', default_value='1.0', description='Playback rate (1.0: as recorded).'),
        DeclareLaunchArgument(
            'start_offset', default_value='0.0',
            description='Start this many seconds into the bag.'),
        DeclareLaunchArgument(
            'delay', default_value='2.0',
            description='Seconds before playback starts, so the localisation subscribes first.'),
        DeclareLaunchArgument(
            'exclude_topics', default_value='',
            description='More topics not to play, comma-separated (e.g. /imu/data).'),
        DeclareLaunchArgument(
            'robot_profile', default_value='pilsbot',
            description='Robot profile for the URDF: a name shipped with pilsbot_description, '
                        'or a path.'),
        DeclareLaunchArgument(
            'site', default_value='bremen_marktplatz',
            description='localization.launch.py: the site origin (a file in config/sites/ by '
                        'name, or a path).'),
        DeclareLaunchArgument(
            'datum', default_value='site', choices=['site', 'first_fix'],
            description='localization.launch.py: site, or first_fix (the bag\'s first fix).'),
        DeclareLaunchArgument(
            'start_heading', default_value='',
            description='localization.launch.py: the heading at the bag\'s start, degrees '
                        'east-north; empty: from the GNSS track after 20 m.'),
        DeclareLaunchArgument(
            'foxglove', default_value='true', choices=['true', 'false'],
            description='Start foxglove_bridge (read-only) to show the replay.'),
        DeclareLaunchArgument(
            'foxglove_port', default_value='8765', description='foxglove_bridge\'s port.'),
        OpaqueFunction(function=launch_setup),
    ])


def number(context, name, minimum, inclusive=True):
    text = LaunchConfiguration(name).perform(context)
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or value < minimum or (not inclusive and value == minimum):
        relation = '>=' if inclusive else '>'
        raise RuntimeError(f'Launch argument "{name}" must be a number {relation} {minimum:g}, '
                           f'not "{text}".')
    return value


def read_bag(context):
    path = LaunchConfiguration('bag').perform(context)
    if not path:
        raise RuntimeError('replay.launch.py needs the bag: bag:=<bag directory or .mcap file>')
    try:
        return bag_replay.read_bag(Path(path).expanduser())
    except (OSError, ValueError) as error:
        raise RuntimeError(f'bag:="{path}": {error}') from error


def exclude_topics(context):
    try:
        return bag_replay.parse_topics(LaunchConfiguration('exclude_topics').perform(context))
    except ValueError as error:
        raise RuntimeError(f'Launch argument "exclude_topics" {error}') from error


def robot_state_publisher_node(urdf):
    # Its /joint_states is the bag's.
    return Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}])


def bag_tf_filter_node(urdf, joint_states):
    return Node(
        package='pilsbot_navigation', executable='bag_tf_filter.py', name='bag_tf_filter',
        output='screen',
        parameters=[{'robot_description': urdf, 'joint_states': joint_states,
                     'use_sim_time': True}],
        remappings=[('bag/tf', bag_replay.BAG_TF), ('bag/tf_static', bag_replay.BAG_TF_STATIC),
                    ('tf', '/tf'), ('tf_static', '/tf_static')])


def localization(context):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(LAUNCH / 'localization.launch.py')),
        launch_arguments={
            'backend': 'ekf',
            'use_sim_time': 'true',
            'site': LaunchConfiguration('site').perform(context),
            'datum': LaunchConfiguration('datum').perform(context),
            'start_heading': LaunchConfiguration('start_heading').perform(context),
        }.items())


def foxglove_bridge_node(context):
    return Node(
        package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
        parameters=[{
            'use_sim_time': True,
            'port': int(number(context, 'foxglove_port', 1)),
            'capabilities': FOXGLOVE_READ_ONLY,
            'client_topic_whitelist': FOXGLOVE_NO_CLIENT_TOPICS,
        }])


def launch_setup(context):
    bag = read_bag(context)
    exclude = exclude_topics(context)
    missing = bag_replay.missing_topics(bag, exclude)
    if missing:
        raise RuntimeError(
            f'bag:="{bag.uri}" has no {", ".join(missing)} to play: the localisation needs '
            'odom -> base_footprint (/tf), the odometry (/odom) and GNSS fixes (/fix). Its '
            f'topics: {", ".join(sorted(bag.topics)) or "none"}.')
    topics = bag_replay.played_topics(bag, exclude)
    try:
        command = bag_replay.play_command(
            bag, topics, rate=number(context, 'rate', 0.0, inclusive=False),
            start_offset=number(context, 'start_offset', 0.0))
    except ValueError as error:
        raise RuntimeError(str(error)) from error
    delay = number(context, 'delay', 0.0)
    joint_states = bag_replay.JOINT_STATES_TOPIC in topics
    urdf = bag_replay.current_urdf(LaunchConfiguration('robot_profile').perform(context))

    messages = [f'Replaying {bag.uri}: {", ".join(topics)}.']
    skipped = bag_replay.skipped_topics(bag, exclude)
    if skipped:
        messages.append(f'Not played: {", ".join(skipped)} (the replay publishes '
                        'its own, or exclude_topics).')
    if bag_replay.IMU_TOPIC not in topics:
        why = 'excluded' if bag_replay.IMU_TOPIC in bag.topics else 'not in the bag'
        messages.append(f'{bag_replay.IMU_TOPIC} {why}: the EKF fuses odometry and GNSS only.')
    if not joint_states:
        messages.append(f'No {bag_replay.JOINT_STATES_TOPIC}: the URDF\'s moving frames '
                        '(steering, wheels) come from the bag\'s /tf.')

    player = ExecuteProcess(cmd=command, name='bag_player', output='screen')
    actions = [LogInfo(msg=message) for message in messages]
    actions += [
        robot_state_publisher_node(urdf),
        bag_tf_filter_node(urdf, joint_states),
        localization(context),
        TimerAction(period=delay, actions=[player]),
        RegisterEventHandler(OnProcessExit(target_action=player, on_exit=[LogInfo(
            msg='The bag has played. The localisation keeps running: Ctrl-C to stop.')])),
    ]
    if LaunchConfiguration('foxglove').perform(context) == 'true':
        actions.append(foxglove_bridge_node(context))
    return actions
