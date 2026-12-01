"""
Replay a bag with the localisation: localization.launch.py backend:=ekf on a recorded drive.

    ros2 launch pilsbot_navigation replay.launch.py bag:=<bag directory or .mcap file>

`ros2 bag play --clock` plays the bag with its own time as /clock; every
node runs with use_sim_time. robot_state_publisher publishes the current
URDF (hardware:=real, robot_profile), with its moving frames from the bag's
/joint_states, so legacy logs get the frames they lack (gps, imu_link).
localization.launch.py backend:=ekf runs on the bag's /odom, /fix and, if
the bag has it, /imu/data (without, the EKF fuses odometry and GNSS only).

Exactly one publisher of each: the player leaves out what the replay
publishes itself (the localisation's topics, /robot_description, /clock;
pilsbot_navigation/bag_replay.py), and plays the bag's /tf and /tf_static
to bag_tf_filter, which drops map -> odom and the URDF's frames from them
and passes the rest on (the controller's odom -> base_footprint, frames
the URDF does not have). exclude_topics leaves out more, e.g. /imu/data to
compare a Kohlfahrt log from the Humble robot with and without the IMU.

Covariances (covariances:=current): the player plays /odom and /fix to
bag_covariances, which publishes them with today's covariances: the
controller's (acker_diff_controller.yaml) and the GNSS receiver's current
epe in place of recorded_epe, which the launch names (the bag cannot show
it). covariances:=recorded plays them as recorded.

Commands to the robot (drive commands, the gamepad, lights) are never
played under their names: on the robot's ROS_DOMAIN_ID they would drive
it. commands:=true plays them under /replay/bag. The launch warns when the
replay runs on the default domain, which a running robot shares.

Legacy logs need the legacy-log converter (pilsbot_log_tools'
convert_legacy_bag) first: Humble's frames and messages. foxglove_bridge
(foxglove:=true, read-only) shows the replay; when the bag has played, the
localisation keeps running until Ctrl-C.
"""

import math
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, \
    IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sensor_msgs.msg import NavSatStatus

from pilsbot_navigation import bag_covariances, bag_replay

LAUNCH = Path(__file__).resolve().parent
# foxglove_bridge only shows data: no publishing, no service calls, no
# parameters (pilsbot_bringup's read-only default).
FOXGLOVE_READ_ONLY = ['connectionGraph', 'assets']
FOXGLOVE_NO_CLIENT_TOPICS = ['(?!)']
PORTS = (1, 65535)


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
            'covariances', default_value='current', choices=['current', 'recorded'],
            description='current: /odom and /fix with today\'s covariances (the controller\'s, '
                        'the GNSS receiver\'s epe); recorded: as in the bag.'),
        DeclareLaunchArgument(
            'recorded_epe', default_value='driver_default',
            choices=['driver_default', 'current'],
            description='The GNSS epe the bag was recorded with: driver_default '
                        '(nmea_navsat_driver\'s defaults: every bag before '
                        'pilsbot/pilsbot_gnss_receiver#2) or current.'),
        DeclareLaunchArgument(
            'commands', default_value='false', choices=['true', 'false'],
            description='true: play the commands to the robot (drive commands, gamepad, '
                        'lights) under /replay/bag, to look at. Never under their names.'),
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


def port(context, name):
    text = LaunchConfiguration(name).perform(context).strip()
    if not (text.isdigit() and PORTS[0] <= int(text) <= PORTS[1]):
        raise RuntimeError(f'Launch argument "{name}" must be a port, an integer '
                           f'{PORTS[0]}..{PORTS[1]}, not "{text}".')
    return int(text)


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


def bag_covariances_node(context):
    pose, twist = bag_covariances.controller_covariances()
    return Node(
        package='pilsbot_navigation', executable='bag_covariances.py', name='bag_covariances',
        output='screen',
        parameters=[{'pose_covariance_diagonal': pose, 'twist_covariance_diagonal': twist,
                     'recorded_epe': LaunchConfiguration('recorded_epe').perform(context),
                     'use_sim_time': True}],
        remappings=[('bag/odom', f'{bag_replay.BAG_PREFIX}/odom'),
                    ('bag/fix', f'{bag_replay.BAG_PREFIX}/fix'),
                    ('odom', '/odom'), ('fix', '/fix')])


def epe_text(epe):
    return (f'{epe[NavSatStatus.STATUS_FIX]:g} m, '
            f'SBAS {epe[NavSatStatus.STATUS_SBAS_FIX]:g} m')


def recorded_epe_message(recorded_epe):
    """
    Say which epe the bag's fixes are taken to have, and what the other choice is for.

    The bag cannot tell: an nmea_navsat_driver fix holds (HDOP * epe)^2,
    not the epe.
    """
    default = bag_covariances.DRIVER_DEFAULT_EPE
    current = bag_covariances.CURRENT_EPE
    if recorded_epe == 'current':
        return (f'Check recorded_epe: the bag\'s fixes are taken as recorded with today\'s epe '
                f'({epe_text(current)}; recorded_epe:=current), as on the robot after '
                'pilsbot/pilsbot_gnss_receiver#2. A bag from before needs '
                f'recorded_epe:=driver_default ({epe_text(default)}).')
    factors = {status: (current[status] / default[status]) ** 2 for status in default}
    return (f'Check recorded_epe: the bag\'s fixes are taken as recorded with '
            f'nmea_navsat_driver\'s default epe ({epe_text(default)}; '
            'recorded_epe:=driver_default), as every bag recorded before '
            'pilsbot/pilsbot_gnss_receiver#2 reached the robot. A bag recorded with today\'s '
            f'epe ({epe_text(current)}) needs recorded_epe:=current: this launch would scale '
            f'its fixes by x {factors[NavSatStatus.STATUS_FIX]:.3g} and its SBAS fixes by '
            f'x {factors[NavSatStatus.STATUS_SBAS_FIX]:.3g}, so the EKF would all but '
            'ignore GNSS while SBAS is on.')


def default_domain():
    """Whether the replay runs on the default ROS domain, which a running robot shares."""
    if os.environ.get('ROS_LOCALHOST_ONLY', '') == '1':
        return False
    return os.environ.get('ROS_DOMAIN_ID', '').strip() in ('', '0')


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
            'port': port(context, 'foxglove_port'),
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
    commands = LaunchConfiguration('commands').perform(context) == 'true'
    current_covariances = LaunchConfiguration('covariances').perform(context) == 'current'
    topics = bag_replay.played_topics(bag, exclude, commands=commands)
    remaps = bag_replay.player_remaps(topics, covariances=current_covariances,
                                      commands=commands)
    start_offset = number(context, 'start_offset', 0.0)
    try:
        command = bag_replay.play_command(
            bag, topics, rate=number(context, 'rate', 0.0, inclusive=False),
            start_offset=start_offset, remaps=remaps)
    except ValueError as error:
        raise RuntimeError(str(error)) from error
    delay = number(context, 'delay', 0.0)
    joint_states = bag_replay.JOINT_STATES_TOPIC in topics
    urdf = bag_replay.current_urdf(LaunchConfiguration('robot_profile').perform(context))

    messages = [f'Replaying {bag.uri}: {", ".join(topics)}.']
    skipped = bag_replay.skipped_topics(bag, exclude, commands=commands)
    if skipped:
        messages.append(f'Not played: {", ".join(skipped)} (the replay publishes '
                        'its own, commands to the robot, or exclude_topics).')
    command_topics = bag_replay.command_topics(bag)
    if command_topics and commands:
        messages.append(f'The commands {", ".join(command_topics)} are played under '
                        f'{bag_replay.BAG_PREFIX} (commands:=true).')
    elif command_topics:
        messages.append(f'The commands {", ".join(command_topics)} are not played: they '
                        'would drive a robot on this ROS_DOMAIN_ID (commands:=true plays '
                        f'them under {bag_replay.BAG_PREFIX}).')
    if current_covariances:
        recorded_epe = LaunchConfiguration('recorded_epe').perform(context)
        messages.append('/odom and /fix with today\'s covariances (bag_covariances; '
                        f'recorded_epe:={recorded_epe}).')
        messages.append(recorded_epe_message(recorded_epe))
    else:
        messages.append('/odom and /fix with their recorded covariances '
                        '(covariances:=recorded).')
    if bag_replay.IMU_TOPIC not in topics:
        why = 'excluded' if bag_replay.IMU_TOPIC in bag.topics else 'not in the bag'
        messages.append(f'{bag_replay.IMU_TOPIC} {why}: the EKF fuses odometry and GNSS only.')
    if not joint_states:
        messages.append(f'No {bag_replay.JOINT_STATES_TOPIC}: the URDF\'s moving frames '
                        '(steering, wheels) come from the bag\'s /tf.')
    if start_offset > 0 and '/tf_static' in topics:
        messages.append(f'start_offset {start_offset:g} s: the player skips the bag\'s '
                        '/tf_static before it, so static frames the current URDF lacks '
                        'may be missing (start_offset:=0 keeps them).')
    if default_domain():
        messages.append('ROS_DOMAIN_ID is the default (0): a robot on this network gets the '
                        'replay\'s /odom, /fix, /tf and the rest. Set ROS_DOMAIN_ID to '
                        'another number, or ROS_LOCALHOST_ONLY=1, before the launch.')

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
    if current_covariances:
        actions.append(bag_covariances_node(context))
    if LaunchConfiguration('foxglove').perform(context) == 'true':
        actions.append(foxglove_bridge_node(context))
    return actions
