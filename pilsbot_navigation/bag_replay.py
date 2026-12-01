"""
The bag replay's decisions (replay.launch.py, bag_tf_filter, bag_covariances).

A bag replayed with its own localisation must have exactly one publisher
of everything the replay publishes itself:

- The localisation (localization.launch.py backend:=ekf) publishes
  LOCALIZATION_TOPICS and map -> odom. A bag recorded while it ran (on the
  robot: log_kohl.launch.py groups:=all, the `localization` group) holds
  the recorded ones: those topics are not played, and bag_tf_filter drops
  the bag's transforms into odom and into or out of map.
- robot_state_publisher publishes the current URDF: /robot_description,
  its fixed frames on /tf_static and, from the bag's /joint_states, its
  moving frames on /tf. So legacy logs get the frames they lack (gps,
  imu_link), and an older URDF's frames in the bag do not conflict:
  /robot_description is not played, and bag_tf_filter drops the bag's
  transforms into the URDF's frames (only the fixed ones when the bag has
  no /joint_states).
- The player publishes /clock from the bag's time (--clock).
- bag_covariances publishes /odom and /fix with today's covariances (the
  bag's are those of the day it was recorded); covariances:=recorded plays
  them as recorded instead.

Commands to the robot (is_command: recording.yaml's `commands` group, the
gamepad, drive commands, lights) are never played under their names: the
desktop and the robot share the default ROS_DOMAIN_ID on the same LAN, and
a played command would drive the robot or switch its lights. commands:=true
plays them under BAG_PREFIX, to look at.

Everything else in the bag is played: /imu/data (if the bag has it; the
EKF runs without), /joint_states, the rest of /tf (the controller's odom ->
base_footprint) and of /tf_static, and whatever else the bag has.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ElementTree

# What localization.launch.py publishes, under either backend: the EKF's
# output, navsat_transform's filtered fix and GNSS odometry (before and
# after gnss_odometry_guard), the heading initialiser's reset,
# first_fix_datum's datum, and backend:=rtabmap's robot in map
# (pilsbot/pilsbot_navigation#9).
LOCALIZATION_TOPICS = (
    '/odometry/global',
    '/gps/filtered',
    '/odometry/gps',
    '/navsat_transform/odometry/gps',
    '/set_pose',
    '/datum',
    '/odometry/filtered',
)
# Published by the replay itself (robot_state_publisher, the player's
# --clock), or meaningless in a replay.
REPLACED_TOPICS = ('/robot_description', '/clock', '/parameter_events')
# Without these the localisation has nothing to work with: odom ->
# base_footprint (/tf), the motion (/odom) and map (/fix).
REQUIRED_TOPICS = ('/tf', '/odom', '/fix')
IMU_TOPIC = '/imu/data'
JOINT_STATES_TOPIC = '/joint_states'

# recording.yaml's `commands` group (pilsbot_bringup): the gamepad, the
# drive commands and the lighting. is_command also takes other names a bag
# recorded with -a may hold.
COMMAND_TOPICS = (
    '/joy',
    '/pilsbot_velocity_controller/cmd_vel',
    '/pilsbot_velocity_controller/cmd_vel_out',
    '/cmd/headlight',
    '/cmd/turn_left',
    '/cmd/turn_right',
    '/cmd/flash',
    '/lighting/indicator/left',
    '/lighting/indicator/right',
    '/lighting/brake',
    '/lighting/headlight',
    '/lighting/party',
)
# The head MCU's light commands and the lighting's outputs.
COMMAND_NAMESPACES = ('cmd', 'lighting')

# Topics the player plays under this prefix: the bag's /tf and /tf_static
# (bag_tf_filter passes on what the replay does not publish itself), /odom
# and /fix (bag_covariances publishes them with today's covariances), and
# with commands:=true the commands.
BAG_PREFIX = '/replay/bag'
BAG_TF = f'{BAG_PREFIX}/tf'
BAG_TF_STATIC = f'{BAG_PREFIX}/tf_static'
COVARIANCE_TOPICS = ('/odom', '/fix')
# /clock from the player [Hz]: the EKF runs at 30 Hz of bag time.
CLOCK_RATE = 100

MAP_FRAME = 'map'
ODOM_FRAME = 'odom'

STORAGE_BY_SUFFIX = {'.mcap': 'mcap', '.db3': 'sqlite3'}


@dataclass(frozen=True)
class Bag:
    """A bag to replay: what to pass to ros2 bag play, and its topics (name -> type)."""

    uri: str
    storage_id: str  # '' for a bag directory: the player finds it in metadata.yaml
    topics: dict


def read_bag(path):
    """
    Read a bag's topics: a bag directory, or a single .mcap or .db3 file.

    Raises FileNotFoundError when there is nothing at path, ValueError when
    it is not a bag.
    """
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f'no bag at {path}')
    if path.is_dir():
        if not (path / 'metadata.yaml').is_file():
            raise ValueError(f'{path} is not a bag: no metadata.yaml in it (pass the bag '
                             'directory, or a single .mcap or .db3 file)')
        storage_id = ''
    else:
        storage_id = STORAGE_BY_SUFFIX.get(path.suffix)
        if storage_id is None:
            raise ValueError(f'{path} is not a bag: a bag file ends with '
                             f'{" or ".join(STORAGE_BY_SUFFIX)}')
    import rosbag2_py  # only here: the rest of this module needs no ROS
    try:
        metadata = rosbag2_py.Info().read_metadata(str(path), storage_id)
    except RuntimeError as error:
        raise ValueError(f'{path} is not a bag rosbag2 can read: {error}') from error
    topics = {entry.topic_metadata.name: entry.topic_metadata.type
              for entry in metadata.topics_with_message_count}
    return Bag(uri=str(path), storage_id=storage_id, topics=topics)


def parse_topics(text):
    """Return the topics of a comma-separated list of absolute topic names."""
    topics = [part.strip() for part in text.split(',') if part.strip()]
    bad = [topic for topic in topics if not topic.startswith('/') or ' ' in topic]
    if bad:
        raise ValueError(f'takes absolute topic names separated by commas (e.g. '
                         f'/imu/data,/rosout), not {", ".join(bad)}')
    return topics


def is_command(topic):
    """
    Whether a topic commands the robot: drives it, or switches its lights.

    recording.yaml's commands group, and by name: the gamepad (joy and
    below, e.g. its rumble), any cmd_vel*, and everything below /cmd and
    /lighting.
    """
    if topic in COMMAND_TOPICS:
        return True
    segments = topic.strip('/').split('/')
    return segments[0] == 'joy' or segments[0] in COMMAND_NAMESPACES or \
        any(segment.startswith('cmd_vel') for segment in segments)


def not_played():
    return set(LOCALIZATION_TOPICS) | set(REPLACED_TOPICS)


def played_topics(bag, exclude=(), commands=False):
    """Return the bag's topics the player plays, sorted (commands only with commands)."""
    left_out = not_played() | set(exclude)
    return sorted(topic for topic in bag.topics
                  if topic not in left_out and (commands or not is_command(topic)))


def skipped_topics(bag, exclude=(), commands=False):
    """Return the bag's topics the player leaves out, sorted."""
    return sorted(set(bag.topics) - set(played_topics(bag, exclude, commands)))


def command_topics(bag):
    """Return the bag's commands to the robot, sorted."""
    return sorted(topic for topic in bag.topics if is_command(topic))


def player_remaps(topics, covariances=True, commands=False):
    """
    Return the player's remaps {topic: played as}.

    The bag's /tf and /tf_static go to bag_tf_filter; with covariances,
    /odom and /fix to bag_covariances; with commands, the commands among
    topics under BAG_PREFIX.
    """
    remaps = {'/tf': BAG_TF, '/tf_static': BAG_TF_STATIC}
    if covariances:
        remaps.update({topic: f'{BAG_PREFIX}{topic}' for topic in COVARIANCE_TOPICS})
    if commands:
        remaps.update({topic: f'{BAG_PREFIX}{topic}' for topic in topics if is_command(topic)})
    return remaps


def missing_topics(bag, exclude=()):
    """Return the REQUIRED_TOPICS the playback would not have."""
    played = set(played_topics(bag, exclude))
    return [topic for topic in REQUIRED_TOPICS if topic not in played]


def play_command(bag, topics, rate, start_offset, remaps, clock_rate=CLOCK_RATE):
    """Return the `ros2 bag play` command: topics only, /clock from the bag, remapped."""
    if not (math.isfinite(rate) and rate > 0):
        raise ValueError(f'rate must be a positive number, not {rate}')
    if not (math.isfinite(start_offset) and start_offset >= 0):
        raise ValueError(f'start_offset must be seconds >= 0, not {start_offset}')
    command = ['ros2', 'bag', 'play', bag.uri]
    if bag.storage_id:
        command += ['--storage', bag.storage_id]
    command += ['--clock', str(clock_rate), '--rate', str(rate),
                '--start-offset', str(float(start_offset)),
                '--disable-keyboard-controls']
    if remaps:
        command += ['--remap', *(f'{source}:={target}' for source, target in remaps.items())]
    command += ['--topics', *topics]
    return command


@dataclass(frozen=True)
class RobotFrames:
    """A URDF's frames: its root link and the child links of its fixed and other joints."""

    root: str
    fixed: frozenset
    moving: frozenset


def robot_frames(urdf):
    """Return the frames of a URDF (XML text)."""
    robot = ElementTree.fromstring(urdf)
    links = {link.get('name') for link in robot.findall('link')}
    fixed, moving = set(), set()
    for joint in robot.findall('joint'):
        child = joint.find('child').get('link')
        (fixed if joint.get('type') == 'fixed' else moving).add(child)
    roots = links - fixed - moving
    if len(roots) != 1:
        raise ValueError(f'a URDF needs one root link, this one has {sorted(roots)}')
    return RobotFrames(root=roots.pop(), fixed=frozenset(fixed), moving=frozenset(moving))


def current_urdf(robot_profile):
    """Return the robot's current URDF (hardware:=real), as robot_state_publisher gets it."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    from pilsbot_description import profile
    path = Path(get_package_share_directory('pilsbot_description')) / 'urdf' / \
        'pilsbot.urdf.xacro'
    # The robot's URDF: the frames are the same with hardware:=gazebo.
    return xacro.process_file(str(path), mappings={
        'robot_profile': str(profile.load(robot_profile).path),
        'hardware': 'real',
    }).toxml()


class TransformFilter:
    """
    Which of a bag's transforms the replay publishes itself.

    joint_states: whether robot_state_publisher gets the bag's
    /joint_states, and so publishes the URDF's moving frames.
    """

    def __init__(self, urdf, joint_states, map_frame=MAP_FRAME, odom_frame=ODOM_FRAME):
        self.frames = robot_frames(urdf)
        self.urdf_children = set(self.frames.fixed) | \
            (set(self.frames.moving) if joint_states else set())
        self.links = {self.frames.root} | set(self.frames.fixed) | set(self.frames.moving)
        self.map_frame = map_frame
        self.odom_frame = odom_frame

    def drops(self, parent, child):
        """
        Return why the bag's parent -> child is dropped, or None to keep it.

        'localization': the replay's localisation owns map and odom's
        parent. 'urdf': robot_state_publisher publishes child.
        """
        parent, child = parent.lstrip('/'), child.lstrip('/')
        if child == self.odom_frame or self.map_frame in (parent, child):
            return 'localization'
        if child in self.urdf_children:
            return 'urdf'
        return None

    def foreign_parent(self, parent, child):
        """Whether the bag hangs one of the URDF's frames below a frame the URDF does not have."""
        parent, child = parent.lstrip('/'), child.lstrip('/')
        return child in self.links and child != self.frames.root and parent not in self.links
