# Record and replay (label gazebo): records a drive in the sim with
# test/replay_fixture/record_fixture.launch.py, as the committed test bag
# was recorded, then runs the replay test (test_replay.launch.py, all its
# scenarios) on the new bag. So the recorder, the route and the replay are
# checked against today's sim, URDF, GNSS/IMU relay and controller, not
# only against the bag in test/data from the day it was recorded.
#
# Needs Gazebo Fortress, pilsbot_simulation, citysim, pilsbot_bringup and
# robot_localization; about two minutes to record and six to replay.
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import pytest
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sim_test_support import gazebo_unavailable  # noqa: E402, I100

RECORDER = HERE / 'replay_fixture' / 'record_fixture.launch.py'
REPLAY_TEST = HERE / 'test_replay.launch.py'
RECORD_TIMEOUT = 600.0  # s, wall clock; the route takes about 90 s of sim time
REPLAY_TIMEOUT = 1200.0  # s, three scenarios of about two minutes each
# The route is about 50 m of odometry (drive_route.py).
ROUTE_LENGTH = 45.0
# What the replay needs from the recording, and what the replay test checks.
RECORDED_TOPICS = ['/odom', '/fix', '/imu/data', '/tf', '/tf_static', '/joint_states',
                   '/robot_description', '/gps/filtered', '/odometry/global',
                   '/pilsbot_velocity_controller/cmd_vel', '/ground_truth/pilsbot']


def unavailable():
    why = gazebo_unavailable()
    if why:
        return why
    for package in ['citysim', 'pilsbot_bringup', 'robot_localization',
                    'robot_state_publisher', 'pilsbot_description']:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            return f'{package} is not installed'
    if shutil.which('launch_test') is None:
        return 'launch_test is not on PATH'
    return None


pytestmark = pytest.mark.skipif(unavailable() is not None, reason=str(unavailable()))


def session_processes(session):
    """Pids of the processes in a session (the recorder's launch and all it started)."""
    found = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / 'stat').read_text()
        except OSError:
            continue
        # pid (comm) state ppid pgrp session ...; comm may hold spaces.
        fields = stat[stat.rindex(')') + 2:].split()
        if int(fields[3]) == session:
            found.append(int(entry.name))
    return found


def stop_session(session):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        pids = session_processes(session)
        if not pids:
            return
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + 15.0
        while session_processes(session) and time.monotonic() < deadline:
            time.sleep(0.2)


def run(command, timeout, **kwargs):
    """Run command in its own session; return (exit code, output, pids left behind)."""
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, start_new_session=True, **kwargs)
    try:
        output, _ = process.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        stop_session(process.pid)
        output, _ = process.communicate(timeout=60)
        output += f'\n(timed out after {timeout:.0f} s)'
    # A few seconds' grace for anything a launched process forked.
    deadline = time.monotonic() + 5.0
    while session_processes(process.pid) and time.monotonic() < deadline:
        time.sleep(0.2)
    leftovers = session_processes(process.pid)
    stop_session(process.pid)
    return process.returncode, output, leftovers


@pytest.fixture(scope='module')
def recording(tmp_path_factory):
    bag = tmp_path_factory.mktemp('record_and_replay') / 'bag'
    code, output, leftovers = run(['ros2', 'launch', str(RECORDER), f'output:={bag}'],
                                  RECORD_TIMEOUT)
    return bag, code, output, leftovers


def tail(output, lines=80):
    return '\n'.join(output.splitlines()[-lines:])


def test_the_route_is_driven_and_recorded(recording):
    bag, code, output, _ = recording

    assert 'the route driver exited with 0' in output, tail(output)
    assert (bag / 'metadata.yaml').is_file(), tail(output)


def test_the_recording_has_what_the_replay_needs(recording):
    bag, _, output, _ = recording
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {topic.name for topic in reader.get_all_topics_and_types()}
    counts = dict.fromkeys(RECORDED_TOPICS, 0)
    driven, last = 0.0, None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic in counts:
            counts[topic] += 1
        if topic == '/odom':
            position = deserialize_message(data, Odometry).pose.pose.position
            if last is not None:
                driven += ((position.x - last[0]) ** 2 + (position.y - last[1]) ** 2) ** 0.5
            last = (position.x, position.y)

    assert '/clock' not in topics  # as on the robot
    assert {topic for topic, count in counts.items() if count == 0} == set(), counts
    assert driven >= ROUTE_LENGTH


def test_the_recorder_stops_everything_it_started(recording):
    _, _, output, leftovers = recording

    assert leftovers == [], tail(output)


def test_the_new_recording_replays_within_the_tolerances(recording, record_property):
    bag, _, output, _ = recording
    if not (bag / 'metadata.yaml').is_file():
        pytest.fail(f'nothing recorded:\n{tail(output)}')

    code, replay_output, leftovers = run(
        ['launch_test', str(REPLAY_TEST)], REPLAY_TIMEOUT,
        env={**os.environ, 'PILSBOT_REPLAY_BAG': str(bag)})

    # The scenarios' results, as the replay test logs them, into this test's
    # JUnit XML (test_results/pilsbot_navigation/test_record_and_replay.xunit.xml).
    results = [line[line.index(']: ') + 3:] for line in replay_output.splitlines()
               if ('worst position' in line or 'replayed against live' in line)
               and ']: ' in line]
    record_property('replay_results', '\n'.join(results))
    assert code == 0, tail(replay_output, 200)
    assert leftovers == []
