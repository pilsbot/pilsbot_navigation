"""
Record the replay test's bag (test/data/replay_citysim_block) from the sim.

    ros2 launch test/replay_fixture/record_fixture.launch.py output:=<new bag dir>

Headless: pilsbot_simulation's sim.launch.py in citysim_block without
cameras and with a fixed GNSS/IMU error seed, localization.launch.py
backend:=ekf as on a drive where the localisation ran, drive_route.py
driving its route, and `ros2 bag record` of every topic of pilsbot_bringup's
recording.yaml (all groups, as `log_kohl.launch.py groups:=all` records on
the robot) plus the ground truth. The bag's message times are sim time
(--use-sim-time), as a robot bag's are the robot's clock, and there is no
/clock in it, as on the robot. The launch ends when the route driver
exits, and logs its exit code ("the route driver exited with 0": the route
is driven).

Needs Gazebo Fortress, pilsbot_simulation, citysim, pilsbot_bringup and
robot_localization; takes about two minutes. test_record_and_replay.py
(label gazebo) records with it and runs the replay test on the new bag;
regenerate the committed bag when its topics or the sim change.
"""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, \
    IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from sim_test_support import ground_truth_bridge, launch_file, \
    partition_actions  # noqa: E402, I100

WORLD = 'citysim_block'
SENSOR_SEED = 0
# Heading west on the main road's northern lane (drive_route.py's route).
SPAWN = {'x': '20.0', 'y': '1.8', 'yaw': '3.141592653589793'}
GROUND_TRUTH = '/ground_truth/pilsbot'


def recorded_topics():
    """Every topic of pilsbot_bringup's recording.yaml, then the ground truth."""
    path = Path(get_package_share_directory('pilsbot_bringup')) / 'config' / 'recording.yaml'
    topics = []
    for group in yaml.safe_load(path.read_text())['groups'].values():
        topics += [topic for topic in group if topic not in topics]
    return topics + [GROUND_TRUTH]


def launch_setup(context):
    output = LaunchConfiguration('output').perform(context)
    if not output:
        raise RuntimeError('record_fixture.launch.py needs output:=<new bag directory>')
    recorder = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '--storage', 'mcap',
             '--storage-preset-profile', 'zstd_small', '--output', output,
             *recorded_topics()],
        output='screen')
    driver = ExecuteProcess(cmd=[sys.executable, str(HERE / 'drive_route.py')],
                            output='screen')
    return [
        recorder,
        driver,
        RegisterEventHandler(OnProcessExit(
            target_action=driver,
            on_exit=lambda event, context: [
                LogInfo(msg=f'the route driver exited with {event.returncode}'),
                EmitEvent(event=Shutdown(reason=f'route driver exited with '
                                                f'{event.returncode}'))])),
    ]


def generate_launch_description():
    return LaunchDescription(partition_actions() + [
        DeclareLaunchArgument('output', default_value='',
                              description='The new bag directory (must not exist).'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file('pilsbot_simulation', 'sim.launch.py'))),
            launch_arguments={'gui': 'false', 'foxglove': 'false', 'cameras': 'false',
                              'world': WORLD, 'sensor_seed': str(SENSOR_SEED),
                              **SPAWN}.items()),
        ground_truth_bridge(WORLD),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_file('pilsbot_navigation', 'localization.launch.py'))),
            launch_arguments={'backend': 'ekf', 'use_sim_time': 'true'}.items()),
        OpaqueFunction(function=launch_setup),
    ])
