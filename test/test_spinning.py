# How the package's nodes spin and stop (pilsbot_navigation/spinning.py):
# a stop by SIGINT or ros2 launch ends them with exit code 0, also when
# rclpy's take_message fails in the middle of the shutdown, while a failure
# during normal operation still ends them with an error.
#
# The race itself (SIGINT while a message is taken) cannot be produced on
# demand: rclpy.spin is replaced by one that fails the way it does. The
# localisation launch test checks the nodes' exit codes in the real runs.
import importlib
import os
from pathlib import Path
import sys
import threading
import time

import pytest
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation import spinning  # noqa: E402, I100

# What rclpy 3.3 (Humble) raised from take_message in rtabmap_map_offset
# after SIGINT in a localisation test run (pilsbot/pilsbot_navigation#13).
TAKE_MESSAGE_ERROR = 'Unable to convert call argument to Python object'

NODE_MODULES = ['first_fix_datum', 'gnss_odometry_guard', 'heading_initialiser',
                'rtabmap_map_offset']


@pytest.fixture
def node():
    context = rclpy.Context()
    rclpy.init(context=context)
    node = Node('spinning_test', context=context)
    yield node
    rclpy.try_shutdown(context=context)


def spin_raising(error, shut_down_first):
    def spin(node, *args, **kwargs):
        if shut_down_first:
            rclpy.shutdown(context=node.context)
        raise error
    return spin


@pytest.mark.parametrize('error', [KeyboardInterrupt(), ExternalShutdownException(),
                                   RuntimeError(TAKE_MESSAGE_ERROR)])
def test_a_stop_during_the_shutdown_ends_quietly(monkeypatch, node, error):
    monkeypatch.setattr(spinning.rclpy, 'spin', spin_raising(error, shut_down_first=True))

    spinning.spin_until_shutdown(node)

    assert not node.context.ok()


def test_ctrl_c_before_the_shutdown_ends_quietly(monkeypatch, node):
    monkeypatch.setattr(spinning.rclpy, 'spin',
                        spin_raising(KeyboardInterrupt(), shut_down_first=False))

    spinning.spin_until_shutdown(node)

    assert not node.context.ok()


def test_take_message_failing_before_the_shutdown_completes_ends_quietly(monkeypatch, node):
    # As in the localisation test (heading_initialiser, exit code 1 before
    # this): rclpy's signal handler shuts the contexts down from another
    # thread, and take_message can fail while the context is still up.
    def spin(node, *args, **kwargs):
        threading.Timer(0.2, rclpy.try_shutdown, kwargs={'context': node.context}).start()
        raise RuntimeError(TAKE_MESSAGE_ERROR)

    monkeypatch.setattr(spinning.rclpy, 'spin', spin)

    spinning.spin_until_shutdown(node)

    assert not node.context.ok()


def test_a_runtime_error_while_running_is_raised(monkeypatch, node):
    # No shutdown follows within the grace period: a real failure.
    monkeypatch.setattr(spinning, 'SHUTDOWN_GRACE', 0.3)
    monkeypatch.setattr(spinning.rclpy, 'spin',
                        spin_raising(RuntimeError(TAKE_MESSAGE_ERROR), shut_down_first=False))
    start = time.monotonic()

    with pytest.raises(RuntimeError, match=TAKE_MESSAGE_ERROR):
        spinning.spin_until_shutdown(node)
    assert time.monotonic() - start >= 0.3
    # Cleaned up all the same.
    assert not node.context.ok()


def test_the_node_is_destroyed(monkeypatch, node):
    destroyed = []
    monkeypatch.setattr(node, 'destroy_node', lambda: destroyed.append(True))
    monkeypatch.setattr(spinning.rclpy, 'spin',
                        spin_raising(ExternalShutdownException(), shut_down_first=True))

    spinning.spin_until_shutdown(node)

    assert destroyed == [True]


@pytest.mark.parametrize('name', NODE_MODULES)
def test_every_node_spins_with_it(monkeypatch, name):
    module = importlib.import_module(f'pilsbot_navigation.{name}')
    spun = []

    def spin_until_shutdown(node):
        spun.append(node)
        node.destroy_node()
        rclpy.try_shutdown()

    monkeypatch.setattr(module, 'spin_until_shutdown', spin_until_shutdown, raising=False)
    # In a namespace of its own, so a robot or sim on the same ROS_DOMAIN_ID
    # does not see the node.
    init = rclpy.init
    namespace = f'/spinning_test_{os.getpid()}_{time.monotonic_ns()}'
    monkeypatch.setattr(rclpy, 'init', lambda args=None, **kwargs: init(
        args=['spinning_test', '--ros-args', '-r', f'__ns:={namespace}'], **kwargs))

    module.main()

    assert len(spun) == 1
    assert isinstance(spun[0], Node)
