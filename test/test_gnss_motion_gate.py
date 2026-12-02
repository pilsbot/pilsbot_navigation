# The motion gate of rtabmap's GNSS input (gnss_motion_gate.py): when it
# opens. No ROS graph; test_localization_nodes.py runs the node.
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.gnss_motion_gate import DEFAULT_THRESHOLD, MotionGate  # noqa: E402
from pilsbot_navigation.track_heading import TrackHeading  # noqa: E402, I100


def test_closed_without_odometry():
    gate = MotionGate()

    assert not gate.is_open
    assert gate.start is None


def test_the_first_odometry_is_the_start_pose():
    gate = MotionGate()

    assert gate.odometry(20.0, -3.0) is False
    assert gate.start == (20.0, -3.0)
    assert not gate.is_open


def test_closed_while_within_the_threshold_of_the_start_pose():
    gate = MotionGate(threshold=0.5)
    gate.odometry(20.0, -3.0)

    for x, y in [(20.0, -3.0), (20.3, -3.0), (20.0, -2.6), (19.7, -3.3), (20.5, -3.0)]:
        assert gate.odometry(x, y) is False, (x, y)
    assert not gate.is_open


def test_opens_once_the_odometry_is_more_than_the_threshold_from_the_start_pose():
    gate = MotionGate(threshold=0.5)
    gate.odometry(20.0, -3.0)
    gate.odometry(20.3, -3.0)

    # Sideways counts as well: 0.36 m in x and y each, 0.51 m in all.
    assert gate.odometry(20.36, -2.64) is True
    assert gate.is_open
    assert gate.moved == pytest.approx(0.509, abs=1e-3)


def test_stays_open_through_later_standstills_and_a_return_to_the_start():
    # rtabmap drops nodes while the robot stands; the nodes after a stop
    # carry fresh fixes.
    gate = MotionGate(threshold=0.5)
    gate.odometry(0.0, 0.0)
    gate.odometry(0.4, 0.0)
    assert gate.odometry(0.8, 0.0) is True

    for _ in range(100):
        assert gate.odometry(0.8, 0.0) is False  # opened before, not again
    assert gate.odometry(0.4, 0.0) is False
    assert gate.odometry(0.0, 0.0) is False
    assert gate.is_open


def test_a_jump_while_standing_moves_the_start_pose():
    # The controller resets its odometry to 0 (acker_diff_controller's
    # reset() on deactivate/activate) while the robot stands 20 m from where
    # the odometry started: one step longer than the threshold is a reset,
    # not motion.
    gate = MotionGate(threshold=0.5)
    gate.odometry(20.0, -3.0)
    gate.odometry(20.0, -3.0)

    assert gate.odometry(0.0, 0.0) is False
    assert not gate.is_open
    assert gate.start == (0.0, 0.0)
    assert gate.jumps == 1
    assert gate.odometry(0.0, 0.0) is False

    # Driving from the new start pose opens it as usual.
    gate.odometry(0.3, 0.0)
    assert gate.odometry(0.6, 0.0) is True


def test_a_looping_bag_does_not_open_the_gate():
    gate = MotionGate(threshold=0.5)
    gate.odometry(5.0, 0.0)
    gate.odometry(5.2, 0.0)  # 0.2 m: standing for the gate

    assert gate.odometry(40.0, 2.0) is False  # the bag starts over elsewhere
    assert gate.start == (40.0, 2.0)
    assert gate.odometry(40.2, 2.0) is False
    assert not gate.is_open


def test_a_step_of_up_to_the_threshold_counts_as_motion():
    gate = MotionGate(threshold=0.5)
    gate.odometry(0.0, 0.0)
    gate.odometry(0.1, 0.0)

    assert gate.odometry(0.6, 0.0) is True
    assert gate.jumps == 0


def test_a_jump_after_the_gate_opened_keeps_it_open():
    gate = MotionGate(threshold=0.5)
    gate.odometry(0.0, 0.0)
    gate.odometry(0.4, 0.0)
    assert gate.odometry(0.8, 0.0) is True

    assert gate.odometry(-30.0, 4.0) is False
    assert gate.jumps == 1
    assert gate.is_open


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_non_finite_odometry_is_ignored(bad):
    gate = MotionGate(threshold=0.5)

    assert gate.odometry(bad, 0.0) is False
    assert gate.odometry(0.0, bad) is False
    assert gate.start is None  # not a start pose either

    gate.odometry(1.0, 2.0)
    assert gate.odometry(bad, 2.0) is False
    assert gate.odometry(1.0, bad) is False
    assert not gate.is_open
    assert gate.start == (1.0, 2.0)
    assert gate.moved == 0.0
    assert gate.ignored == 4

    # The next finite position is one step from the last finite one.
    assert gate.odometry(1.6, 2.0) is False  # 0.6 m in one step: a jump
    assert gate.odometry(1.7, 2.0) is False
    assert gate.odometry(2.15, 2.0) is True


def test_the_threshold_is_a_parameter():
    gate = MotionGate(threshold=2.0)
    gate.odometry(0.0, 0.0)

    assert gate.odometry(1.9, 0.0) is False
    assert gate.odometry(2.1, 0.0) is True


@pytest.mark.parametrize('threshold', [0.0, -0.5, float('nan'), float('inf')])
def test_the_threshold_must_be_a_positive_distance(threshold):
    with pytest.raises(ValueError, match='threshold'):
        MotionGate(threshold=threshold)


def test_the_default_threshold_is_the_heading_initialisers_pair_spacing():
    # The heading initialiser keeps one fix pair per 0.5 m of the antenna's
    # odometry, so standing leaves one pair (PR #11). The gate counts a
    # robot as moving at the same distance.
    assert DEFAULT_THRESHOLD == TrackHeading().spacing == 0.5
    assert MotionGate().threshold == DEFAULT_THRESHOLD
