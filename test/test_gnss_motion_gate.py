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
    assert gate.odometry(1.0, 0.0) is True

    for _ in range(100):
        assert gate.odometry(1.0, 0.0) is False  # opened before, not again
    assert gate.odometry(0.0, 0.0) is False
    assert gate.is_open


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
