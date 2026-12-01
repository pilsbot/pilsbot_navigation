# rtabmap's recent track against the GNSS fixes
# (pilsbot_navigation.track_agreement), which rtabmap_map_offset reports on
# once it has placed rtabmap_map in map. No ROS.
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.track_agreement import TrackAgreement  # noqa: E402, I100
from wgs84 import enu_to_lat_lon  # noqa: E402

# rtabmap's GNSS origin (node 1's fix), somewhere in Bremen.
ORIGIN = (53.07548, 8.80689)
ALTITUDE = 6.75
IDENTITY = (0.0, 0.0, 0.0)


def fix_at(east, north):
    """Return the fix (latitude, longitude, altitude) at (east, north) of rtabmap_map."""
    return (*enu_to_lat_lon(ORIGIN, east, north), ALTITUDE)


def drive(track, metres, heading=math.pi / 2, start=(0.0, 0.0), odom_heading=None,
          step=1.0, fix_error=lambda i: (0.0, 0.0)):
    """
    Add a fix per `step` metres along heading from start (in rtabmap_map).

    Odometry drives the same metres along odom_heading (default: heading) from
    odom's origin, so that with odom_heading == heading rtabmap_map -> odom is
    the translation start.
    """
    odom_heading = heading if odom_heading is None else odom_heading
    for i in range(int(round(metres / step)) + 1):
        d = i * step
        east, north = start[0] + d * math.cos(heading), start[1] + d * math.sin(heading)
        error = fix_error(i)
        track.add(fix_at(east + error[0], north + error[1]),
                  (d * math.cos(odom_heading), d * math.sin(odom_heading)))


def test_nothing_before_the_track_spans_min_track():
    track = TrackAgreement()
    drive(track, 4.0)

    assert track.agreement(ORIGIN, IDENTITY, min_track=5.0) is None
    drive(track, 6.0)  # the same route again, 6 m now
    assert track.agreement(ORIGIN, IDENTITY, min_track=5.0) is not None


def test_a_track_on_the_fixes_agrees():
    track = TrackAgreement()
    drive(track, 8.0)

    agreement = track.agreement(ORIGIN, IDENTITY, min_track=5.0)

    assert agreement.heading == pytest.approx(0.0, abs=1e-6)
    assert agreement.distance == pytest.approx(0.0, abs=1e-3)
    assert agreement.span == pytest.approx(8.0, abs=1e-6)
    assert agreement.pairs == 9


@pytest.mark.parametrize('degrees', [105.0, -30.0, 180.0])
def test_a_turned_track_is_reported_by_how_far_it_is_turned(degrees):
    # rtabmap's correction leaves its track turned against the fixes: the
    # robot drives north, rtabmap puts it heading north + degrees.
    track = TrackAgreement()
    turn = math.radians(degrees)
    drive(track, 8.0, odom_heading=math.pi / 2 + turn)

    agreement = track.agreement(ORIGIN, IDENTITY, min_track=5.0)

    # The rotation that turns rtabmap's track onto the fixes' track.
    difference = agreement.heading + turn
    assert math.atan2(math.sin(difference), math.cos(difference)) == pytest.approx(0.0, abs=1e-5)
    assert -math.pi <= agreement.heading <= math.pi


def test_the_latest_correction_counts_not_the_one_at_the_fix():
    # rtabmap's map -> odom correction is applied to the odometry of every
    # pair: once rtabmap has turned odom onto the fixes, the same pairs agree.
    track = TrackAgreement()
    drive(track, 8.0, heading=math.pi / 2, odom_heading=0.0, start=(3.0, -2.0))

    turned = track.agreement(ORIGIN, (3.0, -2.0, 0.0), min_track=5.0)
    corrected = track.agreement(ORIGIN, (3.0, -2.0, math.pi / 2), min_track=5.0)

    assert math.degrees(turned.heading) == pytest.approx(90.0, abs=1e-3)
    assert corrected.heading == pytest.approx(0.0, abs=1e-6)
    assert corrected.distance == pytest.approx(0.0, abs=1e-3)


def test_the_distance_is_the_mean_between_rtabmap_and_the_fixes():
    track = TrackAgreement()
    drive(track, 8.0)

    shifted = track.agreement(ORIGIN, (6.0, 8.0, 0.0), min_track=5.0)

    assert shifted.distance == pytest.approx(10.0, abs=1e-3)
    assert shifted.heading == pytest.approx(0.0, abs=1e-6)


def test_the_fixes_are_east_north_at_the_given_origin():
    # Another origin (a new rtabmap session) moves rtabmap_map: the same
    # pairs are then 50 m off.
    track = TrackAgreement()
    drive(track, 8.0)
    other = enu_to_lat_lon(ORIGIN, -30.0, -40.0)

    assert track.agreement(other, IDENTITY, min_track=5.0).distance == \
        pytest.approx(50.0, abs=0.01)


def test_only_the_last_track_metres_count():
    # Long ago the fixes were 20 m off rtabmap's track (rtabmap had not
    # settled yet); the last `track` metres agree.
    track = TrackAgreement(track=10.0)
    for i in range(41):
        track.add(fix_at(20.0 if i < 25 else 0.0, float(i)), (0.0, float(i)))

    agreement = track.agreement(ORIGIN, IDENTITY, min_track=5.0)

    assert agreement.span == pytest.approx(10.0, abs=1e-6)
    assert agreement.pairs == 11
    assert agreement.heading == pytest.approx(0.0, abs=1e-6)
    assert agreement.distance == pytest.approx(0.0, abs=1e-3)


def test_standing_leaves_one_pair():
    # Many fixes at one place would outweigh the track.
    track = TrackAgreement(spacing=0.5)
    for _ in range(50):
        track.add(fix_at(0.0, 0.0), (0.0, 0.0))
    drive(track, 6.0)

    assert track.agreement(ORIGIN, IDENTITY, min_track=5.0).pairs == 7


def test_the_gnss_errors_alone_stay_within_30_degrees_and_10_metres():
    # rtabmap_map_offset's limits against the relay's M8 error model
    # (pilsbot_simulation's gnss_imu_relay.py: Gauss-Markov drift 2.10 m per
    # axis, tau 120 s, plus 0.30 m jitter, 1 Hz) at 1 m/s, with rtabmap's
    # track exactly on the truth: the worst case, rtabmap not following the
    # fixes at all. 2000 runs. Over the full 10 m (the node's window once
    # the robot has driven that far) the GNSS errors alone never reach the
    # limits, so they do not make the node report a disagreement. Over
    # min_track (5 m), the shortest window, they turn the track more than
    # 30 deg in well under 1 % of runs (the worst about 34 deg).
    rng = np.random.default_rng(7)
    headings = {5.0: [], 10.0: []}
    distances = []
    a = math.exp(-1.0 / 120.0)
    for _ in range(2000):
        drift = rng.normal(0.0, 2.1, 2)
        errors = []
        for i in range(11):
            if i:
                drift = a * drift + math.sqrt(1 - a * a) * 2.1 * rng.normal(0.0, 1.0, 2)
            errors.append(drift + 0.3 * rng.normal(0.0, 1.0, 2))
        for metres in headings:
            track = TrackAgreement(track=metres)
            drive(track, metres, fix_error=lambda i: errors[i])
            agreement = track.agreement(ORIGIN, IDENTITY, min_track=metres)
            headings[metres].append(abs(math.degrees(agreement.heading)))
            distances.append(agreement.distance)

    assert max(headings[10.0]) < 30.0
    assert np.mean(np.array(headings[5.0]) > 30.0) < 0.01
    assert max(distances) < 10.0
