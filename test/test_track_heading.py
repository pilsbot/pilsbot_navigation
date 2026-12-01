# The heading initialiser's arithmetic (pilsbot_navigation.track_heading):
# the rigid 2D fit of the odometry path onto the GNSS track, the odometry
# track it pairs the fixes with, and when it gives an estimate. No ROS.
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pilsbot_navigation.track_heading import antenna_position, fit_rigid_2d, \
    OdometryTrack, TrackHeading  # noqa: E402, I100


def rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray(points, dtype=float) @ np.array([[c, s], [-s, c]])


def angle_error(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


# An L: 16 m east, then 10 m north, a point per metre (the spike's block
# route, shortened).
L_PATH = np.array([(x, 0.0) for x in range(17)] + [(16.0, y) for y in range(1, 11)])


# --- fit_rigid_2d --------------------------------------------------------------

@pytest.mark.parametrize('degrees', [0, 30, 90, -135, 180])
def test_the_fit_recovers_an_exact_rotation_and_translation(degrees):
    angle = math.radians(degrees)
    target = rotate(L_PATH, angle) + (12.5, -40.0)

    rotation, translation = fit_rigid_2d(L_PATH, target)

    assert angle_error(rotation, angle) < 1e-9
    assert np.allclose(translation, (12.5, -40.0), atol=1e-9)


def test_the_fit_has_no_scale():
    # A track 1 % longer than the odometry path: still a pure rotation, and
    # the translation centres the path on the track.
    target = rotate(L_PATH, 0.5) * 1.01

    rotation, translation = fit_rigid_2d(L_PATH, target)
    fitted = rotate(L_PATH, rotation) + translation

    assert angle_error(rotation, 0.5) < 1e-9
    assert np.allclose(fitted.mean(axis=0), target.mean(axis=0))


def test_a_straight_path_determines_the_heading():
    straight = np.array([(x, 0.0) for x in range(21)])

    rotation, _ = fit_rigid_2d(straight, rotate(straight, 2.0))

    assert angle_error(rotation, 2.0) < 1e-9


def test_noise_on_the_track_turns_the_fit_only_a_little():
    # White 0.5 m noise on 21 fixes over 20 m straight: the heading is good
    # to a few degrees (the spike's drifting error is larger; its numbers
    # are in the launch test).
    straight = np.array([(x, 0.0) for x in range(21)])
    noise = np.random.default_rng(3).normal(0.0, 0.5, straight.shape)

    rotation, _ = fit_rigid_2d(straight, rotate(straight, 1.0) + noise)

    assert angle_error(rotation, 1.0) < math.radians(5.0)


def test_the_fit_needs_two_points_of_each():
    with pytest.raises(ValueError):
        fit_rigid_2d([(0.0, 0.0)], [(1.0, 1.0)])
    with pytest.raises(ValueError):
        fit_rigid_2d([(0.0, 0.0), (1.0, 0.0)], [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)])


# --- antenna_position ------------------------------------------------------------

def test_the_antenna_turns_with_the_robot():
    # gps is 0.30 m ahead of base_footprint (URDF placeholder).
    assert np.allclose(antenna_position((1.0, 2.0, 0.0), (0.3, 0.0)), (1.3, 2.0))
    assert np.allclose(antenna_position((1.0, 2.0, math.pi / 2), (0.3, 0.0)), (1.0, 2.3))
    assert np.allclose(antenna_position((0.0, 0.0, math.pi), (0.3, 0.1)), (-0.3, -0.1))


# --- OdometryTrack -----------------------------------------------------------------

def test_the_track_sums_the_path_driven():
    track = OdometryTrack()
    for stamp, x in enumerate([0.0, 1.0, 2.0, 1.5, 3.0]):
        track.add(float(stamp), x, 0.0, 0.0)

    # Back and forth counts: 1 + 1 + 0.5 + 1.5.
    assert track.distance == pytest.approx(4.0)


def test_the_track_interpolates_the_pose_at_a_stamp():
    track = OdometryTrack()
    track.add(10.0, 0.0, 0.0, 0.0)
    track.add(11.0, 1.0, 2.0, 0.2)

    x, y, yaw = track.pose_at(10.25)

    assert (x, y, yaw) == pytest.approx((0.25, 0.5, 0.05))


def test_the_yaw_is_interpolated_the_short_way_round():
    track = OdometryTrack()
    track.add(0.0, 0.0, 0.0, math.radians(170))
    track.add(1.0, 0.0, 0.0, math.radians(-170))

    _, _, yaw = track.pose_at(0.5)

    assert angle_error(yaw, math.pi) < 1e-9


def test_a_stamp_shortly_after_the_newest_pose_takes_the_newest_pose():
    # A fix may arrive stamped a little after the last odometry message.
    track = OdometryTrack(max_gap=0.2)
    track.add(0.0, 0.0, 0.0, 0.0)
    track.add(0.1, 0.1, 0.0, 0.0)

    assert track.pose_at(0.25) == pytest.approx((0.1, 0.0, 0.0))
    assert track.pose_at(0.5) is None


def test_stamps_outside_the_kept_history_have_no_pose():
    track = OdometryTrack(history=5.0)
    for stamp in range(20):
        track.add(float(stamp), float(stamp), 0.0, 0.0)

    assert track.pose_at(10.0) is None
    assert track.pose_at(16.5) == pytest.approx((16.5, 0.0, 0.0))
    assert OdometryTrack().pose_at(0.0) is None


def test_older_odometry_is_ignored():
    track = OdometryTrack()
    track.add(1.0, 0.0, 0.0, 0.0)
    track.add(2.0, 1.0, 0.0, 0.0)
    track.add(1.5, 50.0, 0.0, 0.0)

    assert track.distance == pytest.approx(1.0)
    assert track.pose_at(1.5) == pytest.approx((0.5, 0.0, 0.0))


# --- TrackHeading ------------------------------------------------------------------

LEVER = (0.3, 0.0)


def drive(true_heading, start, odometry_path, noise=None):
    """
    Feed an odometry path and its fixes to a TrackHeading; return its estimates.

    The path is base_footprint poses in odom (starting at the origin, heading 0); the
    fixes are where the antenna is if the robot started at `start` in map with
    `true_heading`.
    """
    initialiser = TrackHeading(distance=20.0, min_fixes=5)
    estimates = []
    for i, pose in enumerate(odometry_path):
        antenna_odom = antenna_position(pose, LEVER)
        antenna_map = rotate([antenna_odom], true_heading)[0] + start
        if noise is not None:
            antenna_map = antenna_map + noise[i]
        initialiser.add_fix(antenna_odom, antenna_map, pose)
        estimates.append(initialiser.estimate(driven=i * 1.0))
    return estimates


def straight_path(length):
    return [(float(x), 0.0, 0.0) for x in range(length + 1)]


def l_path():
    # base_footprint poses at 1 m spacing: 16 m along x, then 10 m along y.
    return ([(float(x), 0.0, 0.0) for x in range(17)] +
            [(16.0, float(y), math.pi / 2) for y in range(1, 11)])


def test_no_estimate_before_the_distance_is_driven():
    estimates = drive(0.0, (0.0, 0.0), straight_path(25))

    assert all(estimate is None for estimate in estimates[:20])
    assert estimates[20] is not None


@pytest.mark.parametrize('degrees', [0, 90, -135, 180])
def test_the_estimate_is_the_robots_pose_in_map(degrees):
    heading = math.radians(degrees)
    start = np.array((-35.0, -1.8))

    estimate = [e for e in drive(heading, start, l_path()) if e is not None][-1]

    # The last pose of the path, in map.
    last = rotate([(16.0, 10.0)], heading)[0] + start
    assert estimate.x == pytest.approx(last[0], abs=1e-9)
    assert estimate.y == pytest.approx(last[1], abs=1e-9)
    assert angle_error(estimate.heading, heading + math.pi / 2) < 1e-9
    assert angle_error(estimate.rotation, heading) < 1e-9
    assert estimate.residual_rms == pytest.approx(0.0, abs=1e-9)
    assert estimate.fixes == len(l_path())


def test_the_estimate_reports_the_fit_residual():
    noise = np.random.default_rng(1).normal(0.0, 0.5, (26, 2))

    estimate = drive(0.7, (0.0, 0.0), straight_path(25), noise)[-1]

    assert angle_error(estimate.heading, 0.7) < math.radians(5.0)
    # rms of the 2D residuals: about sqrt(2) * 0.5 m.
    assert 0.3 < estimate.residual_rms < 1.0


def test_a_few_fixes_are_not_enough():
    # 20 m driven, but only 3 fixes (e.g. the receiver lost the sky).
    initialiser = TrackHeading(distance=20.0, min_fixes=5)
    for x in (0.0, 10.0, 20.0):
        initialiser.add_fix((x, 0.0), (x, 0.0), (x, 0.0, 0.0))

    assert initialiser.estimate(driven=20.0) is None


def test_driving_in_a_small_circle_is_not_enough():
    # 20 m driven around a circle of 6.4 m diameter: GNSS errors of metres
    # would decide the fit. The track must span at least half the distance.
    radius = 20.0 / (2 * math.pi)
    initialiser = TrackHeading(distance=20.0, min_fixes=5)
    for i in range(21):
        angle = i / 20 * 2 * math.pi
        point = (radius * math.sin(angle), radius * (1 - math.cos(angle)))
        initialiser.add_fix(point, point, (point[0], point[1], angle))

    assert initialiser.estimate(driven=20.0) is None


def test_the_estimate_is_given_for_the_last_fix():
    initialiser = TrackHeading(distance=2.0, min_fixes=2)
    initialiser.add_fix((0.0, 0.0), (5.0, 5.0), (0.0, 0.0, 0.0), stamp=7.0)
    initialiser.add_fix((2.0, 0.0), (5.0, 7.0), (2.0, 0.0, 0.0), stamp=8.0)

    estimate = initialiser.estimate(driven=2.0)

    assert estimate.stamp == 8.0
    assert (estimate.x, estimate.y) == pytest.approx((5.0, 7.0))
    assert angle_error(estimate.heading, math.pi / 2) < 1e-9


def stand_then_drive(standing, drift, length=20, step=1.0):
    """
    Stand `standing` seconds at the origin, then drive straight at `step` m per fix.

    One fix per second; drift(t) is the GNSS error (x, y) at second t. Returns the
    TrackHeading and its estimate once `length` metres are driven.
    """
    initialiser = TrackHeading(distance=float(length), min_fixes=5)
    estimate, t, driven = None, 0, 0.0
    while estimate is None:
        driven = max(0.0, (t - standing) * step)
        pose = (driven, 0.0, 0.0)
        antenna = antenna_position(pose, LEVER)
        initialiser.add_fix(antenna, antenna + np.asarray(drift(t)), pose, stamp=float(t))
        estimate = initialiser.estimate(driven)
        t += 1
    return initialiser, estimate


def test_standing_long_does_not_turn_the_estimate():
    # GNSS errors drift slowly (the spike's relay: tau 120 s, 2.1 m per axis).
    # Here the error swings 2 m left and right across 10 minutes of standing
    # (it averages out), and is about 2 m left while driving. Every fix taken
    # while standing pinned the start near its true position, so the 2 m
    # offset of the drive could not go into the translation and turned the
    # heading (by 7 deg here). Only one fix per standing place counts.
    def drift(t):
        return (0.0, 2.0 * math.sin(2 * math.pi * t / 480.0))

    initialiser, estimate = stand_then_drive(600, drift)

    assert angle_error(estimate.heading, 0.0) < math.radians(1.0)
    # One pair for the standing, then one per metre driven.
    assert estimate.fixes == 21
    assert len(initialiser.fixes) == 21


def test_standing_for_hours_keeps_one_pair():
    initialiser = TrackHeading(distance=20.0, min_fixes=5)
    for t in range(4 * 3600):
        initialiser.add_fix((0.3, 0.0), (0.3 + math.sin(t), math.cos(t)), (0.0, 0.0, 0.0),
                            stamp=float(t))

    assert len(initialiser.fixes) == 1
    # The last fix is kept.
    assert initialiser.fixes[0] == pytest.approx((0.3 + math.sin(4 * 3600 - 1),
                                                  math.cos(4 * 3600 - 1)))
    assert initialiser.estimate(driven=0.0) is None


def test_driving_slowly_still_collects_the_track():
    # 0.2 m per fix: a new pair every 0.6 m (not every fix), never none.
    initialiser, estimate = stand_then_drive(5, lambda t: (0.0, 0.0), step=0.2)

    assert angle_error(estimate.heading, 0.0) < 1e-9
    assert 30 <= estimate.fixes <= 40
