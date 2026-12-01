"""
The heading from the GNSS track, without ROS.

The EKF of localization.launch.py backend:=ekf cannot find an unknown start
heading reliably by itself (from 180 deg off it may not converge at all:
the M3 spike, pilsbot/pilsbot_simulation#19). The heading initialiser pairs
each GNSS fix (the antenna in map) with where odometry put the antenna at
the fix's stamp (in odom), one pair per place (TrackHeading). Once odometry
has driven `distance` metres it fits the odometry path onto the fixes with
a rigid 2D transform (rotation and translation, no scale; 2D Procrustes)
and takes the robot's pose in map from it. Turns in the path do not matter.
In the spike's Monte Carlo (500 GNSS error seeds) the heading after 20 m
was within 7.3 deg in 95 % of runs. With the spike's error model, 300
seeds and 10 s to 30 min standing before 20 m straight, this
implementation gives 7.0 to 7.6 deg (95 %).
"""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np


def fit_rigid_2d(source, target):
    """
    Return (rotation, translation) that best map source points onto target points.

    Least squares over the pairs (source[i], target[i]): target ~ R(rotation) source +
    translation. No scale.
    """
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    if source.ndim != 2 or source.shape[1] != 2 or source.shape != target.shape or \
            len(source) < 2:
        raise ValueError('fit_rigid_2d needs two equally long lists of at least two 2D points')
    source_centre, target_centre = source.mean(axis=0), target.mean(axis=0)
    h = (source - source_centre).T @ (target - target_centre)
    rotation = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    translation = target_centre - rotation_matrix(rotation) @ source_centre
    return rotation, translation


def rotation_matrix(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def antenna_position(pose, lever):
    """Return the antenna's (x, y) for a robot pose (x, y, yaw) and the antenna's (x, y) on it."""
    x, y, yaw = pose
    return np.array([x, y]) + rotation_matrix(yaw) @ np.asarray(lever, dtype=float)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class OdometryTrack:
    """
    The odometry poses of the last `history` seconds: the pose at a stamp, and the distance driven.

    distance counts every metre of the path since the first pose, back and forth.
    """

    def __init__(self, history=10.0, max_gap=0.2):
        self.history = history
        self.max_gap = max_gap
        self.poses = deque()  # (stamp, x, y, yaw), oldest first
        self.distance = 0.0

    def add(self, stamp, x, y, yaw):
        if self.poses and stamp <= self.poses[-1][0]:
            return  # out of order or repeated
        if self.poses:
            self.distance += math.hypot(x - self.poses[-1][1], y - self.poses[-1][2])
        self.poses.append((stamp, x, y, yaw))
        while self.poses[0][0] < stamp - self.history:
            self.poses.popleft()

    def pose_at(self, stamp):
        """Return (x, y, yaw) at stamp, interpolated, or None outside the kept poses."""
        if not self.poses or stamp < self.poses[0][0]:
            return None
        newest = self.poses[-1]
        if stamp >= newest[0]:
            # A fix may arrive stamped a little after the newest odometry.
            return newest[1:] if stamp - newest[0] <= self.max_gap else None
        after = next(i for i, pose in enumerate(self.poses) if pose[0] >= stamp)
        t1, x1, y1, yaw1 = self.poses[after]
        if after == 0 or t1 == stamp:
            return (x1, y1, yaw1)
        t0, x0, y0, yaw0 = self.poses[after - 1]
        share = (stamp - t0) / (t1 - t0)
        return (x0 + share * (x1 - x0), y0 + share * (y1 - y0),
                wrap(yaw0 + share * wrap(yaw1 - yaw0)))


@dataclass
class Estimate:
    """The robot's pose in map at the last fix, from the GNSS track."""

    x: float
    y: float
    heading: float  # yaw of base_footprint in map [rad]
    rotation: float  # of odom against map [rad]
    residual_rms: float  # of the fit [m]
    fixes: int  # pairs in the fit (TrackHeading keeps one per place)
    stamp: float


class TrackHeading:
    """
    Fixes paired with odometry, and the robot's pose in map from them.

    add_fix() takes the antenna in odom and in map, and the robot's (base_footprint)
    odometry pose, at one fix. estimate() returns the robot's pose in map at the last
    fix once `distance` metres are driven, at least `min_fixes` pairs are kept, and the
    antenna's path spans at least half the distance (so that metre-level GNSS errors
    do not decide the fit, e.g. on a small circle).

    A fix becomes a new pair only once the antenna has moved `spacing` metres in odom
    from where the last pair's place began; until then it replaces the last pair.
    Standing (at boot, at the start of a bag) thus leaves one pair. Many pairs at one
    place would average their GNSS errors out and pin that place in map, so that the
    slowly drifting GNSS error of the drive (the spike's relay: tau 120 s) could not
    go into the translation and would turn the heading instead. It also bounds the
    pairs to about one per `spacing` metres driven.
    """

    def __init__(self, distance=20.0, min_fixes=5, spacing=0.5):
        self.distance = distance
        self.min_fixes = min_fixes
        self.spacing = spacing
        self.odometry = []  # antenna in odom, one per pair
        self.fixes = []  # antenna in map, one per pair
        self.place = None  # antenna in odom where the last pair's place began
        self.settled_span = 0.0  # largest distance between the pairs but the last
        self.last_pose = None
        self.last_stamp = None

    def add_fix(self, antenna_odom, antenna_map, pose, stamp=None):
        antenna_odom = np.asarray(antenna_odom, dtype=float)
        antenna_map = np.asarray(antenna_map, dtype=float)
        if self.place is not None and \
                np.linalg.norm(antenna_odom - self.place) < self.spacing:
            self.odometry[-1] = antenna_odom
            self.fixes[-1] = antenna_map
        else:
            if self.odometry:
                self.settled_span = max(self.settled_span,
                                        reach(self.odometry[-1], self.odometry[:-1]))
            self.odometry.append(antenna_odom)
            self.fixes.append(antenna_map)
            self.place = antenna_odom
        self.last_pose = pose
        self.last_stamp = stamp

    def span(self):
        """Return the largest distance between two pairs' odometry points."""
        return max(self.settled_span, reach(self.odometry[-1], self.odometry[:-1]))

    def estimate(self, driven):
        if driven < self.distance or len(self.fixes) < max(self.min_fixes, 2) or \
                self.span() < self.distance / 2:
            return None
        rotation, translation = fit_rigid_2d(self.odometry, self.fixes)
        residuals = (np.array(self.odometry) @ rotation_matrix(rotation).T + translation -
                     np.array(self.fixes))
        x, y, yaw = self.last_pose
        position = rotation_matrix(rotation) @ np.array([x, y]) + translation
        return Estimate(x=float(position[0]), y=float(position[1]),
                        heading=wrap(yaw + rotation), rotation=rotation,
                        residual_rms=float(np.sqrt(np.mean(np.sum(residuals ** 2, axis=1)))),
                        fixes=len(self.fixes), stamp=self.last_stamp)


def reach(point, points):
    """Return the largest distance from point to any of points (0 for none)."""
    if not points:
        return 0.0
    return float(np.max(np.linalg.norm(np.asarray(points) - point, axis=1)))
