"""
rtabmap's recent track against the GNSS fixes, without ROS (for rtabmap_map_offset).

That rtabmap's fixes span min_track metres does not mean its heading is
right: with a sparse graph (rtabmap starved of images on a busy machine)
rtabmap_map was placed after 18.3 m while rtabmap's heading stayed about
105 deg off for 20 m (pilsbot/pilsbot_navigation#13, second review).
rtabmap_map_offset therefore compares where rtabmap puts the robot with the
fixes, both in rtabmap_map, once it has placed rtabmap_map, and warns while
they disagree.

TrackAgreement pairs each fix with the robot's odometry (odom ->
base_footprint) at the fix's stamp, one pair per place as TrackHeading
does: standing leaves one pair, so that many fixes at one place do not
outweigh the track. agreement() puts the odometry into rtabmap_map with
rtabmap's current correction (rtabmap_map -> odom): the track as rtabmap
sees it now, not with the correction it had at each fix. The fixes go into
rtabmap_map as east-north at rtabmap's GNSS origin (rtabmap's local tangent
plane, rtabmap_origin.py). rtabmap puts base_footprint at the fix (it
ignores the antenna's lever, 0.30 m), so the two are compared directly.

Over the last `track` metres of odometry (at least min_track), it returns
the rotation that turns rtabmap's track onto the fixes (fit_rigid_2d, so
turns in the path do not matter) and the mean distance between rtabmap's
pose and the fix.
"""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from pilsbot_navigation.rtabmap_origin import east_north, ecef
from pilsbot_navigation.track_heading import fit_rigid_2d, rotation_matrix, wrap


@dataclass(frozen=True)
class Agreement:
    """How rtabmap's recent track lies on the fixes."""

    heading: float  # rad: rotation turning rtabmap's track onto the fixes' track
    distance: float  # m: mean distance between rtabmap's pose and the fix
    span: float  # m of odometry compared
    pairs: int


class TrackAgreement:
    """Fixes paired with odometry; how rtabmap's track lies on them (agreement())."""

    def __init__(self, track=10.0, spacing=0.5):
        self.track = track
        self.spacing = spacing
        self.pairs = deque()  # ((latitude, longitude, altitude), odometry (x, y))
        self.place = None  # odometry where the last pair's place began

    def add(self, fix, odometry):
        """Add a fix (latitude, longitude, altitude) and the odometry (x, y) at its stamp."""
        odometry = np.asarray(odometry, dtype=float)
        if self.place is not None and np.linalg.norm(odometry - self.place) < self.spacing:
            self.pairs[-1] = (tuple(fix), odometry)
            return
        self.pairs.append((tuple(fix), odometry))
        self.place = odometry
        # Keep the last `track` metres: drop the oldest pair while the next
        # one still reaches that far from the newest.
        while len(self.pairs) > 2 and \
                np.linalg.norm(self.pairs[1][1] - odometry) >= self.track:
            self.pairs.popleft()

    def span(self):
        """Return how far (m of odometry) the kept pairs reach from the newest."""
        if not self.pairs:
            return 0.0
        newest = self.pairs[-1][1]
        return max(float(np.linalg.norm(odometry - newest)) for _, odometry in self.pairs)

    def agreement(self, origin, correction, min_track):
        """
        Return the Agreement of rtabmap's track with the fixes, or None below min_track.

        origin: rtabmap's GNSS origin (latitude, longitude); correction:
        rtabmap_map -> odom as (x, y, yaw).
        """
        span = self.span()
        if span < min_track or len(self.pairs) < 2:
            return None
        rotation = rotation_matrix(correction[2])
        estimates = np.array([rotation @ odometry for _, odometry in self.pairs]) + \
            np.array(correction[:2])
        fixes = np.array([east_north(ecef(latitude, longitude, altitude), origin[0], origin[1],
                                     altitude)
                          for (latitude, longitude, altitude), _ in self.pairs])
        turn, _ = fit_rigid_2d(estimates, fixes)
        distance = float(np.mean(np.linalg.norm(fixes - estimates, axis=1)))
        return Agreement(heading=wrap(turn), distance=distance, span=span,
                         pairs=len(self.pairs))


def disagrees(agreement, max_heading_difference, max_distance):
    """Return whether an Agreement is beyond the limits (radians, metres)."""
    return abs(agreement.heading) > max_heading_difference or \
        agreement.distance > max_distance or not math.isfinite(agreement.distance)
