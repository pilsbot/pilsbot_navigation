# The localisation test's scenarios and tolerances (test_localization.launch.py),
# one list for both backends: a scenario runs under every backend it names,
# so a route covers both at once. test_localization_scenarios.py checks them
# without Gazebo, and plans every route on citysim_block's streets with a
# kinematic model of the robot (route_path).
from collections import namedtuple
import math
import os

BACKENDS = ('rtabmap', 'ekf')

# GNSS-level (M8) tolerances. M3's absolute accuracy is bounded by the
# u-blox M8 (spec pilsbot/pilsbot_vscode_ws#41, "Accuracy", 2026-12-02):
# these are a regression guard at that level, not a navigation
# requirement. Street level, <= 1 m and <= 5 deg relative to the planning
# map, is milestone 4, map-relative localisation
# (pilsbot/pilsbot_vscode_ws#50).
#
# Q51 (2026-12-02): the position check is relative to the receiver. A run
# passes when its worst position error over the checked stretch is at most
# the worst GNSS error over the same stretch plus GNSS_LEVEL_MARGIN_M, and
# its worst heading error at most GNSS_LEVEL_HEADING. The fixed 6 m before
# it tested the relay's seed rather than the estimator: with sensor_seed 0
# the receiver itself is 5 to 6 m off after long standing. Both errors are
# in map: the estimate's is map -> base_footprint against ground-truth
# base_footprint, the receiver's is /fix against the ground-truth gps
# antenna (gnss_level, over_stretch; test_localization.launch.py).
GNSS_LEVEL_MARGIN_M = 1.0
GNSS_LEVEL_HEADING = math.radians(10.0)
# A single fix lies this close to the antenna's true position (m): the
# relay's error stayed within 6.03 m with sensor_seed 0, within 1 m at the
# start of a run. Used where the test checks a fix itself (the first fix
# as datum, node 1's fix), not the estimate.
FIX_NEAR_ANTENNA = 6.0

# Where the check starts, agreed after the M3 spike
# (pilsbot/pilsbot_navigation#8 and #9, spec pilsbot/pilsbot_vscode_ws#41):
# from 25 m driven on, where the EKF's heading initialiser has reset it
# (after 20 m); with start_heading (ekf only), from the first estimate on,
# standing included (pilsbot/pilsbot_navigation#12). rtabmap is
# checked from 20 m (#9 allows tighter checks where the runs support
# them). From 15 m it is not safe: in the review of #13 it was within 3.9
# deg and 2.4 m from 15 m on in all four scenarios, but in one of the next
# four runs its heading stayed 15 deg off until 18 m (180 deg; 30.6 deg at
# 10.3 m in another). From 20 m on the worst of 11 further runs was 5.3
# deg and 3.8 m, and of 4 more after the second review 7.2 deg and 3.7 m.
# Its map frame was placed (after MIN_TRACK) after 6.3 to 14.3 m on an
# idle machine.
# The risk of 20 m rather than the agreed 25 m: the run also needs an
# estimate from 21 m on (test_0), so a placement after 21 m fails it. On a
# busy machine rtabmap can get no images for a minute or more (#7): then
# the graph is sparse and the placement late (after 24.3 m and 18.3 m in two
# runs at load 12 to 16; the second also had rtabmap's heading 105 deg off,
# which no check distance would have passed; rtabmap_map_offset now warns
# about such a track). Those runs fail whatever the check distance; the
# localisation test needs an idle machine for rtabmap.
CHECK_FROM = {'ekf': 25.0, 'rtabmap': 20.0}
FROM_LL_TOLERANCE = 0.1  # m, at 100 m from the origin
ROUND_TRIP_TOLERANCE = 0.001  # m, toLL then fromLL

# The heading initialiser's distance (localization.launch.py): it fits the
# odometry path onto the GNSS track after this much odometry.
HEADING_INITIALISER_DISTANCE = 20.0

# rtabmap_map_offset's min_track (localization.launch.py): no estimate
# under rtabmap before rtabmap's fixes span it.
MIN_TRACK = 5.0

# backend:=rtabmap runs also start the ekf backend beside it (under a
# namespace, without map -> odom) on the same sensor data: the two must
# agree from where both are checked on (the EKF from 25 m), and not before
# the reference EKF's heading initialiser has reset it (its GNSS input
# starts only once rtabmap_map is placed: it reset after 20.3 to 25.3 m).
# Both follow the same GNSS: 0.26-1.42 m apart on average, at most 1.77 m,
# in 12 runs (the spike: 0.67 m mean, 2.25 m max). The position tolerance
# is about 1.3 times the spike's maximum (2.25 m), rounded to 3 m. The
# heading tolerance, 12 deg, lies between the largest difference measured
# (8.5 deg) and the sum of the two backends' worst heading errors (the
# EKF's 7.7 deg in the spike, rtabmap's 5.3 deg above: 13.0 deg), which two
# estimates each within its own worst case can be apart.
AGREEMENT_FROM = CHECK_FROM['ekf']
AGREEMENT_POSITION = 3.0  # m
AGREEMENT_HEADING = math.radians(12.0)
# m of driving over which they are compared, at least.
AGREEMENT_SPAN = 5.0

# Standing before the long-standing scenario's route, at least (s of sim
# time): the bug fixed in PR #11's review, where fixes taken while standing
# biased the heading initialiser's fit (pilsbot/pilsbot_navigation#12).
LONG_STANDING = 60.0

# Turns the routes may drive, (|steering| rad, speed m/s): the ones
# pilsbot_simulation's route checks drive without a runaway in
# citysim_block and on flat ground (test_sim_citysim.launch.py,
# test_sim_drive.launch.py; pilsbot/pilsbot_simulation#22 is fixed: the
# "runaway" was a collision). Negative steering turns left.
DRIVEN_TURNS = {(0.111, 1.0), (0.111, 1.5), (0.15, 1.0), (0.3, 0.8), (0.3, 0.4)}

# Route phases, driven in order:
#   ('wait', seconds of sim time)               standing, steering 0
#   ('straight', metres of odometry, speed)     steering 0
#   ('turn', degrees of odometry yaw, steering, speed)
# The odometry ends a phase, as a driver would. A route stands only at its
# start: the first wait lets the estimate take in the first fixes (the test
# starts the route once /odom is published, so the controllers are active).
# Spawn poses are on citysim_block's roads, in Gazebo's world frame:
# east-north at the site origin like map (with datum 'site').
# start_heading: the localisation's start_heading:= (degrees), or None.
# rtabmap_equivalent (start_heading scenarios only): rtabmap refuses
# start_heading; the scenario it runs instead, the same spawn point and
# route with an unknown heading. Its standing phase is checked from where
# rtabmap_map is placed (no estimate before, test_0), its estimate from
# 20 m on.
# datum: localization.launch.py's datum:= ('site' if not given).
EAST_LANE_0 = {'x': '-35.0', 'y': '-1.8', 'yaw': '0.0'}
NORTH_STREET_90 = {'x': '-13.2', 'y': '-20.0', 'yaw': str(math.pi / 2)}
# The spike's main route ("block"): east from citysim's spawn point, the
# gentle -0.111 rad left turn into the north-south street, north on it.
TURN_LEFT_GENTLE = [('wait', 10.0), ('straight', 15.8, 1.0), ('turn', 90, -0.111, 1.0),
                    ('straight', 22.0, 1.0)]
# West on the main road's northern lane, a sharp right turn into the
# north-south street at 0.8 m/s (+0.3 rad, radius 2.2 m), north on it. 82
# deg of odometry yaw: the robot turns about 8 deg more while the steering
# returns to 0 (measured in the sim), so it heads north (route_path).
WEST_LANE_180 = {'x': '5.0', 'y': '1.8', 'yaw': str(math.pi)}
TURN_RIGHT_SHARP = [('wait', 10.0), ('straight', 17.8, 1.0), ('turn', 82, 0.3, 0.8),
                    ('straight', 23.0, 1.0)]

SCENARIOS = {
    # Heading east, the direction the EKF assumes: the spawn point of
    # citysim and citysim_block, along the main road's southern lane.
    'unknown_heading_0': {
        'spawn': EAST_LANE_0,
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 40.0, 1.0)],
        'backends': BACKENDS,
    },
    # Heading north on the north-south street (the spike's live90 and
    # rtab3 runs).
    'unknown_heading_90': {
        'spawn': NORTH_STREET_90,
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 32.0, 1.0)],
        'backends': BACKENDS,
    },
    # Heading west, the EKF starts at 0 (east): its saddle point, which the
    # heading initialiser must resolve. Along the main road's northern lane.
    'unknown_heading_180': {
        'spawn': {'x': '20.0', 'y': '1.8', 'yaw': str(math.pi)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 40.0, 1.0)],
        'backends': BACKENDS,
    },
    # Heading south (-90 deg) on the north-south street, driven the other
    # way.
    'unknown_heading_minus_90': {
        'spawn': {'x': '-13.2', 'y': '12.0', 'yaw': str(-math.pi / 2)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 32.0, 1.0)],
        'backends': BACKENDS,
    },
    # Spawned heading north with start_heading:=90: no initialiser, checked
    # from the first estimate on, while standing and then driving.
    'start_heading_90': {
        'spawn': NORTH_STREET_90,
        'start_heading': '90',
        'route': [('wait', 10.0), ('straight', 32.0, 1.0)],
        'backends': ('ekf',),
        'rtabmap_equivalent': 'unknown_heading_90',
    },
    # The spike's main route: the initialiser fits across the left turn
    # (40 deg of it lie within its 20 m).
    'turn_left_gentle': {
        'spawn': EAST_LANE_0,
        'start_heading': None,
        'route': TURN_LEFT_GENTLE,
        'backends': BACKENDS,
    },
    'start_heading_turn_left_gentle': {
        'spawn': EAST_LANE_0,
        'start_heading': '0',
        'route': TURN_LEFT_GENTLE,
        'backends': ('ekf',),
        'rtabmap_equivalent': 'turn_left_gentle',
    },
    # A sharp right turn at 0.8 m/s, out of and back into straights at
    # 1 m/s; within the initialiser's 20 m are 52 deg of it.
    'turn_right_sharp': {
        'spawn': WEST_LANE_180,
        'start_heading': None,
        'route': TURN_RIGHT_SHARP,
        'backends': BACKENDS,
    },
    'start_heading_turn_right_sharp': {
        'spawn': WEST_LANE_180,
        'start_heading': '180',
        'route': TURN_RIGHT_SHARP,
        'backends': ('ekf',),
        'rtabmap_equivalent': 'turn_right_sharp',
    },
    # unknown_heading_0 after LONG_STANDING more of standing (70 s in all):
    # the fixes taken while standing must not bias the initialiser's fit
    # (one pair kept while standing), nor rtabmap's GNSS priors.
    'long_standing': {
        'spawn': EAST_LANE_0,
        'start_heading': None,
        'route': [('wait', 10.0 + LONG_STANDING), ('straight', 40.0, 1.0)],
        'backends': BACKENDS,
    },
    # datum:=first_fix: map's origin at the first fix, 24 m from the site
    # origin, so a map at the site origin fails the position check.
    'first_fix_datum': {
        'spawn': NORTH_STREET_90,
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 32.0, 1.0)],
        'backends': BACKENDS,
        'datum': 'first_fix',
    },
}


class GnssLevel(namedtuple('GnssLevel',
                           'worst_position worst_heading gnss_worst gnss_mean fixes limit')):
    """A run's GNSS-level (M8) check: its worst errors against the receiver's."""

    @property
    def position_ok(self):
        return self.worst_position <= self.limit

    @property
    def heading_ok(self):
        return self.worst_heading <= GNSS_LEVEL_HEADING

    @property
    def passed(self):
        return self.position_ok and self.heading_ok

    def describe(self):
        return (f'estimate worst {self.worst_position:.2f} m; GNSS over the same stretch worst '
                f'{self.gnss_worst:.2f} m, mean {self.gnss_mean:.2f} m ({self.fixes} fixes); '
                f'limit {self.limit:.2f} m (GNSS worst + {GNSS_LEVEL_MARGIN_M:g} m); heading '
                f'worst {math.degrees(self.worst_heading):.1f} deg, limit '
                f'{math.degrees(GNSS_LEVEL_HEADING):.1f} deg')


def gnss_level(worst_position, worst_heading, gnss_errors):
    """
    Return the GNSS-level (M8) check of a run's worst errors (m, rad).

    gnss_errors: the receiver's position errors (m) over the same stretch.
    The position limit is their worst plus GNSS_LEVEL_MARGIN_M.
    """
    errors = list(gnss_errors)
    if not errors:
        raise ValueError('no GNSS error over the checked stretch')
    if not all(math.isfinite(error) and error >= 0.0 for error in errors):
        raise ValueError(f'invalid GNSS errors {errors}')
    worst = max(errors)
    return GnssLevel(worst_position, worst_heading, worst, sum(errors) / len(errors),
                     len(errors), worst + GNSS_LEVEL_MARGIN_M)


def over_stretch(timed, start, end):
    """Return the values of the (stamp, value) pairs stamped from start to end."""
    return [value for stamp, value in timed if start <= stamp <= end]


# The checked stretch must be covered, its edges included (coverage; review
# of PR #18: /gps/filtered was compared only over the last ~14 s, where
# ground truth's history still reached). /gps/filtered (navsat_transform,
# 30 Hz) without a gap over FILTERED_MAX_GAP and at FILTERED_MIN_RATE at
# least; /fix (the relay, 1 Hz) without a gap over FIX_MAX_GAP (s of sim
# time), so that the GNSS-level limit comes from the whole stretch.
FILTERED_MAX_GAP = 0.5
FILTERED_MIN_RATE = 15.0
FIX_MAX_GAP = 2.0


Coverage = namedtuple('Coverage', 'count rate largest_gap')


def coverage(stamps, start, end):
    """
    Return how the stamps cover the stretch from start to end (s).

    count and rate (per s) of the stamps within it, and the largest gap
    without one, from start to the first and from the last to end included.
    """
    within = sorted(stamp for stamp in stamps if start <= stamp <= end)
    edges = [start] + within + [end]
    largest_gap = max(later - earlier for earlier, later in zip(edges, edges[1:]))
    duration = end - start
    rate = len(within) / duration if duration > 0.0 else 0.0
    return Coverage(len(within), rate, largest_gap)


def check_from(backend, name):
    """Return the odometry (m) from which a run's estimate is checked."""
    return 0.0 if SCENARIOS[name]['start_heading'] is not None else CHECK_FROM[backend]


def checked_while_standing(backend, name):
    """
    Return whether a run's estimate is checked from its first estimate on.

    With start_heading: from the EKF's first GNSS position on, while the
    robot stands. Before it the EKF sits at map's origin (its initial
    state, variance 1e4 m^2): no estimate of the position yet.
    """
    return SCENARIOS[name]['start_heading'] is not None


def datum(name):
    """Return the scenario's datum:= ('site' or 'first_fix')."""
    return SCENARIOS[name].get('datum', 'site')


def phase_speed(phase):
    """Return a phase's speed (m/s): 0 standing."""
    return {'wait': 0.0, 'straight': phase[-1], 'turn': phase[-1]}[phase[0]]


def turns(name):
    """Return the scenario's turn phases."""
    return [phase for phase in SCENARIOS[name]['route'] if phase[0] == 'turn']


# --- The routes on citysim_block's streets -------------------------------------------

# The streets between citysim_block's sidewalks (x0, x1, y0, y1; Gazebo's
# world frame): the main road along x and the north-south street that
# crosses it, which ends at the block world's edge in the north and, in the
# south, before a parked car (PARKED_CAR). As pilsbot_simulation's
# test_sim_citysim.launch.py, which ends the north-south street at the
# crossing. test_localization_scenarios.py checks them against the world.
STREETS = [(-41.3, 41.3, -3.7, 3.7), (-18.7, -11.3, -27.6, 30.0)]
# hatchback_blue_599: the model's pose and its mesh's extent in the world
# (hatchback.obj, scale 0.0254, turned by pi in all).
PARKED_CAR = {'name': 'hatchback_blue_599', 'position': (-12.45, -29.97),
              'extent': (-13.52, -11.38, -31.63, -27.63)}
# The farthest any collision of the robot reaches from base_footprint (m;
# pilsbot_simulation's sim_test_support.ROBOT_RADIUS): a front wheel at a
# steering end stop.
ROBOT_RADIUS = 1.05
# The kinematic model's path keeps at least this much more (m): the sim's
# robot is not the model.
PLANNING_MARGIN = 0.5
# pilsbot_description's profile: front axle pivot to rear axle centre
# (base_footprint).
WHEELBASE = 0.67
# The steering follows its command at about this rate (rad/s): out of the
# sharp right turn (87 deg of odometry yaw at +0.3 rad and 0.8 m/s) the
# robot turned 8.0 deg more in the sim (ground truth 7.9), the model 8.0
# at 0.5 (1.0, the test's steering_angle_velocity, gives 3.2).
STEERING_RATE = 0.5


def free_area_margin(x, y):
    """Return how far base_footprint at (x, y) is inside the free area (m; < 0 outside)."""
    return max(min(x - x0 - ROBOT_RADIUS, x1 - ROBOT_RADIUS - x,
                   y - y0 - ROBOT_RADIUS, y1 - ROBOT_RADIUS - y) for x0, x1, y0, y1 in STREETS)


def in_free_area(x, y):
    """Return whether no part of the robot at (x, y) reaches beyond the streets."""
    return free_area_margin(x, y) >= 0.0


def route_path(name, step=0.01):
    """
    Return the route's path in a kinematic model, [(x, y, yaw, driven)].

    base_footprint (rear axle centre) from the spawn pose; the driven
    front axle pivots: yaw rate -speed sin(steering) / WHEELBASE,
    base_footprint moves at speed cos(steering). The steering follows its
    command at STEERING_RATE; a phase ends on base_footprint's distance or
    yaw, as the test's odometry ends it. After the route the steering
    returns to 0 at speed.
    """
    spawn = SCENARIOS[name]['spawn']
    x, y, yaw = float(spawn['x']), float(spawn['y']), float(spawn['yaw'])
    steering, driven = 0.0, 0.0
    path = [(x, y, yaw, driven)]
    phases = [phase for phase in SCENARIOS[name]['route'] if phase[0] != 'wait']
    for index, phase in enumerate(phases + [('settle', None, 0.0, phases[-1][-1])]):
        command = phase[2] if phase[0] in ('turn', 'settle') else 0.0
        speed = phase_speed(phase) if phase[0] != 'settle' else phase[-1]
        done = 0.0
        while True:
            if phase[0] == 'straight' and done >= phase[1]:
                break
            if phase[0] == 'turn' and done >= math.radians(abs(phase[1])):
                break
            if phase[0] == 'settle' and steering == 0.0:
                break
            dt = step / speed  # s per step of the pivot
            change = STEERING_RATE * dt
            steering += max(-change, min(change, command - steering))
            rate = -speed * math.sin(steering) / WHEELBASE
            forward = speed * math.cos(steering)
            x += forward * math.cos(yaw) * dt
            y += forward * math.sin(yaw) * dt
            yaw += rate * dt
            driven += forward * dt
            done += forward * dt if phase[0] == 'straight' else abs(rate) * dt
            path.append((x, y, yaw, driven))
    return path


def selected(variable, known):
    """Return the comma-separated names in an environment variable (all known if unset)."""
    value = os.environ.get(variable, '').strip()
    if not value:
        return list(known)
    names = [name.strip() for name in value.split(',') if name.strip()]
    unknown = sorted(set(names) - set(known))
    if unknown:
        raise ValueError(f'{variable}: unknown {", ".join(unknown)} '
                         f'(known: {", ".join(known)})')
    return names


def runs():
    """
    Return the (backend, scenario) pairs to run, backend by backend.

    PILSBOT_LOCALIZATION_BACKENDS and PILSBOT_LOCALIZATION_SCENARIOS
    (comma-separated) narrow them down, e.g. to one backend while working
    on it.
    """
    backends = selected('PILSBOT_LOCALIZATION_BACKENDS', BACKENDS)
    scenarios = selected('PILSBOT_LOCALIZATION_SCENARIOS', list(SCENARIOS))
    return [(backend, name) for backend in BACKENDS if backend in backends
            for name in SCENARIOS if name in scenarios and backend in SCENARIOS[name]['backends']]
