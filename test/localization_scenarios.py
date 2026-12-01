# The localisation test's scenarios and tolerances (test_localization.launch.py),
# one list for both backends: a scenario runs under every backend it names,
# so a new route (e.g. a gentle turn once pilsbot/pilsbot_simulation#22 is
# fixed, pilsbot/pilsbot_navigation#12) covers both at once.
# test_localization_scenarios.py checks them without Gazebo.
import math
import os

BACKENDS = ('rtabmap', 'ekf')

# Agreed after the M3 spike (pilsbot/pilsbot_navigation#8 and #9, spec
# pilsbot/pilsbot_vscode_ws#41): heading <= 10 deg and position <= 6 m from
# 25 m driven on, where the EKF's heading initialiser has reset it (after
# 20 m); with start_heading (ekf only), the same from the start of the
# drive. rtabmap is checked from 20 m (#9 allows tighter checks where the
# runs support them). From 15 m it is not safe: in the review of #13 it was
# within 3.9 deg and 2.4 m from 15 m on in all four scenarios, but in one
# of the next four runs its heading stayed 15 deg off until 18 m (180 deg;
# 30.6 deg at 10.3 m in another). From 20 m on the worst of 11 further
# runs was 5.3 deg and 3.8 m. Its map frame was placed (after MIN_TRACK)
# after 6.3 to 14.3 m (24.3 m once, when rtabmap got no images for 80 s on
# a busy machine).
HEADING_TOLERANCE = math.radians(10.0)
POSITION_TOLERANCE = 6.0
CHECK_FROM = {'ekf': 25.0, 'rtabmap': 20.0}
FROM_LL_TOLERANCE = 0.1  # m, at 100 m from the origin
ROUND_TRIP_TOLERANCE = 0.001  # m, toLL then fromLL

# rtabmap_map_offset's min_track (localization.launch.py): no estimate
# under rtabmap before rtabmap's fixes span it.
MIN_TRACK = 5.0

# backend:=rtabmap runs also start the ekf backend beside it (under a
# namespace, without map -> odom) on the same sensor data: the two must
# agree from where both are checked on (the EKF from 25 m), and not before
# the reference EKF's heading initialiser has reset it (its GNSS input
# starts only once rtabmap_map is placed: it reset after 20.3 to 25.3 m).
# Both follow the same GNSS: 0.26-1.42 m apart on average, at most 1.77 m,
# in 12 runs (the spike: 0.67 m mean, 2.25 m max). The heading tolerance is
# the two backends' worst heading errors added: the EKF's 7.7 deg (the
# spike), rtabmap's 5.3 deg (above), rounded down; measured at most 8.5 deg
# apart.
AGREEMENT_FROM = CHECK_FROM['ekf']
AGREEMENT_POSITION = 3.0  # m
AGREEMENT_HEADING = math.radians(12.0)
# m of driving over which they are compared, at least.
AGREEMENT_SPAN = 5.0

# Steering angles at 1 m/s up to this (rad) do not run away
# (pilsbot/pilsbot_simulation#22); turns are set while standing.
MAX_STEERING = 0.111

# Route phases: ('wait', seconds of sim time), ('straight', metres of
# odometry), ('turn', degrees of odometry yaw, steering angle). The first
# wait lets the controllers activate (hardware activator, 5 s) and the
# estimate take in the first fixes. Spawn poses are on citysim_block's
# roads, in Gazebo's world frame: east-north at the site origin like map.
# start_heading: the localisation's start_heading:= (degrees), or None.
SCENARIOS = {
    # Heading east, the direction the EKF assumes: the spawn point of
    # citysim and citysim_block, along the main road's southern lane.
    'unknown_heading_0': {
        'spawn': {'x': '-35.0', 'y': '-1.8', 'yaw': '0.0'},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 40.0)],
        'backends': BACKENDS,
    },
    # Heading north on the north-south street (the spike's live90 and
    # rtab3 runs).
    'unknown_heading_90': {
        'spawn': {'x': '-13.2', 'y': '-20.0', 'yaw': str(math.pi / 2)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 32.0)],
        'backends': BACKENDS,
    },
    # Heading west, the EKF starts at 0 (east): its saddle point, which the
    # heading initialiser must resolve. Along the main road's northern lane.
    'unknown_heading_180': {
        'spawn': {'x': '20.0', 'y': '1.8', 'yaw': str(math.pi)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 40.0)],
        'backends': BACKENDS,
    },
    # Heading south (-90 deg) on the north-south street, driven the other
    # way. No turn: the spike's main route (east, a -0.111 rad left turn,
    # north) went wrong in all four runs of the EKF test: the steering ran
    # away (pilsbot/pilsbot_simulation#22) or the robot kept turning after
    # the turn. The initialiser's fit across a turn is covered by
    # test_track_heading.py. Add a gentle turn once #22 is fixed
    # (pilsbot/pilsbot_navigation#12).
    'unknown_heading_minus_90': {
        'spawn': {'x': '-13.2', 'y': '12.0', 'yaw': str(-math.pi / 2)},
        'start_heading': None,
        'route': [('wait', 10.0), ('straight', 32.0)],
        'backends': BACKENDS,
    },
    # Spawned heading north with start_heading:=90: no initialiser, the
    # tolerances hold from the start of the drive. The standing before it
    # is not compared: the EKF sits at map's origin until its first GNSS
    # position. ekf only: rtabmap takes no start_heading.
    'start_heading_90': {
        'spawn': {'x': '-13.2', 'y': '-20.0', 'yaw': str(math.pi / 2)},
        'start_heading': '90',
        'route': [('wait', 10.0), ('straight', 32.0)],
        'backends': ('ekf',),
    },
}


def check_from(backend, name):
    """Return the odometry (m) from which a run's estimate is checked."""
    return 0.0 if SCENARIOS[name]['start_heading'] is not None else CHECK_FROM[backend]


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
