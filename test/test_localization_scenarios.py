# The localisation test's scenarios (localization_scenarios.py), without
# Gazebo: what each backend is tested on, that every route can meet its
# checks, and that every route stays on citysim_block's streets.
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from localization_scenarios import AGREEMENT_FROM, AGREEMENT_HEADING, AGREEMENT_POSITION, \
    AGREEMENT_SPAN, BACKENDS, check_from, CHECK_FROM, checked_while_standing, coverage, \
    datum, DRIVEN_TURNS, FILTERED_MAX_GAP, FILTERED_MIN_RATE, FIX_MAX_GAP, FIX_NEAR_ANTENNA, \
    free_area_margin, gnss_level, GNSS_LEVEL_HEADING, \
    GNSS_LEVEL_MARGIN_M, HEADING_INITIALISER_DISTANCE, in_free_area, LONG_STANDING, \
    MIN_TRACK, over_stretch, PARKED_CAR, phase_speed, PLANNING_MARGIN, ROBOT_RADIUS, \
    route_path, runs, SCENARIOS, STREETS, turns, WHEELBASE  # noqa: E402, I100


def driven(name):
    """Return the metres of odometry a route drives (kinematic model)."""
    return route_path(name)[-1][3]


def spawn_heading_degrees(scenario):
    return math.degrees(float(scenario['spawn']['yaw']))


def unknown_heading(backend):
    return [name for name, scenario in SCENARIOS.items()
            if backend in scenario['backends'] and scenario['start_heading'] is None]


@pytest.mark.parametrize('backend', BACKENDS)
def test_each_backend_starts_unknown_at_0_90_and_180_deg(backend):
    # The ticket (pilsbot/pilsbot_navigation#9) and the spike: GTSAM flipped
    # the graph from an unknown start heading; g2o must hold from all three.
    headings = {round(spawn_heading_degrees(SCENARIOS[name])) for name in unknown_heading(backend)}

    assert {0, 90, 180} <= headings


def test_the_ekf_is_tested_with_a_known_start_heading():
    known = [name for name, scenario in SCENARIOS.items()
             if 'ekf' in scenario['backends'] and scenario['start_heading'] is not None]

    assert known


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_a_scenario_names_known_backends(name):
    backends = SCENARIOS[name]['backends']

    assert backends
    assert set(backends) <= set(BACKENDS)


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_start_heading_only_under_ekf(name):
    # localization.launch.py refuses start_heading with backend:=rtabmap.
    scenario = SCENARIOS[name]
    if scenario['start_heading'] is not None:
        assert scenario['backends'] == ('ekf',)


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_a_start_heading_is_the_spawn_heading(name):
    scenario = SCENARIOS[name]
    if scenario['start_heading'] is not None:
        assert float(scenario['start_heading']) == pytest.approx(spawn_heading_degrees(scenario))


@pytest.mark.parametrize('name', [name for name, scenario in SCENARIOS.items()
                                  if scenario['start_heading'] is not None])
def test_rtabmap_runs_the_unknown_heading_twin_of_a_start_heading_scenario(name):
    # rtabmap takes no start_heading. The closest it comes: the same spawn
    # point and route with an unknown heading, its standing phase checked
    # from where rtabmap_map is placed (no estimate before), its estimate
    # from 20 m on.
    scenario = SCENARIOS[name]
    twin = scenario['rtabmap_equivalent']

    assert twin in SCENARIOS
    assert SCENARIOS[twin]['start_heading'] is None
    assert 'rtabmap' in SCENARIOS[twin]['backends']
    assert SCENARIOS[twin]['spawn'] == scenario['spawn']
    assert SCENARIOS[twin]['route'] == scenario['route']
    assert datum(twin) == datum(name)


@pytest.mark.parametrize('name', [name for name, scenario in SCENARIOS.items()
                                  if scenario['start_heading'] is None])
def test_only_start_heading_scenarios_name_an_equivalent(name):
    assert 'rtabmap_equivalent' not in SCENARIOS[name]


def scenario_runs():
    return [(backend, name) for name, scenario in SCENARIOS.items()
            for backend in scenario['backends']]


def test_the_ekf_is_checked_from_25_m_with_an_unknown_heading():
    # The heading initialiser resets the EKF after 20 m.
    assert CHECK_FROM['ekf'] == 25.0
    assert HEADING_INITIALISER_DISTANCE == 20.0
    for name in unknown_heading('ekf'):
        assert check_from('ekf', name) == 25.0
        assert not checked_while_standing('ekf', name)


def test_rtabmap_is_checked_from_20_m():
    # 15 deg off until 18 m in one of eight runs; 5.3 deg at worst from 20 m.
    assert CHECK_FROM['rtabmap'] == 20.0
    for name, scenario in SCENARIOS.items():
        if 'rtabmap' in scenario['backends']:
            assert check_from('rtabmap', name) == 20.0
            assert not checked_while_standing('rtabmap', name)


def test_rtabmap_is_checked_well_after_its_map_frame_can_be_placed():
    # No estimate before rtabmap's fixes span MIN_TRACK; the test also
    # fails a run without an estimate at its check_from.
    assert CHECK_FROM['rtabmap'] >= 2 * MIN_TRACK


def test_a_known_start_heading_is_checked_from_the_first_estimate():
    # Standing included: from the EKF's first GNSS position on, before the
    # robot drives (pilsbot/pilsbot_navigation#12).
    for name, scenario in SCENARIOS.items():
        if scenario['start_heading'] is not None:
            assert all(check_from(backend, name) == 0.0 for backend in scenario['backends'])
            assert all(checked_while_standing(backend, name)
                       for backend in scenario['backends'])


def test_the_backends_are_compared_where_both_are_checked():
    assert AGREEMENT_FROM >= max(CHECK_FROM.values())


@pytest.mark.parametrize('backend, name', scenario_runs())
def test_a_route_starts_standing_and_drives_past_the_check(backend, name):
    route = SCENARIOS[name]['route']

    assert route[0][0] == 'wait' and route[0][1] >= 5.0, 'the controllers activate after 5 s'
    assert all(phase[0] != 'wait' for phase in route[1:]), 'standing only at the start'
    assert driven(name) >= check_from(backend, name) + 5.0
    if backend == 'rtabmap':
        # Compared with the EKF beside it from AGREEMENT_FROM (or its reset).
        assert driven(name) >= AGREEMENT_FROM + AGREEMENT_SPAN


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_phases_are_known(name):
    for phase in SCENARIOS[name]['route']:
        assert phase[0] in ('wait', 'straight', 'turn')
        assert len(phase) == {'wait': 2, 'straight': 3, 'turn': 4}[phase[0]], phase
        if phase[0] != 'wait':
            assert phase_speed(phase) > 0.0


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_turns_are_ones_the_sims_route_checks_drive(name):
    # pilsbot/pilsbot_simulation#22 is fixed: pilsbot_simulation's route
    # checks drive these steering angles at these speeds without a runaway.
    for phase in turns(name):
        assert (abs(phase[2]), phase_speed(phase)) in DRIVEN_TURNS, phase


@pytest.mark.parametrize('backend', BACKENDS)
def test_each_backend_drives_left_and_right_turns_gentle_and_sharp(backend):
    # pilsbot/pilsbot_navigation#12: steering changes while moving, left and
    # right, the spike's gentle -0.111 rad turn and a sharper one, with an
    # unknown start heading under every backend. Negative steering turns
    # left (acker_diff_core.cpp).
    driven_turns = [phase for name in unknown_heading(backend) for phase in turns(name)
                    if abs(phase[1]) >= 80]

    assert any(phase[2] < 0 for phase in driven_turns), 'no left turn'
    assert any(phase[2] > 0 for phase in driven_turns), 'no right turn'
    assert any(phase[2] == pytest.approx(-0.111) for phase in driven_turns), 'no spike turn'
    assert any(abs(phase[2]) >= 0.3 for phase in driven_turns), 'no sharper turn'


def turning_routes():
    return [name for name in SCENARIOS if turns(name)]


@pytest.mark.parametrize('name', turning_routes())
def test_a_turn_starts_and_ends_at_speed(name):
    # The steering changes while moving: a straight before and after it.
    route = SCENARIOS[name]['route']
    for index, phase in enumerate(route):
        if phase[0] == 'turn':
            assert route[index - 1][0] in ('straight', 'turn')
            assert index + 1 < len(route) and route[index + 1][0] in ('straight', 'turn')


@pytest.mark.parametrize('name', turning_routes())
def test_the_heading_initialisers_fit_spans_the_turn(name):
    # The initialiser fits after HEADING_INITIALISER_DISTANCE of odometry:
    # the turn starts before that, so the fit runs across it.
    path = route_path(name)
    start = next(point for point in path if point[3] >= 1.0)
    at_fit = next(point for point in path if point[3] >= HEADING_INITIALISER_DISTANCE)
    turned = abs(math.atan2(math.sin(at_fit[2] - start[2]), math.cos(at_fit[2] - start[2])))

    assert turned >= math.radians(30.0)


@pytest.mark.parametrize('name', [name for name in turning_routes()
                                  if SCENARIOS[name]['start_heading'] is None])
def test_a_turning_route_runs_under_both_backends_and_with_start_heading(name):
    assert SCENARIOS[name]['backends'] == BACKENDS
    assert any(scenario.get('rtabmap_equivalent') == name for scenario in SCENARIOS.values())


@pytest.mark.parametrize('backend', BACKENDS)
def test_each_backend_stands_long_before_an_unknown_heading_route(backend):
    # The bug fixed in PR #11's review: fixes taken while standing biased
    # the initialiser's fit. At least LONG_STANDING after the controllers
    # are active (the route starts once /odom is published).
    assert LONG_STANDING >= 60.0
    assert any(SCENARIOS[name]['route'][0][1] >= LONG_STANDING
               for name in unknown_heading(backend))


@pytest.mark.parametrize('backend', BACKENDS)
def test_each_backend_runs_datum_first_fix(backend):
    # localization.launch.py takes datum:=first_fix under both backends.
    first_fix = [name for name, scenario in SCENARIOS.items()
                 if backend in scenario['backends'] and datum(name) == 'first_fix']

    assert first_fix
    for name in first_fix:
        # Far enough from the site origin that a map at the site origin
        # would fail the position check.
        spawn = SCENARIOS[name]['spawn']
        assert math.hypot(float(spawn['x']), float(spawn['y'])) > 2 * FIX_NEAR_ANTENNA


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_datum_is_site_or_first_fix(name):
    assert datum(name) in ('site', 'first_fix')


# --- GNSS-level (M8) tolerances -----------------------------------------------------
# Q51 (spec pilsbot/pilsbot_vscode_ws#41, 2026-12-02): the position check is
# relative to the receiver. Street level is milestone 4 (#50).


def test_the_gnss_level_margin_is_1_m_and_the_heading_limit_10_deg():
    assert GNSS_LEVEL_MARGIN_M == 1.0
    assert GNSS_LEVEL_HEADING == pytest.approx(math.radians(10.0))


def test_the_position_limit_is_the_worst_gnss_error_plus_the_margin():
    level = gnss_level(2.0, 0.0, [2.5, 5.6, 3.1])

    assert level.limit == pytest.approx(5.6 + GNSS_LEVEL_MARGIN_M)
    assert level.gnss_worst == pytest.approx(5.6)
    assert level.gnss_mean == pytest.approx((2.5 + 5.6 + 3.1) / 3)
    assert level.fixes == 3


def test_an_estimate_at_the_limit_passes_and_beyond_it_fails():
    assert gnss_level(4.0, 0.0, [3.0]).position_ok
    assert not gnss_level(4.01, 0.0, [3.0]).position_ok


def test_an_estimate_following_a_drifting_receiver_passes():
    # rtabmap/long_standing before Q51: 6.93 m with the receiver up to
    # 6.03 m off over the same stretch; the fixed 6 m failed it.
    assert gnss_level(6.93, 0.0, [5.0, 5.8, 6.03]).position_ok


def test_an_estimate_much_worse_than_the_receiver_fails():
    # The receiver within 1.7 m: an estimate 3 m off is not GNSS level.
    assert not gnss_level(3.0, 0.0, [0.9, 1.7, 1.2]).position_ok


def test_the_heading_limit_stays_10_deg():
    assert gnss_level(0.0, math.radians(10.0), [1.0]).heading_ok
    assert not gnss_level(0.0, math.radians(10.1), [1.0]).heading_ok


def test_it_passes_only_when_position_and_heading_pass():
    assert gnss_level(1.0, math.radians(5.0), [1.0]).passed
    assert not gnss_level(3.0, math.radians(5.0), [1.0]).passed
    assert not gnss_level(1.0, math.radians(11.0), [1.0]).passed


def test_the_description_names_the_estimate_the_receiver_the_limit_and_the_heading():
    text = gnss_level(6.93, math.radians(11.1), [5.0, 6.2]).describe()

    for part in ('6.93 m', 'GNSS', '6.20 m', '5.60 m', '7.20 m', '11.1 deg', '10.0 deg',
                 '2 fixes'):
        assert part in text, part


@pytest.mark.parametrize('errors', [[], [math.nan], [-0.1], [1.0, math.inf]])
def test_no_limit_without_valid_gnss_errors(errors):
    with pytest.raises(ValueError):
        gnss_level(1.0, 0.0, errors)


def test_the_stretch_takes_the_entries_stamped_within_it():
    timed = [(9.9, 'before'), (10.0, 'first'), (12.5, 'inside'), (20.0, 'last'),
             (20.1, 'after')]

    assert over_stretch(timed, 10.0, 20.0) == ['first', 'inside', 'last']


# --- Coverage of the checked stretch ------------------------------------------------
# /gps/filtered and /fix must be compared over the whole stretch, not only
# where ground truth was still at hand (pilsbot/pilsbot_navigation#12, review
# of PR #18): the largest gap without a compared stamp, the edges included.


def test_an_evenly_covered_stretch_has_its_period_as_largest_gap():
    stamps = [10.0 + 0.1 * index for index in range(101)]

    covered = coverage(stamps, 10.0, 20.0)

    assert covered.count == 101
    assert covered.largest_gap == pytest.approx(0.1)
    assert covered.rate == pytest.approx(10.1)


def test_a_stretch_compared_only_from_later_on_has_its_start_as_a_gap():
    # As /gps/filtered under start_heading before the fix: ground truth
    # looked up after the drive, the standing phase silently left out.
    stamps = [12.0 + 0.1 * index for index in range(81)]

    assert coverage(stamps, 10.0, 20.0).largest_gap == pytest.approx(2.0)


def test_a_stretch_compared_only_up_to_earlier_has_its_end_as_a_gap():
    stamps = [10.0 + 0.1 * index for index in range(51)]

    assert coverage(stamps, 10.0, 20.0).largest_gap == pytest.approx(5.0)


def test_a_hole_in_the_middle_is_the_largest_gap():
    stamps = [10.0, 10.5, 11.0, 14.0, 14.5, 15.0]

    assert coverage(stamps, 10.0, 15.0).largest_gap == pytest.approx(3.0)


def test_stamps_outside_the_stretch_do_not_cover_it_and_order_does_not_matter():
    stamps = [9.0, 25.0, 15.0, 11.0, 19.0]

    covered = coverage(stamps, 10.0, 20.0)

    assert covered.count == 3
    assert covered.largest_gap == pytest.approx(4.0)


def test_nothing_compared_leaves_the_whole_stretch_a_gap():
    covered = coverage([], 10.0, 20.0)

    assert covered.count == 0
    assert covered.largest_gap == pytest.approx(10.0)
    assert covered.rate == 0.0


def test_coverage_limits_hold_the_navsat_and_relay_rates():
    # navsat_transform publishes /gps/filtered at 30 Hz, the relay /fix at
    # 1 Hz (config/localization.yaml, pilsbot_simulation's relay).
    assert FILTERED_MAX_GAP <= 0.5
    assert FILTERED_MIN_RATE >= 15.0
    assert 1.0 < FIX_MAX_GAP <= 2.5


def test_the_agreement_check_is_unchanged():
    # rtabmap against the reference EKF beside it: absolute, not GNSS level.
    assert AGREEMENT_POSITION == 3.0
    assert AGREEMENT_HEADING == pytest.approx(math.radians(12.0))


# --- The routes on citysim_block's streets -------------------------------------------


def test_the_kinematic_model_drives_the_spikes_left_turn_onto_the_north_south_street():
    # The spike's block route: 15.8 m east from the spawn point, a 90 deg
    # left turn at -0.111 rad (radius WHEELBASE / tan(0.111), about 6 m),
    # then north on the north-south street at x = -13.2.
    assert WHEELBASE == pytest.approx(0.67)
    path = route_path('turn_left_gentle')
    after_turn = next(point for point in path if point[3] >= 15.8 + 6.0 * math.pi / 2)

    assert after_turn[0] == pytest.approx(-13.2, abs=0.2)
    assert after_turn[1] == pytest.approx(-1.8 + 6.0, abs=0.2)
    assert math.degrees(path[-1][2]) == pytest.approx(90.0, abs=2.0)


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_the_route_stays_on_the_streets(name):
    # Planned with the kinematic model; the localisation test checks the
    # ground truth against the free area itself.
    worst = min(route_path(name), key=lambda point: free_area_margin(point[0], point[1]))

    assert free_area_margin(worst[0], worst[1]) >= PLANNING_MARGIN, \
        f'base_footprint at ({worst[0]:.2f}, {worst[1]:.2f}) after {worst[3]:.1f} m'


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_the_route_ends_heading_along_its_street(name):
    yaw = math.degrees(route_path(name)[-1][2])

    assert min(abs((yaw - axis + 180.0) % 360.0 - 180.0) for axis in (0, 90, 180, 270)) <= 3.0


def test_the_free_area():
    assert ROBOT_RADIUS == 1.05
    assert in_free_area(-35.0, -1.8)
    assert in_free_area(-13.2, 20.0)
    assert not in_free_area(-35.0, -3.0), 'too close to the southern sidewalk'
    assert not in_free_area(-10.0, 10.0), 'a sidewalk'
    assert not in_free_area(-13.2, -27.0), 'the parked car'
    assert free_area_margin(-15.0, 0.0) == pytest.approx(3.7 - ROBOT_RADIUS)


def citysim_block_world():
    try:
        share = get_package_share_directory('citysim')
    except PackageNotFoundError:
        pytest.skip('citysim is not installed')
    return ElementTree.parse(Path(share) / 'worlds' / 'simple_city_block.sdf').getroot() \
        .find('world')


def test_the_streets_are_between_citysim_blocks_sidewalks():
    # No sidewalk reaches into a street, and each street's long sides are
    # sidewalk edges: the main road's at y = +-3.7, the north-south
    # street's at x = -18.7 and -11.3.
    sidewalks = []
    for model in citysim_block_world().findall('model'):
        points = [tuple(float(value) for value in point.text.split())
                  for point in model.iter('point')]
        if model.get('name').startswith('sidewalk') and points:
            xs, ys = [p[0] for p in points], [p[1] for p in points]
            sidewalks.append((min(xs), max(xs), min(ys), max(ys)))
    assert sidewalks
    for x0, x1, y0, y1 in STREETS:
        for s in sidewalks:
            overlap = min(x1, s[1]) - max(x0, s[0]), min(y1, s[3]) - max(y0, s[2])
            assert min(overlap) <= 1e-6, f'sidewalk {s} reaches into the street {x0, x1, y0, y1}'
        if x1 - x0 > y1 - y0:
            assert any(abs(s[3] - y0) < 1e-6 for s in sidewalks)
            assert any(abs(s[2] - y1) < 1e-6 for s in sidewalks)
        else:
            assert any(abs(s[1] - x0) < 1e-6 for s in sidewalks)
            assert any(abs(s[0] - x1) < 1e-6 for s in sidewalks)


def test_no_object_of_citysim_block_stands_in_the_streets():
    # Street furniture stands on the sidewalks' edges (telephone poles, stop
    # lights) or beyond; the free area keeps the robot ROBOT_RADIUS away from
    # the edges. One car is parked in the north-south street south of the
    # crossing: the free area ends before it (PARKED_CAR, its mesh's extent).
    world = citysim_block_world()
    for include in world.findall('include'):
        name = include.find('name').text
        x, y = (float(value) for value in include.find('pose').text.split()[:2])
        if name.startswith(('city_terrain', 'ocean')):
            continue
        if name == PARKED_CAR['name']:
            assert (x, y) == pytest.approx(PARKED_CAR['position'], abs=0.01)
            continue
        for x0, x1, y0, y1 in STREETS:
            assert not (x0 < x < x1 and y0 < y < y1), f'{name} at ({x}, {y}) in the street'
    x0, x1, y0, y1 = PARKED_CAR['extent']
    for street in STREETS:
        assert y1 <= street[2] or not (street[0] < x1 and x0 < street[1]), \
            'the free area reaches the parked car'


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_routes_with_a_check_from_the_first_estimate_stand_long_enough_for_one(name):
    # The EKF's first GNSS position comes within a few seconds of /odom.
    route = SCENARIOS[name]['route']
    if SCENARIOS[name]['start_heading'] is not None:
        assert route[0][1] >= 10.0


# --- Which runs ---------------------------------------------------------------------


def test_all_runs_backend_by_backend():
    pairs = runs()

    assert pairs == [(backend, name) for backend in BACKENDS for name in SCENARIOS
                     if backend in SCENARIOS[name]['backends']]
    assert ('rtabmap', 'start_heading_90') not in pairs


def test_runs_narrowed_by_the_environment(monkeypatch):
    monkeypatch.setenv('PILSBOT_LOCALIZATION_BACKENDS', 'rtabmap')
    monkeypatch.setenv('PILSBOT_LOCALIZATION_SCENARIOS', 'unknown_heading_90, start_heading_90')

    assert runs() == [('rtabmap', 'unknown_heading_90')]


def test_one_backend_runs_all_its_scenarios(monkeypatch):
    monkeypatch.setenv('PILSBOT_LOCALIZATION_BACKENDS', 'ekf')

    assert runs() == [('ekf', name) for name in SCENARIOS if 'ekf' in SCENARIOS[name]['backends']]


def test_an_unknown_name_in_the_environment_fails(monkeypatch):
    monkeypatch.setenv('PILSBOT_LOCALIZATION_BACKENDS', 'ukf')

    with pytest.raises(ValueError, match='ukf'):
        runs()
