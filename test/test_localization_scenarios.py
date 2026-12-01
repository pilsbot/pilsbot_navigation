# The localisation test's scenarios (localization_scenarios.py), without
# Gazebo: what each backend is tested on, and that every route can meet
# its checks.
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from localization_scenarios import BACKENDS, CHECK_FROM, MAX_STEERING, runs, \
    SCENARIOS  # noqa: E402, I100


def driven(route):
    return sum(phase[1] for phase in route if phase[0] == 'straight')


def spawn_heading_degrees(scenario):
    return math.degrees(float(scenario['spawn']['yaw']))


@pytest.mark.parametrize('backend', BACKENDS)
def test_each_backend_starts_unknown_at_0_90_and_180_deg(backend):
    # The ticket (pilsbot/pilsbot_navigation#9) and the spike: GTSAM flipped
    # the graph from an unknown start heading; g2o must hold from all three.
    headings = {round(spawn_heading_degrees(scenario)) for scenario in SCENARIOS.values()
                if backend in scenario['backends'] and scenario['start_heading'] is None}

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


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_an_unknown_heading_is_checked_from_25_m(name):
    # The heading initialiser resets the EKF after 20 m.
    scenario = SCENARIOS[name]
    if scenario['start_heading'] is None:
        assert scenario['check_from'] == CHECK_FROM == 25.0


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_a_route_starts_standing_and_drives_past_the_check(name):
    route = SCENARIOS[name]['route']

    assert route[0][0] == 'wait' and route[0][1] >= 5.0, 'the controllers activate after 5 s'
    assert driven(route) >= SCENARIOS[name]['check_from'] + 5.0


@pytest.mark.parametrize('name', list(SCENARIOS))
def test_turns_are_gentle(name):
    # pilsbot/pilsbot_simulation#22: sharper steering at 1 m/s runs away.
    for phase in SCENARIOS[name]['route']:
        assert phase[0] in ('wait', 'straight', 'turn')
        if phase[0] == 'turn':
            assert abs(phase[2]) <= MAX_STEERING


def test_all_runs_backend_by_backend():
    pairs = runs()

    assert pairs == [(backend, name) for backend in BACKENDS for name in SCENARIOS
                     if backend in SCENARIOS[name]['backends']]
    assert ('rtabmap', 'start_heading_90') not in pairs


def test_runs_narrowed_by_the_environment(monkeypatch):
    monkeypatch.setenv('PILSBOT_LOCALIZATION_BACKENDS', 'rtabmap')
    monkeypatch.setenv('PILSBOT_LOCALIZATION_SCENARIOS', 'unknown_heading_90, start_heading_90')

    assert runs() == [('rtabmap', 'unknown_heading_90')]


def test_an_unknown_name_in_the_environment_fails(monkeypatch):
    monkeypatch.setenv('PILSBOT_LOCALIZATION_BACKENDS', 'ukf')

    with pytest.raises(ValueError, match='ukf'):
        runs()
