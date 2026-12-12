"""SIM-xx: simulator scenario tests (Gazebo Harmonic, headless).

Skipped unless RUN_SIM_TESTS=1, because they need Gazebo with rendering and
take ~15 s per scenario. Only scenarios with review.status == accepted run;
LLM-proposed ones sit in scenarios/proposed/ until a human reviews them.

  source install/setup.bash
  RUN_SIM_TESTS=1 python3 -m pytest src/obstacle_guard_sim/test -v --junitxml=sim-results.xml
"""
import os
from pathlib import Path

import pytest

if os.environ.get('RUN_SIM_TESTS') != '1':
    pytest.skip('set RUN_SIM_TESTS=1 to run simulator tests', allow_module_level=True)

import rclpy  # noqa: E402

from obstacle_guard_sim import runner, scenario as sc_lib  # noqa: E402

PKG = Path(__file__).resolve().parents[1]
SCENARIOS = sc_lib.accepted_scenarios(PKG / 'scenarios' / 'accepted')
TEMPLATE = PKG / 'worlds' / 'guard_world.sdf.template'


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.mark.parametrize('path', SCENARIOS, ids=[p.stem for p in SCENARIOS])
def test_scenario(path):
    scenario = sc_lib.load(path)
    result = runner.run_scenario(scenario, runner.GazeboBackend(TEMPLATE))
    failures = runner.evaluate(scenario, result)
    if scenario.get('known_issue'):
        pytest.xfail(f"{scenario['known_issue']}: {failures}")
    assert not failures, f"{scenario['id']} {scenario['title']}: " + '; '.join(failures)
