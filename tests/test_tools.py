"""Tests for the Python tooling: scenario library, AI generator gate, quality gates.

Run: python3 -m pytest tests -q   (no ROS, no simulator, no API key needed)
"""
import copy
import shutil
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'src' / 'obstacle_guard_sim'))

import ai_scenario_gen as gen  # noqa: E402
import check_quality_gates as gates  # noqa: E402
from obstacle_guard_sim import scenario as sc_lib  # noqa: E402

SCEN = ROOT / 'src' / 'obstacle_guard_sim' / 'scenarios'
TEMPLATE = ROOT / 'src' / 'obstacle_guard_sim' / 'worlds' / 'guard_world.sdf.template'
ALL = sorted((SCEN / 'proposed').glob('*.yaml')) + sorted((SCEN / 'accepted').glob('*.yaml'))


@pytest.mark.parametrize('path', ALL, ids=lambda p: p.stem)
def test_every_scenario_file_is_valid_and_builds_a_world(path):
    sc = sc_lib.load(path)
    sdf = sc_lib.world_sdf(sc, TEMPLATE)
    assert '{{NOISE_STDDEV}}' not in sdf and '{{OBSTACLES}}' not in sdf
    assert sdf.count('<model name="obstacle_') == len(sc.get('obstacles') or [])


def test_validator_catches_common_mistakes():
    good = yaml.safe_load((SCEN / 'proposed' / 'sim01_box_in_field.yaml').read_text())
    assert sc_lib.validate(good) == []
    for mutate, needle in [
        (lambda s: s.pop('expect'), 'missing field: expect'),
        (lambda s: s['obstacles'][0].update(shape='sphere'), 'shape must be'),
        (lambda s: s['obstacles'][0].update(position=[100, 0, 0]), 'outside'),
        (lambda s: s.update(degradation={'rain': 1}), 'unknown degradation key'),
        (lambda s: s.update(events=[{'at_s': 99, 'set': {'freeze': True}}]), 'inside the run'),
        (lambda s: s['expect'].update(final_state='PANIC'), 'final_state'),
        (lambda s: s['expect'].update(final_stop='yes'), 'final_stop'),
    ]:
        bad = copy.deepcopy(good)
        mutate(bad)
        assert any(needle in e for e in sc_lib.validate(bad)), needle


def test_ai_gate_keeps_valid_and_rejects_bad_proposals():
    text = (ROOT / 'tests' / 'fixtures' / 'llm_response.json').read_text()
    good, bad = gen.gate(gen.extract_json_array(text), 'test')
    assert [s['id'] for s in good] == ['SIM-AI-01']
    assert good[0]['review'] == {'status': 'pending', 'origin': 'llm', 'reviewed_by': '', 'note': 'test'}
    reasons = {s['id']: errs for s, errs in bad}
    assert any('REQ-99' in e for e in reasons['SIM-AI-02'])
    assert any('shape' in e for e in reasons['SIM-AI-03'])


def test_ai_generator_offline_writes_only_to_proposed(tmp_path):
    fixture = ROOT / 'tests' / 'fixtures' / 'llm_response.json'
    assert gen.main(['--offline', str(fixture), '--out', str(tmp_path)]) == 0
    written = list(tmp_path.glob('*.yaml'))
    assert [p.name for p in written] == ['sim_ai_01.yaml']
    assert yaml.safe_load(written[0].read_text())['review']['status'] == 'pending'


def test_ai_generator_needs_model_env(monkeypatch):
    monkeypatch.delenv('ANTHROPIC_MODEL', raising=False)
    with pytest.raises(SystemExit):
        gen.main([])


def test_prompt_lists_existing_scenarios_and_requirements():
    prompt = gen.build_prompt(3)
    assert 'SIM-08' in prompt and 'REQ-08' in prompt and 'blind_sector_start_deg' in prompt


def test_quality_gates_pass_on_repo():
    probs, sim_ids = gates.scenario_problems()
    assert probs == []
    assert gates.traceability_problems(sim_ids) == []


def test_quality_gate_blocks_unsigned_accepted_scenario(tmp_path, monkeypatch):
    fake = tmp_path / 'scenarios'
    shutil.copytree(SCEN, fake)
    sc = yaml.safe_load((fake / 'proposed' / 'sim01_box_in_field.yaml').read_text())
    sc['review']['status'] = 'accepted'          # accepted but nobody signed it
    (fake / 'accepted' / 'sim01.yaml').write_text(yaml.safe_dump(sc))
    (fake / 'proposed' / 'sim01_box_in_field.yaml').unlink()
    monkeypatch.setattr(gates, 'SCEN', fake)
    probs, _ = gates.scenario_problems()
    assert any('accepted without reviewed_by' in p for p in probs)


def test_quality_gate_flags_untested_requirement(tmp_path, monkeypatch):
    docs = tmp_path / 'docs'
    docs.mkdir()
    reqs = yaml.safe_load((ROOT / 'docs' / 'requirements.yaml').read_text())
    reqs['requirements'].append({'id': 'REQ-42', 'goal': 'SG1', 'verify': ['UT'], 'text': 'new'})
    (docs / 'requirements.yaml').write_text(yaml.safe_dump(reqs))
    (docs / 'traceability.csv').write_text(
        (ROOT / 'docs' / 'traceability.csv').read_text() + 'REQ-01,UT99_DoesNotExist,UT,pass\n')
    monkeypatch.setattr(gates, 'ROOT', tmp_path)
    probs = gates.traceability_problems(set(f'SIM-{i:02d}' for i in range(1, 12)))
    assert 'requirement REQ-42 has no test in traceability.csv' in probs
    assert any('UT99_DoesNotExist' in p for p in probs)
