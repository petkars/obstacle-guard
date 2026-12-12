#!/usr/bin/env python3
"""CI quality gates that are about the test process, not the code.

  1. Every scenario file (accepted and proposed) is valid.
  2. Every ACCEPTED scenario was signed by a human reviewer.
  3. Every requirement in docs/requirements.yaml is covered by at least one
     test in docs/traceability.csv, and every test ID in that table exists
     somewhere in the test sources (so the table cannot drift from the code).

Exit code 1 with a readable list of problems if any gate fails.
"""
import csv
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'obstacle_guard_sim'))
from obstacle_guard_sim import scenario as sc_lib  # noqa: E402

SCEN = ROOT / 'src' / 'obstacle_guard_sim' / 'scenarios'
TEST_SOURCES = [*ROOT.glob('src/**/test/*.cpp'), *ROOT.glob('src/**/test/*.py')]


def known_ids():
    data = yaml.safe_load((ROOT / 'docs' / 'requirements.yaml').read_text())
    return {r['id'] for r in data['requirements']}, {h['id'] for h in data['hazards']}


def scenario_problems():
    probs, sim_ids = [], set()
    req_ids, haz_ids = known_ids()
    for sub in ('accepted', 'proposed'):
        for p in sorted((SCEN / sub).glob('*.yaml')):
            sc = yaml.safe_load(p.read_text()) or {}
            sim_ids.add(sc.get('id'))
            probs += [f'{sub}/{p.name}: {e}' for e in sc_lib.validate(sc)]
            probs += [f'{p.name}: unknown requirement {r}'
                      for r in sc.get('requirements') or [] if r not in req_ids]
            probs += [f'{p.name}: unknown hazard {h}'
                      for h in sc.get('hazards') or [] if h not in haz_ids]
            review = sc.get('review') or {}
            if sub == 'accepted':
                if review.get('status') != 'accepted':
                    probs.append(f'{p.name}: in accepted/ but review.status is {review.get("status")}')
                if not str(review.get('reviewed_by', '')).strip():
                    probs.append(f'{p.name}: accepted without reviewed_by')
            elif review.get('status') == 'accepted':
                probs.append(f'{p.name}: marked accepted but still in proposed/')
    return probs, sim_ids


def traceability_problems(sim_ids):
    probs = []
    reqs, _ = known_ids()
    covered = set()
    source_text = '\n'.join(p.read_text() for p in TEST_SOURCES)
    with open(ROOT / 'docs' / 'traceability.csv') as f:
        for row in csv.DictReader(f):
            req, test = row['requirement'].strip(), row['test_id'].strip()
            if req not in reqs:
                probs.append(f'traceability.csv: unknown requirement {req}')
            covered.add(req)
            if test.startswith('SIM-'):
                if test not in sim_ids:
                    probs.append(f'traceability.csv: {test} has no scenario file')
            elif not re.search(rf'\b{re.escape(test)}\b', source_text):
                probs.append(f'traceability.csv: {test} not found in any test source')
    probs += [f'requirement {r} has no test in traceability.csv' for r in sorted(reqs - covered)]
    return probs


def main():
    probs, sim_ids = scenario_problems()
    probs += traceability_problems(sim_ids)
    for p in probs:
        print(f'GATE FAIL  {p}')
    print(f'{len(probs)} problem(s)')
    return 1 if probs else 0


if __name__ == '__main__':
    sys.exit(main())
