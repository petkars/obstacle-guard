#!/usr/bin/env python3
"""AI-assisted test design: ask an LLM for edge-case scenarios, then gate them.

The LLM is a brainstorming partner, not an oracle. Everything it proposes:
  1. must parse and pass the same validator the simulator runner uses,
  2. must link to requirements and hazards that exist in docs/requirements.yaml,
  3. lands in scenarios/proposed/ with review.status = pending,
  4. only runs after a human moves it to scenarios/accepted/ and signs it
     (tools/check_quality_gates.py enforces this in CI).

What to measure (and say in the interview): how many proposals were accepted,
how many were wrong (bad geometry, wrong expected outcome), and whether any
found a real failure that the hand-written suite missed.

Usage:
  export ANTHROPIC_API_KEY=...            # or: ant auth login
  export ANTHROPIC_MODEL=<a current Claude model id>
  python3 tools/ai_scenario_gen.py --count 5
  python3 tools/ai_scenario_gen.py --offline tests/fixtures/llm_response.json   # no API call
"""
import argparse
import datetime as dt
import hashlib
import json
import os
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'obstacle_guard_sim'))
from obstacle_guard_sim import scenario as sc_lib  # noqa: E402

PROPOSED = ROOT / 'src' / 'obstacle_guard_sim' / 'scenarios' / 'proposed'
ACCEPTED = ROOT / 'src' / 'obstacle_guard_sim' / 'scenarios' / 'accepted'
REQS = ROOT / 'docs' / 'requirements.yaml'

PROMPT = """You are helping a robotics test engineer find gaps in a simulation test suite.

System under test: a ROS 2 node that turns a 16-beam LiDAR point cloud (sensor 1.0 m above
flat ground, 180 deg horizontal FOV, -15..+15 deg vertical) into a STOP/GO signal for a
slow ground robot. STOP when any obstacle point is inside a protective field
(0..3.0 m ahead, |y| <= 0.8 m). Any input fault (no data, stale data, >50% invalid points)
must also give STOP.

Requirements and hazards:
{requirements}

Existing scenarios (do not duplicate them):
{existing}

A fault injector can apply these degradations (and change them mid-run via events):
{degradation_keys}

Propose {count} NEW scenarios that are most likely to expose a real failure or an untested
requirement. Prefer combinations and boundaries over obvious cases. For each, the expected
result must follow from the requirements, not from guessing what the code does.

Return ONLY a JSON array. Each element:
{{"id": "SIM-AI-NN", "title": str, "rationale": str (why this could fail),
  "requirements": [REQ ids], "hazards": [H ids],
  "obstacles": [{{"shape": "box"|"cylinder", "size": [x,y,z], "position": [x,y,z]}}],
  "lidar": {{"noise_stddev": float}},
  "degradation": {{key: value}},
  "events": [{{"at_s": float, "set": {{key: value}}}}],
  "duration_s": float,
  "expect": {{"final_stop": bool, "final_state": optional state, "settle_s": float}}}}
Obstacle position z is the centre height above ground; positions are in metres in the
sensor's ground frame (x forward, y left)."""


def build_prompt(count):
    existing = []
    for d in (ACCEPTED, PROPOSED):
        for p in sorted(d.glob('*.yaml')):
            sc = yaml.safe_load(p.read_text())
            existing.append(f"- {sc['id']}: {sc['title']}")
    return PROMPT.format(
        requirements=REQS.read_text(),
        existing='\n'.join(existing) or '(none)',
        degradation_keys=', '.join(sorted(sc_lib.DEGRADATION_KEYS)),
        count=count,
    )


def call_llm(prompt, model):
    import anthropic  # imported lazily so --offline and tests need no SDK

    client = anthropic.Anthropic()
    response = client.messages.create(
        model=model,
        max_tokens=16000,
        messages=[{'role': 'user', 'content': prompt}],
    )
    if response.stop_reason == 'refusal':
        raise RuntimeError('model declined the request')
    return ''.join(b.text for b in response.content if b.type == 'text')


def extract_json_array(text):
    """Accept a bare array or one wrapped in a ```json fence."""
    m = re.search(r'\[.*\]', text, re.DOTALL)
    if not m:
        raise ValueError('no JSON array in model output')
    return json.loads(m.group(0))


def known_ids():
    data = yaml.safe_load(REQS.read_text())
    return {r['id'] for r in data['requirements']}, {h['id'] for h in data['hazards']}


def gate(proposals, origin_note):
    """Validate proposals; return (accepted_for_review, rejected_with_reasons)."""
    req_ids, haz_ids = known_ids()
    ok, bad = [], []
    for raw in proposals:
        sc = dict(raw)
        sc['review'] = {'status': 'pending', 'origin': 'llm', 'reviewed_by': '', 'note': origin_note}
        errs = sc_lib.validate(sc)
        errs += [f'unknown requirement {r}' for r in sc.get('requirements', []) if r not in req_ids]
        errs += [f'unknown hazard {h}' for h in sc.get('hazards', []) if h not in haz_ids]
        (bad if errs else ok).append((sc, errs))
    return [s for s, _ in ok], bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--count', type=int, default=5)
    ap.add_argument('--offline', type=Path, help='read the model response from this file instead of calling the API')
    ap.add_argument('--out', type=Path, default=PROPOSED)
    args = ap.parse_args(argv)

    prompt = build_prompt(args.count)
    if args.offline:
        text, model = args.offline.read_text(), 'offline-fixture'
    else:
        model = os.environ.get('ANTHROPIC_MODEL')
        if not model:
            sys.exit('set ANTHROPIC_MODEL to a current Claude model id')
        text = call_llm(prompt, model)

    note = (f'generated {dt.date.today().isoformat()} by {model}, '
            f'prompt sha256 {hashlib.sha256(prompt.encode()).hexdigest()[:12]}')
    good, bad = gate(extract_json_array(text), note)
    args.out.mkdir(parents=True, exist_ok=True)
    for sc in good:
        slug = re.sub(r'[^a-z0-9]+', '_', sc['id'].lower()).strip('_')
        (args.out / f'{slug}.yaml').write_text(yaml.safe_dump(sc, sort_keys=False))
        print(f"proposed  {sc['id']}: {sc['title']}")
    for sc, errs in bad:
        print(f"REJECTED  {sc.get('id', '?')}: {'; '.join(errs)}")
    print(f'\n{len(good)} written to {args.out} for human review, {len(bad)} rejected by the gate.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
