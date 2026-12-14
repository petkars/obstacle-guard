"""Scenario files: load, validate, and turn into a Gazebo world.

A scenario is simulator-agnostic YAML: obstacles, sensor degradation, timed
events, expectations. Gazebo is one backend (world_sdf below); an Isaac Sim
backend can consume the same files (see runner.IsaacSimBackend).
"""
from pathlib import Path

import yaml

ALLOWED_SHAPES = {'box', 'cylinder'}
DEGRADATION_KEYS = {
    'noise_stddev', 'dropout_prob', 'blind_sector_start_deg', 'blind_sector_end_deg',
    'clutter_points', 'clutter_max_range', 'max_range', 'nan_prob', 'latency_ms',
    'frame_drop_prob', 'freeze',
}
STATES = {'OK', 'OBSTACLE', 'FAULT_NO_INPUT', 'FAULT_STALE', 'FAULT_DEGRADED', 'FAULT_BLOCKED'}
WORLD_HALF_EXTENT_M = 25.0


def validate(sc):
    """Return a list of human-readable problems; empty list means valid."""
    errs = []
    for key in ('id', 'title', 'rationale', 'requirements', 'review', 'duration_s', 'expect'):
        if key not in sc:
            errs.append(f'missing field: {key}')
    if errs:
        return errs
    if not isinstance(sc['requirements'], list) or not sc['requirements']:
        errs.append('requirements must be a non-empty list')
    review = sc['review'] or {}
    if review.get('status') not in {'pending', 'accepted', 'rejected'}:
        errs.append('review.status must be pending, accepted or rejected')
    if review.get('origin') not in {'human', 'llm'}:
        errs.append('review.origin must be human or llm')
    if not 2.0 <= float(sc['duration_s']) <= 120.0:
        errs.append('duration_s must be between 2 and 120')
    for i, ob in enumerate(sc.get('obstacles') or []):
        if ob.get('shape') not in ALLOWED_SHAPES:
            errs.append(f'obstacle {i}: shape must be one of {sorted(ALLOWED_SHAPES)}')
        size, pos = ob.get('size'), ob.get('position')
        if not (isinstance(size, list) and len(size) == 3 and all(float(s) > 0 for s in size)):
            errs.append(f'obstacle {i}: size must be 3 positive numbers [x, y, z] (cylinder: [d, d, h])')
        if not (isinstance(pos, list) and len(pos) == 3):
            errs.append(f'obstacle {i}: position must be [x, y, z]')
        elif max(abs(float(pos[0])), abs(float(pos[1]))) > WORLD_HALF_EXTENT_M:
            errs.append(f'obstacle {i}: outside the {WORLD_HALF_EXTENT_M} m world')
    for key in (sc.get('degradation') or {}):
        if key not in DEGRADATION_KEYS:
            errs.append(f'unknown degradation key: {key}')
    for i, ev in enumerate(sc.get('events') or []):
        if not 0 <= float(ev.get('at_s', -1)) < float(sc['duration_s']):
            errs.append(f'event {i}: at_s must be inside the run')
        for key in (ev.get('set') or {}):
            if key not in DEGRADATION_KEYS:
                errs.append(f'event {i}: unknown key {key}')
    exp = sc['expect'] or {}
    if 'final_stop' not in exp or not isinstance(exp['final_stop'], bool):
        errs.append('expect.final_stop must be true or false')
    if 'final_state' in exp and exp['final_state'] not in STATES:
        errs.append(f'expect.final_state must be one of {sorted(STATES)}')
    if 'settle_s' in exp and float(exp['settle_s']) >= float(sc['duration_s']):
        errs.append('expect.settle_s must be shorter than the run')
    return errs


def load(path):
    with open(path) as f:
        sc = yaml.safe_load(f)
    errs = validate(sc)
    if errs:
        raise ValueError(f'{path}: ' + '; '.join(errs))
    return sc


def accepted_scenarios(directory):
    return sorted(p for p in Path(directory).glob('*.yaml')
                  if (yaml.safe_load(p.read_text()) or {}).get('review', {}).get('status') == 'accepted')


def _obstacle_sdf(i, ob):
    sx, sy, sz = (float(v) for v in ob['size'])
    x, y, z = (float(v) for v in ob['position'])
    if ob['shape'] == 'box':
        geom = f'<box><size>{sx} {sy} {sz}</size></box>'
    else:
        geom = f'<cylinder><radius>{sx / 2}</radius><length>{sz}</length></cylinder>'
    return f"""
    <model name="obstacle_{i}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual"><geometry>{geom}</geometry></visual>
      </link>
    </model>"""


def world_sdf(sc, template_path):
    template = Path(template_path).read_text()
    lidar = sc.get('lidar') or {}
    return (template
            .replace('{{NOISE_STDDEV}}', str(float(lidar.get('noise_stddev', 0.01))))
            .replace('{{OBSTACLES}}', ''.join(_obstacle_sdf(i, ob)
                                              for i, ob in enumerate(sc.get('obstacles') or []))))
