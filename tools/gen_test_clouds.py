#!/usr/bin/env python3
"""Generate deterministic synthetic LiDAR clouds for golden regression tests.

Sensor frame: x forward, y left, z up; sensor 1.0 m above flat ground (z = -1).
Each case writes:
  <case>.xyz    points, one "x y z" per line
  <case>.truth  ground truth from the scene definition (not from the detector):
                nearest_true <metres or inf>, in_field_true <0|1>

Usage: python3 tools/gen_test_clouds.py src/obstacle_guard/test/data
Re-running with the same seed gives byte-identical files.
"""
import math
import random
import sys
from pathlib import Path

SEED = 1234
FIELD_LENGTH = 3.0
FIELD_HALF_WIDTH = 0.8
GROUND_Z = -1.0


def ground(rng, noise, x_max=10.0, y_half=4.0, step=0.1):
    pts = []
    nx, ny = int(x_max / step), int(2 * y_half / step)
    for i in range(nx + 1):
        for j in range(ny + 1):
            pts.append((i * step, -y_half + j * step, GROUND_Z + rng.gauss(0.0, noise)))
    return pts


def box_surface(rng, noise, x0, x1, y0, y1, z0, z1, step=0.05):
    """Sample the six faces of an axis-aligned box."""
    pts = []

    def frange(a, b):
        n = max(1, int(round((b - a) / step)))
        return [a + k * (b - a) / n for k in range(n + 1)]

    for y in frange(y0, y1):
        for z in frange(z0, z1):
            pts.append((x0, y, z))
            pts.append((x1, y, z))
    for x in frange(x0, x1):
        for z in frange(z0, z1):
            pts.append((x, y0, z))
            pts.append((x, y1, z))
    for x in frange(x0, x1):
        for y in frange(y0, y1):
            pts.append((x, y, z1))
    return [(x + rng.gauss(0, noise), y + rng.gauss(0, noise), z + rng.gauss(0, noise))
            for x, y, z in pts]


def box_truth(x0, x1, y0, y1):
    """Nearest xy distance from origin to the box footprint, and field overlap."""
    cx = min(max(0.0, x0), x1)
    cy = min(max(0.0, y0), y1)
    nearest = math.hypot(cx, cy)
    overlaps = x0 <= FIELD_LENGTH and x1 >= 0.0 and y0 <= FIELD_HALF_WIDTH and y1 >= -FIELD_HALF_WIDTH
    return nearest, overlaps


def make_cases():
    cases = {}
    z0, z1 = GROUND_Z, 0.0

    def scene(name, boxes, noise=0.01, nan_fraction=0.0):
        rng = random.Random(f'{SEED}-{name}')
        pts = ground(rng, noise)
        nearest, in_field = math.inf, False
        for b in boxes:
            pts += box_surface(rng, noise, *b, z0, z1)
            d, f = box_truth(*b)
            nearest, in_field = min(nearest, d), in_field or f
        if nan_fraction > 0:
            n_nan = int(len(pts) * nan_fraction)
            for k in rng.sample(range(len(pts)), n_nan):
                pts[k] = (math.nan, math.nan, math.nan)
        cases[name] = (pts, nearest, in_field)

    scene('near_box', [(2.0, 2.5, -0.3, 0.3)])
    scene('far_box', [(8.0, 8.5, -0.3, 0.3)])
    scene('side_box', [(2.0, 2.5, 1.5, 2.0)])
    scene('empty_ground', [])
    scene('two_boxes', [(5.0, 5.4, -1.0, -0.6), (2.6, 3.0, 0.4, 0.9)])
    scene('noisy_near_box', [(2.0, 2.5, -0.3, 0.3)], noise=0.03)
    scene('nan_30pct_near_box', [(2.0, 2.5, -0.3, 0.3)], nan_fraction=0.3)
    return cases


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'src/obstacle_guard/test/data')
    out.mkdir(parents=True, exist_ok=True)
    for name, (pts, nearest, in_field) in make_cases().items():
        with open(out / f'{name}.xyz', 'w') as f:
            f.write(f'# synthetic case {name}, seed {SEED}\n')
            for x, y, z in pts:
                f.write('nan nan nan\n' if math.isnan(x) else f'{x:.4f} {y:.4f} {z:.4f}\n')
        with open(out / f'{name}.truth', 'w') as f:
            f.write(f'nearest_true {"inf" if math.isinf(nearest) else f"{nearest:.4f}"}\n')
            f.write(f'in_field_true {int(in_field)}\n')
        print(f'{name}: {len(pts)} points, nearest_true={nearest:.3f}, in_field={in_field}')


if __name__ == '__main__':
    main()
