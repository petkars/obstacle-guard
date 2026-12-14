#!/usr/bin/env python3
"""Turn envelope_sweep CSV into one chart per axis: miss rate and false-stop rate.

On clear scenes, stops are split into "phantom obstacle" (state OBSTACLE: a
real false alarm) and "fault stop" (FAULT_DEGRADED / FAULT_BLOCKED: the guard
says it cannot trust or see its field, which is the required safe reaction
beyond the envelope). Older CSVs without blocked_fault still plot.

  ./build/obstacle_guard/envelope_sweep src/obstacle_guard/test/data 20 > envelope.csv
  python3 tools/plot_envelope.py envelope.csv docs/envelope.png
"""
import csv
import sys
from collections import defaultdict

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def main(src, dst):
    rows = list(csv.DictReader(open(src)))
    axes = list(dict.fromkeys(r['axis'] for r in rows))
    fig, plots = plt.subplots(2, (len(axes) + 1) // 2, figsize=(4.2 * ((len(axes) + 1) // 2), 7))
    for ax_name, plot in zip(axes, plots.flat):
        miss, fs, fault = (defaultdict(lambda: [0, 0]) for _ in range(3))
        for r in rows:
            if r['axis'] != ax_name:
                continue
            lvl, n = float(r['level']), int(r['trials'])
            if r['obstacle_in_field_true'] == '1':
                miss[lvl][0] += int(r['missed'])
                miss[lvl][1] += n
            else:
                faults = int(r['degraded_fault']) + int(r.get('blocked_fault') or 0)
                fs[lvl][0] += int(r['false_stop']) - faults
                fs[lvl][1] += n
                fault[lvl][0] += faults
                fault[lvl][1] += n
        for bucket, label, style in ((miss, 'missed obstacle (safety)', 'o-'),
                                     (fs, 'false stop, phantom obstacle', 's--'),
                                     (fault, 'stop with fault, clear path', 'x:')):
            xs = sorted(bucket)
            plot.plot(xs, [100 * bucket[x][0] / bucket[x][1] for x in xs], style, label=label)
        plot.set_title(ax_name)
        plot.set_ylim(-5, 105)
        plot.set_ylabel('% of runs')
        plot.grid(alpha=0.3)
    plots.flat[0].legend(loc='upper left', fontsize=8)
    fig.suptitle('obstacle_guard degradation envelope (synthetic scenes)')
    fig.tight_layout()
    fig.savefig(dst, dpi=120)
    print(f'wrote {dst}')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
