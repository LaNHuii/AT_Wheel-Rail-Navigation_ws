#!/usr/bin/python3
"""Compare displacement over equal durations on concrete without using model states."""
from pathlib import Path
import csv
import sys


def samples(path):
    with path.open() as f:
        rows=[r for r in csv.DictReader(f) if r['phase']=='enter/align' and r['tire_mean_x']]
    return rows


def compare(paths):
    runs=[samples(p) for p in paths]
    if any(len(run)<2 for run in runs):
        raise ValueError('each alignment must have at least two four-tire measurements')
    duration=min(float(run[-1]['sim_s'])-float(run[0]['sim_s']) for run in runs)
    print(f'Common observation window {duration:.2f} s from first alignment status sample')
    print('run  t0  t1  dx_centroid_mm  dx_map_mm  entry_change_mm  max_abs_centroid_mm')
    for p,run in zip(paths,runs):
        start=run[0]
        window=[r for r in run if float(r['sim_s'])-float(start['sim_s'])<=duration+.001]
        end=window[-1]
        def delta(row,key):
            return 1000*(float(row[key])-float(start[key]))
        print(p.stem,start['sim_s'],end['sim_s'],
              *(round(delta(end,k),1) for k in ('tire_mean_x','map_x','entry_m')),
              round(max(abs(delta(r,'tire_mean_x')) for r in window),1))
    print('Contact-patch centroids are a diagnostic proxy and move with steering angle.')


if __name__=='__main__':
    compare([Path(p) for p in sys.argv[1:]])
