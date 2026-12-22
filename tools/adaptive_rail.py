"""Read-only synchronized comparisons. Never publishes a motion command."""
import argparse
from collections import deque
from contextlib import closing
import csv
from pathlib import Path
import sqlite3

import numpy as np
from check_field_bags import detect_rail_geometry, field_config, level
from gyro_replay import cloud, compensate, read_imu


def choose_window(boundaries, end, ts, w, sufficient=False):
    """Prefer 3 frames. Extend only sparse evidence, shorten during rapid motion."""
    for n,budget in ((5,3.),(3,10.)):
        if n==5 and sufficient:
            continue
        lo = np.searchsorted(ts,boundaries[-n],side='right')-1
        hi = np.searchsorted(ts,end)
        if lo < 0 or hi >= len(ts) or hi <= lo:
            continue
        rates = np.linalg.norm(w[lo:hi+1],axis=1)
        dt = np.diff(ts[lo:hi+1])*1e-9
        if dt.max() <= .015 and (dt @ ((rates[1:]+rates[:-1])*.5)) <= np.deg2rad(budget):
            return n
    return 1


def support(r):
    """Check both rail hypotheses for longitudinal extent and distributed support."""
    if not r.detected:
        return False
    p = r.candidate_points[:,:2]
    c,s = np.cos(r.heading),np.sin(r.heading)
    u = p @ [c,s]
    v = p @ [-s,c] - r.lateral_error
    for y in (-.5*r.spacing,.5*r.spacing):
        side = u[np.abs(v-y) < .025]
        if len(side)<30 or np.ptp(side)<.7:
            return False
        # Disallow a pair of isolated clusters pretending to be a long line.
        if np.unique(np.floor(side/.15)).size < 5:
            return False
    return True


def replay(db,samples,out):
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        ts,w,_,frame = read_imu(c)
        ids = [row[0] for row in c.execute("SELECT id FROM messages WHERE topic_id="
               "(SELECT id FROM topics WHERE name='/livox/lidar') ORDER BY timestamp,id")]
        if len(ids)<5:
            raise ValueError("fewer than five scans")
        ends = (range(4,len(ids)) if not samples else
                np.unique(np.linspace(4,len(ids)-1,min(samples,len(ids)-4),dtype=int)))
        cache = deque(maxlen=5)
        cfg = field_config()
        for j in ends:
            for idx in range(max(j-4,cache[-1][0]+1 if cache else 0),j+1):
                cache.append((idx,*cloud(c,ids[idx],frame)))
            times = [t for _,_,t in cache]
            starts = np.array([t.min() for t in times])
            t = np.concatenate(times)
            prefix = [db.parent.name[:3],j]
            if (np.any(abs(np.diff(starts)-100_000_000)>15_000_000)
                    or not 480e6 < np.ptp(t) < 520e6):
                out.writerow(prefix+['scan_gap']+['']*8)
                continue
            try:
                aligned = compensate(np.vstack([p for _,p,_ in cache]),t,ts,w)
            except ValueError as exc:
                if str(exc) not in ('gap','uncovered'):
                    raise
                out.writerow(prefix+[str(exc)]+['']*8)
                continue
            r = {}
            for k in (1,3,5):
                points = aligned[-sum(len(a) for a in times[-k:]):]
                r[k] = detect_rail_geometry(level(points),cfg)
            # A blocked detection is never retried on a different window to clear it.
            n = choose_window(starts,t.max(),ts,w,support(r[3]))
            if r[3].detected and r[3].blocked:
                n = 3
            for policy,k in [('fixed1',1),('fixed3',3),('fixed5',5),('adaptive',n)]:
                result = r[k]
                ok = support(result)
                out.writerow(prefix+['ok',policy,k,int(result.detected),int(ok)]+(
                    [int(result.blocked),result.spacing,result.lateral_error,result.heading]
                    if result.detected else ['']*4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--samples',type=int,default=25,help='0 = all sliding windows')
    parser.add_argument('--codes',nargs='+')
    args = parser.parse_args()
    dbs = sorted(p for p in args.bags.glob('E*/*.db3')
                 if not args.codes or p.parent.name[:3] in args.codes)
    if not dbs or args.samples<0 or (args.codes and set(args.codes)!={p.parent.name[:3] for p in dbs}):
        parser.error('check bag codes or sample count')
    with args.output.open('x',newline='') as f:
        out = csv.writer(f)
        out.writerow('bag end_index status policy frames detected supported blocked spacing_m lateral_m heading_rad'.split())
        for db in dbs:
            replay(db,args.samples,out)
            f.flush()


if __name__=='__main__':
    main()
