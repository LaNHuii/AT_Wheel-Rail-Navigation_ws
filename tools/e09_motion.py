"""Estimate E09 inter-scan motion without E05 map information. Offline only."""
import argparse
from contextlib import closing
import csv
from pathlib import Path
import sqlite3
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from cross_session import Native, scan_stream, level_rotation, overlap
from gyro_replay import read_imu, compensate


def matrix(r,t):
    m = np.eye(4)
    m[:3,:3],m[:3,3] = r,t
    return m


def gyro_rotation(start,end,ts,w):
    if not 0 < end-start <= 500_000_000:
        raise ValueError('invalid scan interval')
    # Rows are the previous basis expressed in the current frame.
    return compensate(np.vstack((np.eye(3),np.zeros(3))),
                      np.array([start]*3+[end]),ts,w)[:3]


def indices(n):
    anchors = np.unique(np.linspace(6,n-3,12,dtype=int))
    return sorted(set(range(6,n-2,3)).union(anchors))


def estimate(bags,out):
    db, = bags.glob('E09_*/*.db3')
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        ts,w,_,_ = read_imu(c)
    api = Native()
    pose = np.eye(4)
    prev = None
    velocity = np.zeros(3)
    writer = csv.writer(out)
    writer.writerow(['index','end_ns','overlap','gyro_error_deg','step_m']+
                    [f'm{i}{j}' for i in range(3) for j in range(4)])
    for idx,end,p,g in scan_stream(bags,'E09',indices):
        level = level_rotation(g)
        order = np.random.default_rng(idx).permutation(len(p))
        if prev is None:
            pose[:3,:3] = level
            score,angle,length = 1.,0.,0.
        else:
            dt = (end-last)*1e-9
            r = gyro_rotation(last,end,ts,w)
            t = velocity*dt
            fit = p[order[:min(2000,len(p)//2)]]
            result = api.refine(fit@r.T+t,prev)
            if result is None:
                raise ValueError(f'no convergence at {idx}')
            dr,dt_corr = result
            angle = np.rad2deg(Rotation.from_matrix(dr).magnitude())
            r,t = dr@r,dr@t+dt_corr
            score = overlap(cKDTree(prev),p[order[-min(1500,len(p)//2):]],r,t)
            length = np.linalg.norm(t)
            if not (score>=.5 and angle<8 and length<1.):
                raise ValueError(f'poor link {idx}: {score}, {angle}, {length}')
            pose = pose@matrix(r,t)
            velocity = r.T@t/dt
        writer.writerow([idx,end,score,angle,length,*(pose@matrix(level.T,[0]*3))[:3].ravel()])
        out.flush()
        prev,last = p[order[:7000]],end


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    with args.output.open('x',newline='') as out:
        estimate(args.bags.resolve(),out)
