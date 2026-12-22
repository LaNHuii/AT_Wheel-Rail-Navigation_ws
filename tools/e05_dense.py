"""Reproject E05 raw returns into the existing leveled FAST-LIO frame."""
import argparse
from pathlib import Path
from contextlib import closing
import sqlite3
import numpy as np
from scipy.spatial.transform import Rotation
from project_e05 import load_e05
from gyro_replay import read_imu, cloud, compensate


def accumulate(bags,output):
    root = bags.parent/'maps/E05_fastlio_initial'
    o,_,rot = load_e05(root)
    od = np.loadtxt(root/'E05_fastlio_odometry.csv',delimiter=',',skiprows=1)
    times = od[:,0].astype('int64')*10**9+od[:,1].astype('int64')
    if np.any(np.diff(times)<=0):
        raise ValueError('nonmonotone poses')
    rotations = rot @ Rotation.from_quat(od[:,5:9]).as_matrix()
    xyz = o+rotations@np.array([-.011,-.02329,.04412])
    origin = np.floor(o[:,:2].min(0))-6
    shape = tuple(np.ceil((o[:,:2].max(0)+6-origin)*10).astype(int))
    hist = np.zeros((*shape,80),dtype=np.uint16)
    db, = bags.glob('E05_*/*.db3')
    used = 0
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        ts,w,_,frame = read_imu(c)
        ids = [x[0] for x in c.execute("SELECT id FROM messages WHERE topic_id="
            "(SELECT id FROM topics WHERE name='/livox/lidar') ORDER BY timestamp,id")]
        for idx,row in enumerate(ids):
            p,t = cloud(c,row,frame)
            end = t.max()
            j = abs(times-end).argmin()
            if abs(times[j]-end)>55_000_000 or t.min()<ts[0] or end>ts[-1]:
                continue
            mask = (np.linalg.norm(p,axis=1)<5)&(np.linalg.norm(p,axis=1)>.55)
            # Append end to preserve the timestamp even when last return is out of range.
            try:
                a = compensate(np.vstack((p[mask],[0.,0.,0.])),np.append(t[mask],end),ts,w)[:-1]
            except ValueError as e:
                if str(e)=='gap':
                    continue
                raise
            a = a@rotations[j].T+xyz[j]
            ij = np.floor((a[:,:2]-origin)*10).astype(int)
            k = np.floor((a[:,2]+2)*20).astype(int)
            keep = (k>=0)&(k<80)
            # One vote per scan per voxel.
            hist[ij[keep,0],ij[keep,1],k[keep]] += 1
            used += 1
            if idx%500==0:
                print(idx,used,flush=True)
    print('used',used,'of',len(ids),'votes',hist.sum(),flush=True)
    np.savez_compressed(output,hist=hist,origin=origin,trajectory=o)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    accumulate(args.bags.resolve(),args.output)
