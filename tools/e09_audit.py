"""Compare independent place retrieval with two motion-guided offline tracks."""
import argparse
import csv
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from cross_session import Native, scan_stream, level_rotation, overlap, coarse
from project_e05 import load_e05
from e09_motion import matrix, indices


def advance(pose,previous,current):
    return pose @ np.linalg.inv(previous) @ current


def difference(a,b):
    return (np.linalg.norm(a[:2,3]-b[:2,3]),
            np.rad2deg(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude()))


def classify(best,fwd,rev):
    if min(fwd[1],rev[1])<.65:
        return 'weak_track'
    d,angle = difference(fwd[0],rev[0])
    if d>1 or angle>12:
        return 'tracks_disagree'
    errors = [difference(best,v[0]) for v in (fwd,rev)]
    if all(d>2 or a>30 for d,a in errors):
        return 'conflict'
    return 'consistent' if all(d<=1 and a<=12 for d,a in errors) else 'uncertain'


def track(api,tree,scans,motion,anchor,keys):
    last = keys[0]
    pose = anchor
    result = {}
    for i in keys:
        p = scans[i]
        order = np.random.default_rng(19).permutation(len(p))
        verify = p[order[::4]][:2500]
        fit = p[order[np.arange(len(order))%4!=0]][:2000]
        predicted = advance(pose,motion[last],motion[i])
        if i!=last:
            r,t = coarse(tree,fit[:600],predicted[:3,:3],predicted[:3,3])
            # Keep a dense neighborhood of the transformed scan, not the entire map tile.
            near = tree.query(fit@r.T+t,k=12,distance_upper_bound=.65)[1]
            local = tree.data[np.unique(near[near<len(tree.data)])]
            correction = api.refine(fit@r.T+t,local)
            if correction is None:
                raise ValueError(f'failed map registration at {i}')
            pose = matrix(*correction)@matrix(r,t)
        score = overlap(tree,verify,pose[:3,:3],pose[:3,3])
        d,a = difference(pose,predicted)
        if d>1 or a>12 or score<.65:
            print(f'Rejected map update at {i}: {d}, {a}, {score}',flush=True)
            pose,score = predicted,0.
        result[i] = pose,score,d,a
        last = i
    return result


def audit(bags,folder):
    raw = np.loadtxt(folder/'motion.csv',delimiter=',',skiprows=1)
    if not np.isfinite(raw).all() or np.any(np.diff(raw[:,1])<=0):
        raise ValueError('invalid motion data')
    motion = {int(x[0]):np.vstack((x[5:].reshape(3,4),[0,0,0,1])) for x in raw}
    with (folder/'poses.csv').open() as f:
        rows = list(csv.DictReader(f))
    best = {int(row['e09_index']):matrix(np.array([float(row[f'r{i}{j}'])
            for i in range(3) for j in range(3)]).reshape(3,3),
            [float(row[k+'_m']) for k in 'xyz']) for row in rows}
    for row in (rows[0],rows[-1]):
        if row['state']!='review':
            raise ValueError('missing review anchor')
    keys = sorted(set(list(motion)[::4]).union(best))
    def select(n):
        if (indices(n)!=list(raw[:,0]) or list(np.linspace(6,n-3,12,dtype=int))!=list(best)
                or len(rows)!=12):
            raise ValueError('incomplete replay')
        return keys
    times = dict(raw[:,:2])
    scans = {}
    for i,end,p,g in scan_stream(bags,'E09',select):
        if abs(int(times[i])-int(end))>512:
            raise ValueError('scan timestamp mismatch')
        scans[i] = p@level_rotation(g).T
    _,q,_ = load_e05(bags.parent/'maps/E05_fastlio_initial')
    tree,api = cKDTree(q),Native()
    fwd = track(api,tree,scans,motion,best[keys[0]],keys)
    rev = track(api,tree,scans,motion,best[keys[-1]],keys[::-1])
    with (folder/'audit.csv').open('x',newline='') as f:
        w = csv.writer(f)
        w.writerow('index status best_x best_y forward_x forward_y reverse_x reverse_y tracks_m tracks_deg best_to_forward_m best_to_reverse_m forward_overlap reverse_overlap'.split())
        for i,b in best.items():
            x,y = fwd[i][0],rev[i][0]
            state = 'anchor' if i in (keys[0],keys[-1]) else classify(b,fwd[i],rev[i])
            w.writerow([i,state,*b[:2,3],*x[:2,3],*y[:2,3],*difference(x,y),
                        difference(b,x)[0],difference(b,y)[0],fwd[i][1],rev[i][1]])
    with (folder/'tracks.csv').open('x',newline='') as f:
        w = csv.writer(f)
        w.writerow('index direction x y z overlap correction_m correction_deg'.split())
        for name,data in [('forward',fwd),('reverse',rev)]:
            for i,(pose,s,d,a) in data.items():
                w.writerow([i,name,*pose[:3,3],s,d,a])


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('folder',type=Path)
    args = parser.parse_args()
    audit(args.bags.resolve(),args.folder)
