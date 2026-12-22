"""Two-hypothesis diagnostic for E09. No TF/pose output or extrapolation of reference labels."""
from pathlib import Path
import csv
import json
import numpy as np
from rectangle_route import ROOT,persistent_map,visibility,RES


def classify(pair,observed,radius):
    if not np.isfinite(observed).all() or not np.isfinite(radius) or radius<=0:
        raise ValueError('invalid reference')
    hits=np.linalg.norm(pair-observed,axis=1)<=radius
    if hits.sum()!=1:
        return 'ambiguous' if hits.any() else 'inconsistent'
    return 'forward' if hits[0] else 'reverse'


def review(out,anchors=None):
    base=ROOT/'docs/evidence'
    seq=np.loadtxt(base/'return_20261222/wide/sequence.csv',delimiter=',',skiprows=1)
    with (base/'e09_20261222/motion.csv').open() as f:
        rows=list(csv.DictReader(f))
    if [int(r['index']) for r in rows]!=list(seq[:,0]):
        raise ValueError('inconsistent sequence')
    out.mkdir(exist_ok=True,parents=True)
    stamps=np.array([int(r['end_ns']) for r in rows])
    odom=np.array([[float(r['m03']),float(r['m13'])] for r in rows])
    hypotheses=np.stack([seq[:,1:3],seq[:,5:7]],axis=1)
    # Per-step excess motion is a diagnostic, never a truth label.
    distance=lambda a: np.linalg.norm(np.diff(a,axis=0),axis=-1)
    error=np.vstack([np.zeros(2),abs(distance(hypotheses)-distance(odom)[:,None])])
    rejected=seq[:,11]==0
    refs={}
    if anchors:
        with anchors.open() as f:
            for r in csv.DictReader(f):
                stamp=int(r['end_ns'])
                if stamp in refs or stamp not in stamps[rejected]:
                    raise ValueError('duplicate or unmatched reference')
                refs[stamp]=classify(hypotheses[stamps==stamp][0],
                    np.array([float(r['x_m']),float(r['y_m'])]),float(r['radius_m']))
    with (out/'review.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('index end_ns since_first_sample_s fx fy rx ry separation_m f_step_delta_m r_step_delta_m reference'.split())
        for i in np.flatnonzero(rejected):
            w.writerow([int(seq[i,0]),stamps[i],round((stamps[i]-stamps[0])*1e-9,3),
                        *hypotheses[i].ravel(),seq[i,9],*error[i].round(4),refs.get(stamps[i],'hold')])
    d=np.load(base/'return_20261222/temporal.npz')
    g=persistent_map(d)
    stats={'review_samples':int(rejected.sum()),'reference_count':len(refs),
           'relative_time_s':((stamps[rejected][[0,-1]]-stamps[0])*1e-9).round(3).tolist(),
           'median_separation_m':float(np.median(seq[rejected,9])),
           'abs_step_delta_p95_m':np.percentile(error[rejected],95,axis=0).tolist(),
           'free_area_m2':round(float((g==254).sum()*RES**2),2),
           'unknown_fraction':float((g==205).mean()),
           'free_cells_disputed_by_strict_map':int(((g==254)&(visibility(d['votes'],.16)!=254)).sum()),
           'approved_for_robot':False}
    (out/'review.json').write_text(json.dumps(stats,indent=2)+'\n')


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('output',type=Path)
    p.add_argument('--anchors',type=Path)
    a=p.parse_args()
    review(a.output,a.anchors)
