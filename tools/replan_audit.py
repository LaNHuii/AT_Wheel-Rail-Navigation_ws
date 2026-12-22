"""Stop before replanning. Test fresh map overlays against a bounded yaw envelope."""
import csv
from pathlib import Path
import numpy as np
from rectangle_route import RES,ROOT,extents,persistent_map,search,visibility
from fixed_heading import follow,worst_margin


def envelope(half,yaw_deg):
    if not 0 <= yaw_deg <= 90:
        raise ValueError('yaw bound')
    theta=np.minimum(np.arctan2(half[::-1],half),np.deg2rad(yaw_deg))
    return half*np.cos(theta)+half[::-1]*np.sin(theta)


def obstacle(grid,origin,center,radius):
    if not np.isfinite(center).all() or not np.isfinite(radius) or radius<0:
        raise ValueError('invalid observation')
    out=grid.copy()
    dx,dy=[np.maximum(0,abs((np.arange(n)+.5)*RES+o-c)-RES/2)
           for n,o,c in zip(out.shape,origin,center)]
    out[dx[:,None]**2+dy**2<=radius**2+1e-12]=0
    return out


def run(folder,out):
    d=np.load(folder/'temporal.npz')
    origin=d['origin']
    grid=persistent_map(d)
    strict=visibility(d['votes'],.16)
    path=np.loadtxt(folder/'fixed_0_0.08.csv',delimiter=',',skiprows=1)
    half=extents()
    out.mkdir(parents=True,exist_ok=True)
    with (out/'replan.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('map fraction offset_m yaw_bound_deg decision length_m end_error_m margin_bound_m'.split())
        for name,g in [('review',grid),('strict',strict)]:
            for frac,yaw,offset in ([(0,y,0) for y in (0,2,4,6,8,10)]+
                             [(v,2,k) for v in (.1,.25,.4,.55,.7,.85) for k in (0,-.55,.55)]):
                # Each case starts from rest, one fresh disk obstacle, no clearing from time alone.
                idx=int(frac*len(path))
                tangent=path[idx+1]-path[idx]
                normal=np.array([-tangent[1],tangent[0]])/np.linalg.norm(tangent)
                overlay=obstacle(g,origin,path[idx]+offset*normal,.25) if frac else g
                start=path[max(0,idx-35)]
                size=envelope(half,yaw)
                p=search(overlay,origin,0.,size,.05,start,path[-1])
                if p is None:
                    w.writerow([name,frac,offset,yaw,'hold_no_route','','',''])
                else:
                    rows=follow(p,1.,3,np.array([.03,-.03]),baseline=True)
                    margin=worst_margin(rows,overlay,origin)-max(size-half)
                    err=np.linalg.norm(rows[-1,1:3]-p[-1])
                    ok=margin>0 and err<=.2 and abs(rows[-1,4])<1e-6
                    key=f'{name}_{frac}_{yaw}_{offset}'
                    if ok:
                        np.savetxt(out/(key+'.csv'),p,delimiter=',',header='x,y',comments='')
                    w.writerow([name,frac,offset,yaw,'candidate' if ok else 'hold_tracking',
                                round(np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),3),
                                round(err,5),round(margin,5)])
                f.flush()


if __name__=='__main__':
    import sys
    run(ROOT/'docs/evidence/return_20261222',Path(sys.argv[1]))
