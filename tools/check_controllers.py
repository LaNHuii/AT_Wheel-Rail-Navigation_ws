"""Recheck actual controller trajectories and map disagreements."""
import argparse
import csv
from pathlib import Path
from scipy.spatial import cKDTree
import numpy as np
from return_route import visibility
from e05_plan import radius,verify,RES


def run(folder):
    d=np.load(folder/'views.npz')
    origin=d['origin']
    grid=visibility(d['votes'],.18)
    strict=visibility(d['votes'],.16)
    r=radius()
    cells=np.argwhere((grid==254)&(strict!=254))
    marked=np.zeros(len(cells),int)
    rows=[]
    for rate in [1,2,100]:
        for planner in ('Smac2D','NavFn'):
            reference=np.loadtxt(folder/(planner+'.csv'),delimiter=',',skiprows=1)
            for follower in ('FollowPath','DWB'):
                stem=f'{follower}_{planner}_{rate}'
                a=np.loadtxt(folder/(stem+'.csv'),delimiter=',',skiprows=1)
                if (a.shape[1]!=13 or not np.isfinite(a).all() or not (np.diff(a[:,0])==1).all()
                        or not (np.abs(a[:,7])<=rate*.05+1e-5).all()):
                    raise ValueError('invalid replay '+stem)
                stopped=('RESULT stopped' in (folder/(stem+'.log')).read_text()
                         and np.max(np.abs(a[-1,4:12]))<1e-6)
                p=(a[:,1:3]-origin)/RES-.5
                state,length,margin=verify(p,grid,p[0],p[-1],r)
                endpoint=np.linalg.norm(a[-1,1:3]-reference[-1])
                yaw=abs(np.angle(np.exp(1j*a[-1,3])))
                if endpoint>.2 or yaw>.087267 or not stopped:
                    state='not_stopped_at_goal'
                lower=cKDTree(p).query(cells,distance_upper_bound=8)[0]*RES
                danger=lower<r+.5*RES*np.sqrt(2)+.01
                marked+=danger
                rows.append([follower,planner,rate,state,round(length,3),round(margin,4),
                             round(endpoint,4),round(np.rad2deg(yaw),3),round(.05*a[-1,0],2),
                             round(a[:,12].max(),4),danger.sum()])
    with (folder/'tracking.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('controller planner rate_rad_s state path_m margin_m end_m yaw_deg model_s max_steer_error_rad disputed_cells'.split())
        w.writerows(rows)
    indices=cells[marked>0]
    np.savetxt(folder/'disputed.csv',np.column_stack(((indices+.5)*RES+origin,marked[marked>0],
               d['votes'][tuple(indices.T)])),fmt='%.7g',delimiter=',',comments='',
               header='x,y,affected_runs,floor,low_hits,high_hits,low_clear,high_clear,near_hits')
    print('total',len(rows),'passed',sum(x[3]=='checked' for x in rows),'disputed',len(indices))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    run(p.parse_args().folder)
