"""Offline four-module translation audit, preserving chassis heading in narrow passages."""
import sys
import math
import csv
from pathlib import Path
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import gaussian_filter1d
from rectangle_route import swept,extents,persistent_map,ROOT,RES
sys.path.insert(0,str(ROOT/'src/wr_rail_controller'))
from wr_rail_controller.swerve_math import calculate_swerve_commands

DT=.05


def smooth_verified(path,grid,origin):
    blocked=(np.argwhere(np.pad(grid!=254,1,constant_values=True))-1+.5)*RES+origin
    tree=cKDTree(blocked)
    half=extents()
    for sigma in (6,5,4,3,2,1):
        p=gaussian_filter1d(path,sigma,axis=0,mode='nearest')
        p[0],p[-1]=path[0],path[-1]
        if all(not swept(blocked[tree.query_ball_point((x+y)/2,1.+np.linalg.norm(y-x)/2)],
                         x,y,0.,half,.08).any() for x,y in zip(p,p[1:])):
            return p
    return path


def follow(route,rate,lag,bias,baseline=False,tight=None):
    pos=route[0].copy()
    angles=[0.]*4
    vx=vy=0.
    queue=deque([(0.,0.)]*lag)
    arclen=np.r_[0,np.linalg.norm(np.diff(route,axis=0),axis=1).cumsum()]
    ix=0
    rows=[]
    for tick in range(25000):
        obs=pos+bias
        near=route[ix:ix+8]
        ix+=int(np.argmin(np.linalg.norm(near-obs,axis=1)))
        goal=min(arclen[ix]+(.12 if baseline or (tight is not None and tight[ix]) else .24),arclen[-1])
        gx,gy=[np.interp(goal,arclen,x) for x in route.T]
        dx,dy=gx-obs[0],gy-obs[1]
        stop=np.linalg.norm(obs-route[-1])<.012
        scale=0. if stop else min(1.,.1/max(.0001,abs(dy)),(.20 if dx>0 else .05)/max(.0001,abs(dx)))
        queue.append((dx*scale,dy*scale))
        tx,ty=queue.popleft()
        vx+=max(-.015,min(.015,tx-vx))
        vy+=max(-.015,min(.015,ty-vy))
        target,speeds=calculate_swerve_commands([.355,.355,-.355,-.355],[.335,-.335,-.335,.335],
                                                .0935,2.88,8.,vx,vy,0.,angles)
        angles=[old+max(-rate*DT,min(rate*DT,new-old)) for new,old in zip(target,angles)]
        # With zero yaw command all four equal modules retain identical steering.
        if np.ptp(angles)>1e-8 or np.ptp(speeds)>1e-8:
            raise ValueError('unmodelled differential motion')
        error=target[0]-angles[0]
        speed=.0935*speeds[0]*max(0.,math.cos(error))
        rows.append([tick*DT,*pos,angles[0],speed,error])
        if stop and abs(vx)+abs(vy)<1e-7 and all(abs(x)+abs(y)<1e-7 for x,y in queue):
            return np.array(rows)
        pos+=DT*speed*np.array([math.cos(angles[0]),math.sin(angles[0])])
    raise RuntimeError('path tracking deadline')


def worst_margin(rows,grid,origin):
    # Exact axis-aligned square expansion metric at samples. Subtract half-step
    # translation bound for continuous movement, since yaw is fixed at zero.
    blocked=(np.argwhere(np.pad(grid!=254,1,constant_values=True))-1+.5)*RES+origin
    pos=rows[:,1:3]
    tree=cKDTree(blocked)
    half=extents()+RES*.5
    minimum=1.
    for p in np.array_split(pos,40):
        ids=tree.query_ball_point(p,1.1)
        a=np.repeat(p,[len(i) for i in ids],axis=0)
        if len(a):
            cell=blocked[np.concatenate([np.asarray(i,dtype=int) for i in ids])]
            minimum=min(minimum,(abs(a-cell)-half).max(axis=1).min())
    lower=min(minimum,1.1/np.sqrt(2)-half.max())-.5*np.linalg.norm(np.diff(pos,axis=0),axis=1).max()
    return lower


def run(folder,baseline=False,fast=False):
    data=np.load(folder/'temporal.npz')
    grid=persistent_map(data)
    path=np.loadtxt(folder/'fixed_0_0.08.csv',delimiter=',',skiprows=1)
    tight=None
    if not baseline:
        original=path
        path=smooth_verified(path,grid,data['origin'])
        if not fast:
            from scipy.ndimage import maximum_filter1d
            blocked=(np.argwhere(grid!=254)+.5)*RES+data['origin']
            narrow=cKDTree(blocked).query(original)[0]<.78
            tight=maximum_filter1d(narrow,size=25)
            path[tight]=original[tight]
            tree=cKDTree(blocked)
            half=extents()
            for x,y in zip(path,path[1:]):
                nearby=tree.query_ball_point((x+y)/2,1.+np.linalg.norm(y-x)/2)
                if swept(blocked[nearby],x,y,0.,half,.08).any():
                    raise ValueError('insufficient clearance after blending')
        np.savetxt(folder/('fixed_fast_path.csv' if fast else 'fixed_smoothed.csv'),path,delimiter=',',header='x,y',comments='')
    with (folder/('fixed_before.csv' if baseline else 'fixed_fast.csv' if fast else 'fixed_checks.csv')).open('w',newline='') as f:
        out=csv.writer(f)
        out.writerow('steer_rad_s delay_ms bias_x_m bias_y_m seconds end_m margin_m max_steering_rad result'.split())
        for rate,lag in [(2,0),(2,2),(1,3)]:
            for bias in [(0.,0.),(.03,.03),(-.03,.03),(.03,-.03),(-.03,-.03)]:
                rows=follow(path,rate,lag,np.array(bias),baseline,tight)
                margin=worst_margin(rows,grid,data['origin'])
                error=np.linalg.norm(rows[-1,1:3]-path[-1])
                passed=margin>0 and error<=.2 and abs(rows[-1,4])<1e-6
                out.writerow([rate,lag*50,*bias,round(rows[-1,0],2),round(error,5),round(margin,5),
                              round(abs(rows[:,3]).max(),4),'clear' if passed else 'reject'])
                f.flush()
                if lag==0 and bias==(0.,0.):
                    np.savetxt(folder/('fixed_before_trace.csv' if baseline else 'fixed_fast_trace.csv' if fast else 'fixed_trace.csv'),rows[::5],delimiter=',',comments='',
                               header='t,x,y,steer,speed,steer_error',fmt='%.7g')


if __name__=='__main__':
    run(Path(sys.argv[1]),"--baseline" in sys.argv,"--fast" in sys.argv)
