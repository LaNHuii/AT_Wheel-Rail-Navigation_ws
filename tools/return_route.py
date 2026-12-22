"""Offline return candidates. Never publishes a map or command."""
import argparse
import csv
from pathlib import Path
import numpy as np
from scipy import ndimage as nd
from e05_plan import radius,plan,costs,verify,save_map,RES


def visibility(votes,ratio):
    f,lo,hi,lclear,hclear,near=votes.astype(float).transpose(2,0,1)
    # Two height bands must independently pass the occupancy test.
    occ=(lo>=np.maximum(2,(lclear+f)*ratio))|(hi>=np.maximum(2,hclear*ratio))
    grid=np.full(f.shape,205,np.uint8)
    grid[f>=2]=254
    grid[occ]=0
    return grid


def smooth(path,grid,start,goal):
    p=path.copy()
    for sigma in [6,4,2,1]:
        q=nd.gaussian_filter1d(p,sigma,axis=0,mode='nearest')
        q[0],q[-1]=start,goal
        if verify(q,grid,start,goal,radius())[0]=='checked':
            return q
    return p


def export(file,path,grid,origin):
    # Fixed map in the replay frame, with a controller-only inflation field.
    distance=nd.distance_transform_edt(grid==254)*RES
    c=np.where(distance<=.4,253,252*np.exp(-4*(distance-.4)))
    c[distance>.9]=0
    c[grid!=254]=254
    xy=(path+.5)*RES+origin
    xy=xy[np.r_[True,np.linalg.norm(np.diff(xy,axis=0),axis=1)>1e-6]]
    v=np.gradient(xy,axis=0)
    yaw=np.arctan2(v[:,1],v[:,0])
    yaw[-1]=0.
    with file.open('wb') as f:
        f.write((' '.join(map(str,[*grid.shape,*origin,len(xy)]))+'\n').encode())
        np.savetxt(f,np.column_stack((xy,yaw)),fmt='%.9f')
        f.write(c.T.astype(np.uint8).tobytes())


def run(out):
    data=np.load(out/'views.npz')
    origin=data['origin']
    start=np.floor(([17.65,40.35]-origin)/RES).astype(int)
    goal=np.floor(-origin/RES).astype(int)
    with (out/'routes.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('ratio planner state length_m margin_m'.split())
        for t in [.05,.08,.10,.12,.14,.16,.18,.20,.22,.25]:
            grid=visibility(data['votes'],t)
            c=costs(grid,radius())
            for i,label in enumerate(['Smac2D','NavFn']):
                path=plan(c,start,goal,i)
                state,length,margin=verify(path,grid,start,goal,radius())
                w.writerow([t,label,state,length,margin])
                if t==.18 and state=='checked':
                    save_map(out,'experimental',grid,origin)
                    exact=-origin/RES-.5
                    path=smooth(path,grid,start,exact)
                    path[-1]=exact
                    if verify(path,grid,start,exact,radius())[0]!="checked":
                        raise ValueError("origin not reachable")
                    print(label,verify(path,grid,start,exact,radius()))
                    np.savetxt(out/(label+'.csv'),(path+.5)*RES+origin,delimiter=',',header='x,y',comments='')
                    export(out/(label+'.bin'),path,grid,origin)
                    export(out/(label+'_short.bin'),path[:60],grid,origin)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    run(p.parse_args().folder)
