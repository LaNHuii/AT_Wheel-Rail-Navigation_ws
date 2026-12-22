"""Swept convex chassis against occupancy cells; translation at fixed heading for four steer modules."""
from argparse import ArgumentParser
from pathlib import Path
import csv
import heapq
import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree
from return_route import visibility
from e05_plan import RES,save_map,ROOT
import yaml


def extents():
    cfg=yaml.safe_load((ROOT/'src/wr_global_navigation/config/nav2_return.yaml').read_text())
    poly=np.asarray(yaml.safe_load(cfg['global_costmap']['global_costmap']['ros__parameters']['footprint']))
    return np.max(abs(poly),axis=0)


def persistent_map(d):
    trial=visibility(d['votes'],.18)
    strict=visibility(d['votes'],.16)
    repeated=(d['last']-d['first']>=100)&(strict==0)
    trial[repeated]=0
    return trial


def swept(centers,start,end,angle,half,padding):
    """SAT with edge normals of cell, rectangle and motion (exact at constant yaw)."""
    c,s=np.cos(angle),np.sin(angle)
    body=np.array([[c,s],[-s,c]])
    delta=end-start
    axes=np.vstack((np.eye(2),body))
    if np.linalg.norm(delta)>1e-9:
        axes=np.vstack((axes,[-delta[1],delta[0]]))
    radius=abs(axes@body.T)@(half+padding)+RES/2*abs(axes).sum(1)+.5*abs(axes@delta)
    return (abs((centers-.5*(end+start))@axes.T)<=radius+1e-10).all(1)


def safe_space(grid,angle,half,padding):
    if padding<0 or not np.isfinite([angle,padding,*half]).all() or min(half)<=0:
        raise ValueError('invalid footprint or padding')
    n=int(np.ceil(np.linalg.norm(half+padding)/RES+1))
    xy=np.mgrid[-n:n+1,-n:n+1].reshape(2,-1).T*RES
    stamp=swept(xy,np.zeros(2),np.zeros(2),angle,half,padding).reshape(2*n+1,2*n+1)
    return nd.binary_erosion(grid==254,stamp)


def search(grid,origin,angle,half,padding,start,end):
    for pt in (start,end):
        if not np.isfinite(pt).all() or np.any(pt<origin) or np.any(pt>=origin+np.array(grid.shape)*RES):
            return None
    free=safe_space(grid,angle,half,padding)
    labels,_=nd.label(free,np.ones((3,3)))
    a=tuple(np.floor((start-origin)/RES).astype(int))
    b=tuple(np.floor((end-origin)/RES).astype(int))
    if not labels[a] or labels[a]!=labels[b]:
        return None
    blocked=(np.argwhere(np.pad(grid!=254,1,constant_values=True))-1+.5)*RES+origin
    tree=cKDTree(blocked)
    def center(cell):
        return (np.asarray(cell)+.5)*RES+origin
    def clear(x,y):
        idx=tree.query_ball_point((x+y)/2,np.linalg.norm(x-y)/2+np.linalg.norm(half+padding)+.08)
        return not swept(blocked[idx],x,y,angle,half,padding).any()
    if not clear(start,center(a)) or not clear(center(b),end):
        return None
    dist=nd.distance_transform_edt(free)
    parent={a:None}
    score={a:0.}
    pending=[(0.,0.,a)]
    while pending:
        _,cost,node=heapq.heappop(pending)
        if cost>score[node]:
            continue
        if node==b:
            break
        for i,j in [(0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)]:
            q=(node[0]+i,node[1]+j)
            if not free[q]:
                continue
            alt=cost+np.hypot(i,j)*(1+2/(dist[q]+.2))
            if alt>=score.get(q,np.inf):
                continue
            if min(dist[q],dist[node])<2. and not clear(center(node),center(q)):
                continue
            score[q]=alt
            parent[q]=node
            heapq.heappush(pending,(alt+np.hypot(q[0]-b[0],q[1]-b[1]),alt,q))
    if b not in parent:
        return None
    p=[]
    while b is not None:
        p.append(center(b))
        b=parent[b]
    p=np.vstack((start,p[::-1],end))
    p=p[np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-7]]
    if not all(clear(x,y) for x,y in zip(p,p[1:])):
        raise ValueError('swept footprint verification failed')
    return p


def run(folder):
    d=np.load(folder/'temporal.npz')
    origin=d['origin']
    half=extents()
    start=np.array([17.65,40.35])
    end=np.zeros(2)
    grid=persistent_map(d)
    save_map(folder,'repeat_blocked',grid,origin)
    points=np.loadtxt(folder/'disputed.csv',delimiter=',',skiprows=1,ndmin=2)
    ix=tuple(np.floor((points[:,:2]-origin)/RES).astype(int).T)
    np.savetxt(folder/'revisit.csv',np.c_[points[:,:3],d['first'][ix],d['last'][ix],d['elevated'][ix],grid[ix]==0],
               delimiter=',',header='x,y,affected_runs,first,last,hits,blocked',comments='',fmt='%.6g')
    with (folder/'rectangle.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('heading_deg padding_m status distance_m'.split())
        for pad in [.08,.06,.04,.02,0.]:
            for deg in [0,22.5,45,67.5,90,112.5,135,157.5]:
                path=search(grid,origin,np.deg2rad(deg),half,pad,start,end)
                w.writerow([deg,pad,'no_path' if path is None else 'route',
                    0 if path is None else np.linalg.norm(np.diff(path,axis=0),axis=1).sum()])
                if path is not None:
                    np.savetxt(folder/f'fixed_{deg}_{pad}.csv',path,delimiter=',',header='x,y',comments='')
                    print('route',deg,pad,len(path),flush=True)


if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('folder',type=Path)
    run(p.parse_args().folder)
