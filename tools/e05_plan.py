"""Offline E05 footprint and path audit using installed Nav2 Humble cores."""
import argparse
import csv
import ctypes as ct
from pathlib import Path
import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree
import yaml

ROOT = Path(__file__).resolve().parents[1]
RES = .1


def radius():
    cfg = yaml.safe_load((ROOT/'src/wr_global_navigation/config/nav2_return.yaml').read_text())
    params = cfg['global_costmap']['global_costmap']['ros__parameters']
    corners = np.asarray(yaml.safe_load(params['footprint']))
    return float(np.linalg.norm(corners,axis=1).max())


def project(h):
    # Local ground mode, bins centered from -1.375 to -0.625 m in leveled E05.
    support = nd.uniform_filter(h[:,:,12:28].astype(float),size=(11,11,1),mode='constant')
    delta = np.arange(80)-(support.argmax(2)+12)[:,:,None]
    floor = (h*(abs(delta)<=1)).sum(2)
    raised = h*((delta>=3)&(delta<=25))
    count = raised.sum(2)
    peak = raised.max(2)
    ground = (floor>=3)&(support.max(2)>1)
    for name,obstacle,free in (
            ('strict',count>=2,ground&(count==0)),
            ('trial',(peak>=4)|(count>=np.maximum(3,.4*floor)),ground)):
        grid = np.full(floor.shape,205,np.uint8)
        grid[free] = 254
        grid[obstacle] = 0
        yield name,grid


def costs(grid,r):
    dist = nd.distance_transform_edt(grid==254)*RES
    # Allow for half-cell diagonal of the blocked cell and path quantization.
    safe = dist > r + RES*np.sqrt(2)
    return np.where(safe,190*np.exp(-3*(dist-r)),254).astype(np.uint8)


def plan(cost,start,goal,algo):
    data = np.ascontiguousarray(cost.T,dtype=np.uint8)
    out = np.empty((4*sum(cost.shape),2),np.float32)
    f = ct.CDLL(str(ROOT/'log/nav2_grid.so')).wr_plan
    f.argtypes = [ct.c_int,ct.c_void_p]+[ct.c_int]*6+[ct.c_void_p,ct.c_int]
    n = f(algo,data.ctypes.data,*cost.shape,*start,*goal,out.ctypes.data,len(out))
    if n<0:
        raise RuntimeError(f'Nav2 core error {n}')
    return out[:n].astype(float)


def verify(path,grid,start,goal,r):
    if not len(path):
        return 'no_path',0.,None
    if (not np.isfinite(path).all() or np.linalg.norm(path[0]-start)>1.
            or np.linalg.norm(path[-1]-goal)>1.):
        return 'bad_endpoint',0.,None
    path = np.vstack((start,path,goal))
    arc = np.r_[0,np.linalg.norm(np.diff(path,axis=0),axis=1).cumsum()]
    s = np.linspace(0,arc[-1],int(np.ceil(arc[-1]*10))+1)
    samples = np.column_stack([np.interp(s,arc,x) for x in path.T])
    blocked = np.argwhere(np.pad(grid!=254,1,constant_values=True))-1
    lower = (cKDTree(blocked).query(samples)[0].min()-np.sqrt(.5)-.05)*RES-r
    return ('checked' if lower>0 else 'clearance_failed'),arc[-1]*RES,lower


def endpoints(labels,key):
    cells = np.argwhere(labels==key)
    a = cells[np.linalg.norm(cells-cells.mean(0),axis=1).argmax()]
    b = cells[np.linalg.norm(cells-a,axis=1).argmax()]
    return a,b


def save_map(folder,name,grid,origin):
    with (folder/(name+'.pgm')).open('wb') as f:
        f.write(f'P5\n{grid.shape[0]} {grid.shape[1]}\n255\n'.encode())
        f.write(grid.T[::-1].tobytes())
    cfg = dict(image=name+'.pgm',mode='trinary',resolution=RES,origin=[*origin.tolist(),0.],
               negate=0,occupied_thresh=.65,free_thresh=.25)
    (folder/(name+'.yaml')).write_text(yaml.safe_dump(cfg))


def audit(folder):
    d = np.load(folder/'dense.npz')
    origin = d['origin']
    r = radius()
    home = np.floor(-origin/RES).astype(int)
    with (folder/'routes.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow('map case algorithm start_x start_y goal_x goal_y state length_m clearance_lower_m'.split())
        for name,grid in project(d['hist']):
            save_map(folder,name,grid,origin)
            cost = costs(grid,r)
            labels,n = nd.label(cost<253)
            sizes = np.bincount(labels.ravel())
            largest = sizes[1:].argmax()+1
            hk = labels[tuple(home)]
            print(name,'radius',r,'free',int((grid==254).sum()),'centers',int((cost<253).sum()),
                  'components',n,'largest',sizes[largest],'home_component',sizes[hk] if hk else 0)
            a,b = endpoints(labels,largest)
            cases = [('largest',a,b,grid),('to_origin',a,home,grid)]
            if hk:
                area = np.argwhere(labels==hk)
                far = area[np.linalg.norm(area-home,axis=1).argmax()]
                cases.append(('near_origin',far,home,grid))
            initial = plan(cost,a,b,0)
            if len(initial):
                mid = np.rint(initial[len(initial)//2]).astype(int)
                obstacle = grid.copy()
                x,y = mid
                obstacle[x-1:x+2,y-1:y+2] = 0
                cases.append(('obstacle',a,b,obstacle))
                if name=='trial':
                    side = grid.copy()
                    side[x+5:x+8,y-1:y+2] = 0
                    cases.append(('side',a,b,side))
                    save_map(folder,'trial_side',side,origin)
                wall = grid.copy()
                axis = np.abs(b-a).argmax()
                np.swapaxes(wall,0,axis)[(a[axis]+b[axis])//2,:] = 0
                cases.extend([('closed',a,b,wall),('restored',a,b,grid)])
            for case,start,goal,g in cases:
                c = cost if g is grid else costs(g,r)
                for algo,label in enumerate(('Smac2D','NavFn')):
                    path = plan(c,start,goal,algo)
                    state,length,margin = verify(path,g,start,goal,r)
                    if case=='side':
                        old = plan(cost,a,b,algo)
                        print('side',label,'original path check',verify(old,g,a,b,r))
                    if case=='closed' and len(path):
                        raise AssertionError('route through closed wall')
                    w.writerow([name,case,label,*((start+.5)*RES+origin),*((goal+.5)*RES+origin),
                                state,length,margin])
                    if state=='checked':
                        np.savetxt(folder/f'{name}_{case}_{label}.csv',(path+.5)*RES+origin,
                                   delimiter=',',header='x_m,y_m',comments='',fmt='%.5f')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    audit(parser.parse_args().folder)
