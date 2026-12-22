"""Offset lattice for offline trajectory diagnostics. No transform is published."""
import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree


def field(q):
    step=.16
    low=np.array([-28.,-12.,-2.])
    shape=np.ceil(([72,55,7]-low)/step).astype(int)
    cells=np.zeros(shape,np.float32)
    idx=np.floor((q-low)/step).astype(int)
    valid=((idx>=0)&(idx<shape)).all(1)
    cells[tuple(idx[valid].T)]=1
    field=nd.gaussian_filter(cells,1.,mode='constant')
    return low,step,np.minimum(1.,field/.24)


def scores(volume,cloud,offset):
    low,step,grid=volume
    # No wrapping at the map edges.
    index=np.floor((cloud-low)/step).astype(np.int32)
    dx=np.rint(offset/step).astype(int)
    pad=np.abs(dx).max()
    index=index[((index[:,:2]>=pad)&(index[:,:2]<np.array(grid.shape[:2])-pad)).all(1)
                &(index[:,2]>=0)&(index[:,2]<grid.shape[2])]
    if len(index)<60:
        raise ValueError('insufficient support for sequence matching')
    base=np.ravel_multi_index(index.T,grid.shape)
    shift=dx*grid.shape[2]
    addresses=shift[:,None]*grid.shape[1]+shift[None,:]
    return grid.ravel()[addresses[:,:,None]+base].mean(2)


def lattice(evidence,penalty):
    if evidence.ndim!=3 or not np.isfinite(evidence).all():
        raise ValueError('invalid likelihood lattice')
    # One lattice step per axis per frame. Explicit backtracking avoids independent row jumps.
    value=evidence[0].copy()
    parents=[]
    for layer in evidence[1:]:
        padded=np.pad(value,1,constant_values=-np.inf)
        prev=np.stack([padded[x:x+value.shape[0],y:y+value.shape[1]]
                       -penalty*((x-1)**2+(y-1)**2) for x in range(3) for y in range(3)])
        parents.append(prev.argmax(0).astype(np.int8))
        value=prev.max(0)+layer
    x,y=np.unravel_index(value.argmax(),value.shape)
    route=[(x,y)]
    for p in parents[::-1]:
        code=int(p[x,y])
        x+=code//3-1
        y+=code%3-1
        route.append((x,y))
    return np.array(route[::-1])


def audit(scans,tracks,tree,out):
    volume=field(tree.data)
    points=[]
    keys=list(scans)
    for j,track in enumerate(tracks):
        base=np.stack([track[i][0] for i in keys])
        pos=base[:,:3,3].copy()
        for stride,count,penalty in [(.32,30,.065),(.16,4,.032)]:
            offset=np.arange(-count,count+1)*stride
            values=[]
            for k,i in enumerate(keys):
                cloud=scans[i][2][j*300:(j+1)*300]@base[k,:3,:3].T+pos[k]
                values.append(scores(volume,cloud,offset))
            values=np.stack(values)
            route=lattice(values[::1 if j==0 else -1],penalty)
            if j==1:
                route=route[::-1]
            pos[:,:2]+=offset[route]
        corrected=pos.copy()
        # Refit subcell shifts with a smooth residual, keeping the original local motion.
        corrected[:,:2]=base[:,:2,3]+nd.gaussian_filter1d(pos[:,:2]-base[:,:2,3],2,axis=0,mode='nearest')
        checks=[]
        for k,i in enumerate(keys):
            q=scans[i][2][600:]@base[k,:3,:3].T
            if len(q)<100:
                raise ValueError('insufficient check points')
            checks.append([np.mean(tree.query(q+v,distance_upper_bound=.2)[0]<.2)
                           for v in (base[k,:3,3],corrected[k])])
        points.append(np.c_[corrected[:,:2],checks])
    f,b=points
    gap=np.linalg.norm(f[:,:2]-b[:,:2],axis=1)
    angles=np.array([np.rad2deg(np.arccos(np.clip((np.trace(tracks[0][i][0][:3,:3].T@
                     tracks[1][i][0][:3,:3])-1)/2,-1,1))) for i in keys])
    valid=(gap<=1)&(angles<=12)&(f[:,3]>=.65)&(b[:,3]>=.65)
    np.savetxt(out,np.c_[keys,f,b,gap,angles,valid],fmt='%.8g',delimiter=',',comments='',
               header='index,fx,fy,f_before,f_after,rx,ry,r_before,r_after,gap_m,angle_deg,agree')
    print('sequence gap median p95',np.percentile(gap,[50,95]),'agree',valid.sum(),
          'overlap before/after',np.median(np.vstack(points)[:,2:],axis=0))
