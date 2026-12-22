#!/usr/bin/python3
"""E05 已有 FAST-LIO 建图成果的保守投影。仅供离线评估，不接入运动控制。"""
import argparse
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial import cKDTree


def load_e05(root):
    odom=np.loadtxt(root/'E05_fastlio_odometry.csv',delimiter=',',skiprows=1)[:,2:5]
    with (root/'E05_fastlio_map.pcd').open('rb') as f:
        header={}
        for _ in range(30):
            parts=f.readline().decode('ascii').strip().split()
            if parts:
                header[parts[0]]=parts[1:]
                if parts[0]=='DATA':
                    break
        if (header.get('DATA')!=['binary'] or header.get('FIELDS',[])[:3]!=['x','y','z']
                or header.get('SIZE')!=['4']*8 or header.get('TYPE')!=['F']*8
                or header.get('COUNT')!=['1']*8):
            raise ValueError('expected E05 binary PCD with eight float32 fields')
        p=np.fromfile(f,'<f4').reshape(int(header['POINTS'][0]),8)[:,:3]
    p=p[np.isfinite(p).all(axis=1)]
    # 轨迹比屋顶和作物更能约束地平面的方向。用局部地面高程消除缓坡影响。
    n=np.linalg.eigh(np.cov(odom.T))[1][:,0]
    if n[2]<0:
        n=-n
    y=np.cross(n,[1,0,0])
    y/=np.linalg.norm(y)
    rot=np.stack((np.cross(y,n),y,n))
    o=odom@rot.T
    q=p@rot.T
    return o,q,rot


def project(root,out):
    o,q,rot=load_e05(root)
    input_count=len(q)
    z=q[:,2]
    hist,edges=np.histogram(z,np.arange(np.median(o[:,2])-1.8,np.median(o[:,2])-.2,.025))
    mode=float(edges[hist.argmax()]+.0125)
    q=q[(z>mode-.6)&(z<mode+1.8)]
    d,_=cKDTree(o[:,:2]).query(q[:,:2],distance_upper_bound=4.)
    q=q[np.isfinite(d)]
    low=q[abs(q[:,2]-mode)<.48]
    tile,ix=np.unique(np.floor(low[:,:2]/1.5),axis=0,return_inverse=True)
    ix=ix.ravel()
    # 每个小区间要求至少 20 个点支持同一个 4 cm 地面高度带。
    bins=np.floor((low[:,2]-mode+.48)/.04).astype(int).clip(0,23)
    peaks=np.bincount(ix*24+bins,minlength=len(tile)*24).reshape(-1,24)
    ok=peaks.max(axis=1)>=20
    ground=mode-.48+.04*(peaks.argmax(axis=1)[ok]+.5)
    d,j=cKDTree((tile[ok]+.5)*1.5).query(q[:,:2])
    h=q[:,2]-ground[j]
    res=.10
    origin=np.floor(q[:,:2].min(axis=0))-1
    xy=np.floor((q[:,:2]-origin)/res).astype(int)
    shape=tuple(xy.max(axis=0)+11)
    def count(mask):
        return np.bincount(np.ravel_multi_index(xy[mask].T,shape),minlength=np.prod(shape)).reshape(shape)
    floor=count((d<1.3)&(abs(h)<.06))
    obstacles=count((d<1.3)&(h>=.10)&(h<=1.25))
    grid=np.full(shape,205,dtype=np.uint8)
    grid[(floor>=2)&(obstacles==0)]=254
    grid[obstacles>=2]=0
    out.mkdir(exist_ok=True,parents=True)
    with (out/'e05_review.pgm').open('wb') as f:
        f.write(f'P5\n{shape[0]} {shape[1]}\n255\n'.encode())
        f.write(grid.T[::-1].tobytes())
    cfg=dict(image='e05_review.pgm',mode='trinary',resolution=res,origin=[*origin.tolist(),0.],
             negate=0,occupied_thresh=.65,free_thresh=.25)
    (out/'e05_review.yaml').write_text(yaml.safe_dump(cfg))
    print('input_points',input_count,"trajectory_samples",len(o),'local_ground_tiles',len(ground))
    print('R_map_from_pcd',rot.tolist(),'ground_mode_m',round(mode,3))
    print('shape',shape,'free',int((grid==254).sum()),'occupied',int((grid==0).sum()),'unknown',int((grid==205).sum()))
    if not (np.any(grid==0) and np.any(grid==254)):
        raise ValueError('empty projection')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    project(args.root,args.out)
