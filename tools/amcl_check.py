"""AMCL forward/backward repeatability diagnostics; no ground truth."""
import argparse
import ctypes as ct
from pathlib import Path
import numpy as np
from e05_plan import ROOT
from return_route import visibility


def replay(grid,origin,scans,odom,initial,seed,alpha=.2):
    data=np.ascontiguousarray(grid.T,dtype=np.uint8)
    n=len(odom)
    if scans.shape!=(n,720) or odom.shape!=(n,3) or initial.shape!=(3,):
        raise ValueError('invalid AMCL data')
    api=ct.CDLL(str(ROOT/'log/amcl_replay.so')).wr_amcl
    arr=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')
    api.argtypes=[ct.c_int,ct.c_int,ct.c_double,ct.c_double,ct.c_void_p,ct.c_int,
                  arr,arr,arr,ct.c_int,ct.c_double,arr]
    out=np.full((n,7),np.nan)
    result=api(*grid.shape,*origin,data.ctypes.data,n,
               *[np.ascontiguousarray(x,dtype=float) for x in (scans,odom,initial)],seed,alpha,out)
    if result or not np.isfinite(out).all():
        raise ValueError(f'invalid AMCL result {result}')
    return out


def run(folder,alpha=.2):
    source=ROOT/'docs/evidence/e09_20261222'
    d=np.load(folder/'views.npz')
    grid=visibility(d['votes'],.20)
    lasers=np.load(folder/'laser.npz')['scans']
    motion=np.loadtxt(source/'motion.csv',delimiter=',',skiprows=1)
    if not np.array_equal(lasers[:,:2],motion[:,:2]):
        raise ValueError('timestamp mismatch')
    anchors=np.loadtxt(source/'poses.csv',delimiter=',',skiprows=1,usecols=[5,6,8])
    od=np.c_[motion[:,8],motion[:,12],np.arctan2(motion[:,9],motion[:,5])]
    results=[]
    for seed in (19,31,53):
        tracks=[]
        for step,i in [(1,0),(-1,-1)]:
            x=replay(grid,d['origin'],lasers[::step,2:],od[::step],anchors[i],seed,alpha)[::step]
            tracks.append(x)
        a,b=tracks
        dist=np.linalg.norm(a[:,:2]-b[:,:2],axis=1)
        angle=np.abs(np.angle(np.exp(1j*(a[:,2]-b[:,2]))))
        good=(dist<=1)&(angle<=np.deg2rad(12))
        print(seed,'median/p95',np.percentile(dist,[50,95]),'agree',good.sum(),len(dist),flush=True)
        results.append(np.column_stack((motion[:,0],np.full(len(a),seed),a,b,dist,angle,good)))
    fields='x y yaw var_x var_y var_yaw weight'.split()
    header=['index','seed']+[s+k for s in ('f_','r_') for k in fields]+['gap_m','angle_rad','agree']
    np.savetxt(folder/f"amcl_{alpha}.csv",np.vstack(results),delimiter=',',header=','.join(header),comments='',fmt='%.9g')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument("--sweep",action="store_true")
    a=p.parse_args()
    for alpha in ([.2,.02,.002,.0002] if a.sweep else [.2]):
        print("alpha",alpha)
        run(a.folder,alpha)
