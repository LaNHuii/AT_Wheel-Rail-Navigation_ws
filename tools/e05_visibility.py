"""Accumulate low and mid-height line-of-sight evidence separately from endpoints."""
import argparse
from pathlib import Path
import sqlite3
from contextlib import closing
import numpy as np
from scipy.spatial.transform import Rotation
from scipy import ndimage as nd
from gyro_replay import read_imu,cloud,compensate
from project_e05 import load_e05


def accumulate(bags,base,out):
    root=bags.parent/'maps/E05_fastlio_initial'
    o,_,rot=load_e05(root)
    od=np.loadtxt(root/'E05_fastlio_odometry.csv',delimiter=',',skiprows=1)
    times=od[:,0].astype('int64')*10**9+od[:,1].astype('int64')
    rotations=rot@Rotation.from_quat(od[:,5:9]).as_matrix()
    xyz=o+rotations@np.array([-.011,-.02329,.04412])
    base=np.load(base)
    origin=base['origin']
    h=base['hist']
    ground=nd.uniform_filter(h[:,:,12:28].astype(float),size=(11,11,1),mode='constant').argmax(2)*.05-1.375
    ground=nd.median_filter(ground,7)
    wgt=np.zeros((*ground.shape,6),np.uint16)
    db,=bags.glob('E05_*/*.db3')
    # Keep temporal support for separate traversal checks without retaining raw scans.
    first=np.full(ground.shape,-1,np.int32)
    last=first.copy()
    elevated=np.zeros(ground.shape,np.uint16)
    used=0
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        ts,w,_,frame=read_imu(c)
        ids=[x[0] for x in c.execute("SELECT id FROM messages WHERE topic_id="
            "(SELECT id FROM topics WHERE name='/livox/lidar') ORDER BY timestamp,id")]
        for idx,row in enumerate(ids):
            p,t=cloud(c,row,frame)
            end=t.max()
            j=abs(times-end).argmin()
            if not 0<j<len(times)-1 or abs(times[j]-end)>55_000_000 or t.min()<ts[0] or end>ts[-1]:
                continue
            d=np.linalg.norm(p,axis=1)
            mask=(d<5)&(d>.55)
            try:
                a=compensate(np.vstack((p[mask],[0.,0.,0.])),np.append(t[mask],end),ts,w)[:-1]
            except ValueError as e:
                if str(e)=='gap':
                    continue
                raise
            rays=a@rotations[j].T
            v=(xyz[j+1]-xyz[j-1])/((times[j+1]-times[j-1])*1e-9)
            sensor=xyz[j]+(t[mask]-times[j])[:,None]*1e-9*v
            q=rays+sensor
            i,k=np.floor((q[:,:2]-origin)*10).astype(int).T
            z=q[:,2]-ground[i,k]
            for col,good in enumerate((abs(z)<.085,(z>=.115)&(z<.45),(z>=.45)&(z<1.28))):
                wgt[i[good],k[good],col]+=1
            raised=(z>=.115)&(z<1.28)
            ii,kk=i[raised],k[raised]
            unseen=first[ii,kk]<0
            first[ii[unseen],kk[unseen]]=idx
            last[ii,kk]=idx
            elevated[ii,kk]+=1
            # Subsample beams, leave 15 cm at each end and vote once per scan/cell/band.
            take=np.flatnonzero((z>-.25)&(z<1.4))[::4]
            v=rays[take]
            length=np.linalg.norm(v,axis=1)
            dist=np.arange(.2,5,.09)
            b,l=np.nonzero(dist[None,:]<length[:,None]-.15)
            p=sensor[take[b]]+v[b]*(dist[l]/length[b])[:,None]
            i,k=np.floor((p[:,:2]-origin)*10).astype(int).T
            z=p[:,2]-ground[i,k]
            for col,good in enumerate(((z>.09)&(z<.45),(z>=.45)&(z<1.28)),3):
                wgt[i[good],k[good],col]+=1
            obs=q[:,2]-ground[tuple(np.floor((q[:,:2]-origin)*10).astype(int).T)]
            near=(obs>.09)&(obs<1.28)&(d[mask]<1.05)
            ij=np.floor((q[near,:2]-origin)*10).astype(int)
            wgt[ij[:,0],ij[:,1],5]+=1
            used+=1
            if idx%500==0:
                print(idx,used,flush=True)
    np.savez_compressed(out,votes=wgt,ground=ground,origin=origin,used=used,first=first,last=last,elevated=elevated)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('bags',type=Path)
    p.add_argument('base',type=Path)
    p.add_argument('out',type=Path)
    a=p.parse_args()
    accumulate(a.bags.resolve(),a.base,a.out)
