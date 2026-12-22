"""Offline E09 scan-to-E05 robust plane matching with independent endpoint seeds."""
from pathlib import Path
import argparse
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from cross_session import scan_stream, level_rotation, overlap
from project_e05 import load_e05
from e09_audit import advance,difference
from e09_motion import matrix, indices

SOURCE=Path(__file__).resolve().parents[1]/'docs/evidence/e09_20261222'


def update(tree,fit,pose):
    for k in range(6):
        points=fit@pose[:3,:3].T+pose[:3,3]
        d,idx=tree.query(points,k=6,distance_upper_bound=.45)
        ok=(d[:,-1]<.45)&(d[:,0]<.32)
        if ok.sum()<100:
            return None
        nearby=tree.data[idx[ok]]
        mean=nearby.mean(1)
        centered=nearby-mean[:,None,:]
        val,basis=np.linalg.eigh(centered.transpose(0,2,1)@centered)
        good=(val[:,1]>1e-4)&(val[:,0]<.2*val[:,1])
        if good.sum()<80:
            return None
        normals=basis[good,:,0]
        q=points[ok][good]
        residual=((mean[good]-q)*normals).sum(1)
        weight=1/(1+(residual/.065)**2)
        J=np.c_[np.cross(q-pose[:3,3],normals),normals]
        JT=J.T*weight
        dx=np.linalg.solve(JT@J+np.diag([4,4,4,1,1,1]),JT@residual)
        pose=matrix(Rotation.from_rotvec(dx[:3]).as_matrix()@pose[:3,:3],pose[:3,3]+dx[3:])
        if np.linalg.norm(dx)<.001:
            break
    return pose


def track(tree,scans,motion,anchor,order):
    result={}
    last=order[0]
    pose=anchor
    for i in order:
        prior=advance(pose,motion[last],motion[i])
        fit,check,_=scans[i]
        candidate=update(tree,fit,prior)
        accepted=False
        if candidate is not None:
            shift,angle=difference(candidate,prior)
            accepted=(shift<.35 and angle<6 and abs(candidate[2,3]-prior[2,3])<.25
                      and overlap(tree,check,candidate[:3,:3],candidate[:3,3])>=.60)
        pose=candidate if accepted else prior
        result[i]=(pose,accepted,overlap(tree,check,pose[:3,:3],pose[:3,3]))
        last=i
    return result


def run(bags,out):
    raw=np.loadtxt(SOURCE/'motion.csv',delimiter=',',skiprows=1)
    motion={int(x[0]):np.vstack((x[5:].reshape(3,4),[0,0,0,1])) for x in raw}
    stamps=dict(raw[:,:2])
    poses=np.loadtxt(SOURCE/'poses.csv',delimiter=',',skiprows=1,usecols=[5,6,7,*range(12,21)])
    anchors=[matrix(x[3:].reshape(3,3),x[:3]) for x in poses[[0,-1]]]
    scans={}
    for i,t,p,g in scan_stream(bags,'E09',indices):
        if abs(int(t)-int(stamps[i]))>512:
            raise ValueError('E09 timestamp mismatch')
        subset=np.random.default_rng(i+53).permutation(len(p))[:3250]
        a=p[subset]@level_rotation(g).T
        scans[i]=(a[:1250],a[1250:2250],a[2250:])
    if list(scans)!=list(motion):
        raise ValueError('incomplete scan sequence')
    _,map_points,_=load_e05(bags.parent/'maps/E05_fastlio_initial')
    tree=cKDTree(map_points)
    f,b=[track(tree,scans,motion,a,list(scans)[::step]) for a,step in zip(anchors,[1,-1])]
    from e09_sequence import audit
    audit(scans,(f,b),tree,out.with_name("sequence.csv"))
    rows=[]
    for i in scans:
        left,right=f[i][0],b[i][0]
        gap,angle=difference(left,right)
        rows.append([i,*left[:3,3],*right[:3,3],gap,angle,*f[i][1:],*b[i][1:],
                     int(gap<=1 and angle<=12 and f[i][1] and b[i][1])])
    data=np.array(rows)
    np.savetxt(out,data,delimiter=',',comments='',fmt='%.9g',
        header='index,fx,fy,fz,rx,ry,rz,gap_m,angle_deg,f_used,f_overlap,r_used,r_overlap,agree')
    print('median p95 gap',np.percentile(data[:,7],[50,95]),'agree',data[:,-1].sum(),
          'rejections',len(rows)-data[:,9].sum(),len(rows)-data[:,11].sum())


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('bags',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    run(a.bags.resolve(),a.output)
