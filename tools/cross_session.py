"""E05 map -> independent E09 queries. Offline diagnostics, no initial pose, no TF."""
import argparse
from contextlib import closing
import csv
import ctypes as ct
from pathlib import Path
import sqlite3
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
from gyro_replay import read_imu, cloud, compensate
from project_e05 import load_e05


class Native:
    def __init__(self):
        self.lib = ct.CDLL(str(Path(__file__).resolve().parents[1]/'log/field_registration.so'))
        arr = np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')
        self.lib.describe.argtypes = [arr,ct.c_int,arr]
        self.lib.rank_candidates.argtypes = [arr,arr,ct.c_int,arr]
        self.lib.refine.argtypes = [arr,ct.c_int,arr,ct.c_int,arr]

    def descriptor(self,p):
        out = np.empty(80)
        if not self.lib.describe(np.ascontiguousarray(p,dtype=float),len(p),out):
            raise RuntimeError('descriptor failed')
        return out

    def rank(self,q,db):
        out = np.empty((len(db),3))
        if not self.lib.rank_candidates(q,db,len(db),out):
            raise RuntimeError('ranking failed')
        return out

    def refine(self,p,target):
        out = np.empty((4,4))
        if self.lib.refine(np.ascontiguousarray(p,dtype=float),len(p),
                           np.ascontiguousarray(target,dtype=float),len(target),out):
            return out[:3,:3],out[:3,3]
        return None


def scan_stream(bags,code,indices):
    db, = bags.glob(code+'_*/*.db3')
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        ts,w,a,frame = read_imu(c)
        ids = [row[0] for row in c.execute("SELECT id FROM messages WHERE topic_id="
               "(SELECT id FROM topics WHERE name='/livox/lidar') ORDER BY timestamp,id")]
        for idx in indices(len(ids)):
            p,t = cloud(c,ids[idx],frame)
            dist = np.linalg.norm(p,axis=1)
            mask = (dist>.55)&(dist<18.)
            if mask.sum()<500:
                raise ValueError(f'insufficient scan {code}/{idx}')
            end = t[mask].max()
            points = compensate(p[mask],t[mask],ts,w)
            # Gravity estimate over the preceding 0.4 s in end-of-scan axes.
            keep = (ts>=end-400_000_000)&(ts<end)
            gravity = compensate(np.vstack([a[keep],[0.,0.,0.]]),
                                 np.append(ts[keep],end),ts,w)[:-1].mean(axis=0)
            if not .65 < np.linalg.norm(gravity) < 1.35:
                raise ValueError('check acceleration units and coverage')
            yield idx,end,points,gravity


def level_rotation(g):
    u = g/np.linalg.norm(g)
    axis = np.cross(u,[0.,0.,1.])
    length = np.linalg.norm(axis)
    if length<1e-8:
        return np.diag([1.,np.sign(u[2]),np.sign(u[2])])
    return Rotation.from_rotvec(axis*np.arctan2(length,u[2])/length).as_matrix()


def yaw(a):
    return Rotation.from_rotvec([0.,0.,a]).as_matrix()


def database(bags,root,rot,api):
    od = np.loadtxt(root/'E05_fastlio_odometry.csv',delimiter=',',skiprows=1)
    times = od[:,0].astype('int64')*10**9+od[:,1].astype('int64')
    if np.any(np.diff(times)<=0):
        raise ValueError('nonmonotone E05 poses')
    desc,poses = [],[]
    for idx,end,p,g in scan_stream(bags,'E05',lambda n:range(5,n-2,8)):
        j = np.argmin(abs(times-end))
        if abs(times[j]-end)>55_000_000:
            continue
        r = rot @ Rotation.from_quat(od[j,5:9]).as_matrix()
        # Use the mapping run's body-to-LiDAR translation, no E09 trajectory.
        t = rot @ od[j,2:5] + r @ [-.011,-.02329,.04412]
        angle = np.arctan2(r[1,0],r[0,0])
        desc.append(api.descriptor(p @ (yaw(-angle) @ r).T))
        poses.append([*t,angle])
    if len(desc)<10:
        raise ValueError('E05 clock mismatch or insufficient map observations')
    return np.array(desc),np.array(poses)


def coarse(tree,p,r,t):
    for _ in range(10):
        x = p @ r.T+t
        d,ids = tree.query(x,distance_upper_bound=1.2)
        good = d<1.2
        if good.sum()<80:
            break
        u,v = x[good],tree.data[ids[good]]
        weight = (1/(.04+d[good]**2))[:,None]
        weight /= weight.sum()
        a,b = (u*weight).sum(0),(v*weight).sum(0)
        left,_,right = np.linalg.svd(((u-a)*weight).T@(v-b))
        delta = right.T @ left.T
        if np.linalg.det(delta)<0:
            break
        r,t = delta@r,delta@(t-a)+b
    return r,t


def overlap(tree,p,r,t):
    d = tree.query(p@r.T+t,distance_upper_bound=.30)[0]
    return float(np.mean(d<.20))


class VoxelSearch:
    """Map evidence near surveyed route samples. No E09 pose or route order is used."""
    resolution = .30

    def __init__(self,points,poses):
        self.origin = poses[:,:3].min(0)-[19,19,2]
        hi = poses[:,:3].max(0)+[19,19,6]
        shape = np.ceil((hi-self.origin)/self.resolution).astype(int)
        cells = np.ones(shape,dtype=bool)
        keep = np.all((points>=self.origin)&(points<hi),axis=1)
        idx = ((points[keep]-self.origin)/self.resolution).astype(int)
        cells[tuple(idx.T)] = False
        d = distance_transform_edt(cells)
        self.value = np.exp(-.5*(d/1.3)**2).astype(np.float32)
        self.poses = poses[:,:3]
        self.angles = np.arange(60)*np.pi/30
        self.rotations = np.stack([yaw(a) for a in self.angles])

    def proposals(self,p):
        q = p[(p[:,2]>.0)&(p[:,2]<5)&(np.linalg.norm(p,axis=1)<14.)][:384]
        if len(q)<50:
            return []
        # Exclude ground so it cannot dominate votes for all rows.
        rotated = (q@self.rotations.transpose(0,2,1))/self.resolution
        scores = []
        for pos in self.poses:
            xyz = (rotated+(pos-self.origin)/self.resolution).astype(np.int32)
            scores.append(self.value[xyz[:,:,0],xyz[:,:,1],xyz[:,:,2]].mean(axis=1))
        scores = np.asarray(scores)
        selected = []
        for j in np.argsort(-scores.max(axis=1)):
            if all(np.linalg.norm(self.poses[j]-self.poses[k])>1.5 for k,_ in selected):
                selected.append((int(j),self.rotations[scores[j].argmax()]))
                if len(selected)==10:
                    break
        return selected


def locate(api,tree,desc,poses,p,voxel=None):
    # Disjoint query points for fitting and verification. No ground-truth claim.
    order = np.random.default_rng(19).permutation(len(p))
    verify = p[order[::4]][:2500]
    fit = p[order[np.arange(len(order))%4!=0]][:2000]
    score = api.rank(api.descriptor(fit),desc)
    ranked = np.argsort(score[:,0]+3*(1-score[:,1]))
    starts,rough = [],[]
    for j in ranked:
        t = poses[j,:3]
        if any(np.linalg.norm(t-old)<1.5 for old in starts):
            continue
        starts.append(t)
        r = yaw(poses[j,3]+score[j,2])
        r,t = coarse(tree,fit[:600],r,t)
        rough.append((overlap(tree,fit,r,t),int(j),r,t))
        if len(starts)>=10:
            break
    split = len(rough)
    if voxel is not None:
        for j,r in voxel.proposals(fit):
            r,t = coarse(tree,fit[:600],r,poses[j,:3])
            rough.append((overlap(tree,fit,r,t),j,r,t))
    refined = []
    # Keep each retrieval branch's own shortlist, including polar-only challengers.
    for pool in (rough[:split],rough[split:]):
        refined.extend(refine_pool(api,tree,fit,verify,poses,pool))
    return sorted(refined,key=lambda x:-x[0])


def refine_pool(api,tree,fit,verify,poses,pool):
    refined = []
    for _,j,r,t in sorted(pool,key=lambda x:-x[0]):
        if any(np.linalg.norm(t-prev[3])<1.0 and np.trace(r@prev[2].T)>2.96 for prev in refined):
            continue
        local = tree.data[tree.query_ball_point(t,19.)]
        result = api.refine(fit@r.T+t,local[::3])
        if result is None:
            continue
        dr,dt = result
        r,t = dr@r,dr@t+dt
        if np.linalg.norm(t-poses[j,:3])>3 or r[2,2]<.94:
            continue
        refined.append((overlap(tree,verify,r,t),j,r,t))
        if len(refined)==3:
            break
    return refined


def challenger(results):
    if not results:
        return None
    _,_,r,pos = results[0]
    for row in results[1:]:
        if np.linalg.norm(row[3]-pos)>2 or np.trace(r.T@row[2]) < 1+2*np.cos(np.deg2rad(30)):
            return row
    return None


def decision(results):
    if not results:
        return 'no_fit',None
    best,_,_,pos = results[0]
    rival = challenger(results)
    alt = rival[0] if rival else None
    if best<.65:
        return 'weak',alt
    if alt is None:
        return 'uncompared',None
    return ('ambiguous' if best-alt<.10 else 'review'),alt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--queries',type=int,default=12)
    parser.add_argument('--polar-only',action='store_true')
    parser.add_argument('--full-pose',action='store_true',help='append best rotation matrix for motion audit')
    args = parser.parse_args()
    if args.queries<1:
        parser.error('queries must be positive')
    api = Native()
    bags = args.bags.resolve()
    root = bags.parent/'maps/E05_fastlio_initial'
    _,q,rot = load_e05(root)
    tree = cKDTree(q)
    desc,poses = database(bags,root,rot,api)
    print('E05 descriptors',len(desc),flush=True)
    voxel = None if args.polar_only else VoxelSearch(q,poses)
    with args.output.open('x',newline='') as f:
        out = csv.writer(f)
        extra = [f'r{i}{j}' for i in range(3) for j in range(3)] if args.full_pose else []
        out.writerow('e09_index state overlap other_overlap e05_key x_m y_m z_m yaw_rad other_x_m other_y_m other_yaw_rad'.split()+extra)
        for i,_,p,g in scan_stream(bags,'E09',lambda n:np.unique(np.linspace(6,n-3,args.queries,dtype=int))):
            results = locate(api,tree,desc,poses,p@level_rotation(g).T,voxel)
            state,alt = decision(results)
            if results:
                s,j,r,t = results[0]
                rival = challenger(results)
                second = [*rival[3][:2],np.arctan2(rival[2][1,0],rival[2][0,0])] if rival else ['']*3
                out.writerow([i,state,s,alt,j,*t,np.arctan2(r[1,0],r[0,0]),*second]+(list(r.ravel()) if extra else []))
            else:
                out.writerow([i,state]+['']*(10+len(extra)))
            f.flush()


if __name__=='__main__':
    main()
