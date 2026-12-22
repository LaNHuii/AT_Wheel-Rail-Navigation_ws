"""Compare consecutive pose pairs with local scan motion, without map feedback."""
import csv
from pathlib import Path
import sys
import numpy as np
from e09_audit import difference, advance, matrix


def compare(a,b,local_a,local_b,length):
    jump = difference(a,b)[0]
    residual,angle = difference(advance(a,local_a,local_b),b)
    return jump,length,jump-length,residual,angle


def segments(folder):
    motion = np.loadtxt(folder/'motion.csv',delimiter=',',skiprows=1)
    poses = np.loadtxt(folder/'poses.csv',delimiter=',',skiprows=1,usecols=[0,5,6,7,*range(12,21)])
    if (len(poses)!=12 or not np.isfinite(poses).all() or not np.isfinite(motion).all()
            or np.any(np.diff(motion[:,0])<=0) or np.any(np.diff(poses[:,0])<=0)
            or not set(poses[:,0])<=set(motion[:,0])):
        raise ValueError('invalid replay')
    local = {x[0]:np.vstack((x[5:].reshape(3,4),[0,0,0,1])) for x in motion}
    mapped = [matrix(x[4:].reshape(3,3),x[1:4]) for x in poses]
    with (folder/'segments.csv').open('x',newline='') as f:
        out = csv.writer(f)
        out.writerow('from_query to_query jump_xy_m path_3d_m excess_m residual_xy_m residual_deg'.split())
        for i,(a,b) in enumerate(zip(mapped,mapped[1:])):
            j,k = poses[i:i+2,0]
            length = motion[(motion[:,0]>j)&(motion[:,0]<=k),4].sum()
            out.writerow([i+1,i+2,*compare(a,b,local[j],local[k],length)])

if __name__=='__main__':
    segments(Path(sys.argv[1]))
