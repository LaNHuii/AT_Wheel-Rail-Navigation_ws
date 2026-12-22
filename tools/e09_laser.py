"""Build 360 degree scan proxies for the handheld E09 bag (offline only)."""
from pathlib import Path
import argparse
import numpy as np
from cross_session import scan_stream,level_rotation
from e09_motion import indices

def build(bags,out):
    rows=[]
    for i,end,p,g in scan_stream(bags,'E09',indices):
        q=p@level_rotation(g).T
        # Approximate sensor height 1 m on this handheld sequence. Do not use as base_link.
        q=q[(q[:,2]>-.70)&(q[:,2]<.20)]
        angle=np.arctan2(q[:,1],q[:,0])
        bins=np.floor((angle+np.pi)*360/np.pi).astype(int)%720
        ranges=np.full(720,20.)
        np.minimum.at(ranges,bins,np.linalg.norm(q[:,:2],axis=1))
        rows.append([i,end,*ranges])
    np.savez_compressed(out,scans=np.asarray(rows))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('bags',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    build(a.bags.resolve(),a.output)
