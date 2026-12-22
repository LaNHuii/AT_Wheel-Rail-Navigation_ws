#!/usr/bin/python3
"""只读抽样 rosbag2，核查几何检测输出。没有逐帧真值，检测率不是准确率。"""
import argparse
import csv
import math
from pathlib import Path
import sqlite3
import sys
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/wr_rail_perception'))
from wr_rail_perception.rail_geometry import detect_rail_geometry, RailGeometryConfig

def level(points):
    # 从名义20°出发，由局部低平面细化手持安装角；不假定外参已标定。
    a = math.radians(20)
    c, s = math.cos(a), math.sin(a)
    p = points @ np.array([[c,0,-s],[0,1,0],[s,0,c]])
    p = p[np.isfinite(p).all(axis=1) & (p[:,0]>.15) & (p[:,0]<4) & (abs(p[:,1])<1.4)]
    if len(p)<100:
        return p
    A = np.column_stack((p[:,:2],np.ones(len(p))))
    z = p[:,2]
    # 多候选平面，避免把轨顶或作物当作地面。
    ids = np.flatnonzero((z>-.8)&(z<-.18))
    best, plane = 0, np.array([0.,0.,-.4])
    if len(ids)>20:
        for triple in np.random.default_rng(1).choice(ids,(80,3)):
            try:
                w = np.linalg.solve(A[triple],z[triple])
            except np.linalg.LinAlgError:
                continue
            if abs(w[0])>.25 or abs(w[1])>.20 or not -.75<w[2]<-.18:
                continue
            score = np.count_nonzero(abs(A@w-z)<.013)
            if score>best:
                best,plane = score,w
        for width in (.025,.016):
            valid = abs(A@plane-z)<width
            if valid.sum()>20:
                plane = np.linalg.lstsq(A[valid],z[valid],rcond=None)[0]
    p[:,2] = z-A@plane-.253
    return p

def frames(db,n,window=5,*,separate=False):
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        ids = [r[0] for r in con.execute("select id from messages where topic_id=(select id from topics where name='/livox/lidar') order by timestamp")]
        def read(i):
            buf = con.execute('select data from messages where id=?',(ids[i],)).fetchone()[0]
            m = deserialize_message(buf,PointCloud2)
            assert not m.is_bigendian and [(f.name,f.offset,f.datatype) for f in m.fields[:3]]==[('x',0,7),('y',4,7),('z',8,7)]
            return np.ndarray((m.height,m.width,3),dtype='<f4',buffer=m.data,strides=(m.row_step,m.point_step,4)).reshape(-1,3)

        for i in np.unique(np.linspace(0,len(ids)-window,min(n,len(ids)//window),dtype=int)):
            block=[read(j) for j in range(i,i+window)]
            yield i,block if separate else np.vstack(block)

def field_config():
    return RailGeometryConfig(
                minimum_line_points=30, minimum_visible_length=.7, rail_min_height=.023,
                rail_max_height=.155, spacing_tolerance=.10, maximum_heading=.35,
                maximum_parallel_error=.08, obstacle_min_height=.17, ransac_iterations=180)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--single-frame',action='store_true')
    p.add_argument('bags',type=Path)
    p.add_argument('--samples',type=int,default=25)
    a=p.parse_args()
    out=csv.writer(sys.stdout)
    out.writerow(['bag','index','detected','blocked','spacing_m','offset_m','heading_rad','visible_m','confidence'])
    for db in sorted(a.bags.glob('E*/*.db3')):
        for i,xyz in frames(db,a.samples,1 if a.single_frame else 5):
            cfg=None if a.single_frame else field_config()
            r=detect_rail_geometry(level(xyz),cfg)
            out.writerow([db.parent.name[:3],i,int(r.detected),int(r.blocked)]+([round(v,5) for v in (r.spacing,r.lateral_error,r.heading,r.visible_length,r.confidence)] if r.detected else ['']*5))
        sys.stdout.flush()

if __name__=='__main__':
    main()
