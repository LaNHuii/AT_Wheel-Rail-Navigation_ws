#!/usr/bin/env python3
"""Offline Livox PointCloud2 and IMU clock audit and matched rotation-only replay."""
import argparse
from contextlib import closing
import csv
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from check_field_bags import detect_rail_geometry, field_config, level


def stamp(m):
    s = m.header.stamp
    return s.sec * 10**9 + s.nanosec


def read_imu(c):
    records = []
    frames = set()
    for data, in c.execute("SELECT data FROM messages WHERE topic_id="
                           "(SELECT id FROM topics WHERE name='/livox/imu') ORDER BY timestamp,id"):
        msg = deserialize_message(data, Imu)
        frames.add(msg.header.frame_id)
        w, a = msg.angular_velocity, msg.linear_acceleration
        records.append((stamp(msg), (w.x,w.y,w.z), (a.x,a.y,a.z)))
    if len(records) < 2 or len(frames) != 1:
        raise ValueError('missing IMU or inconsistent frames')
    ts, w, a = map(np.asarray, zip(*records))
    return ts, w, a, frames.pop()


def cloud(c, row, frame):
    buf = c.execute('SELECT data FROM messages WHERE id=?', (row,)).fetchone()[0]
    m = deserialize_message(buf, PointCloud2)
    fields = {f.name:(f.offset, f.datatype) for f in m.fields}
    if (m.header.frame_id != frame or m.is_bigendian or m.height != 1 or not m.width
            or [fields[k] for k in ('x','y','z')] != [(0,7),(4,7),(8,7)]
            or fields['timestamp'][1] != 8):
        raise ValueError('expected unorganized Livox XYZ and float64 nanoseconds in IMU axes')
    xyz = np.ndarray((m.width,3),'<f4',m.data,0,(m.point_step,4))
    t = np.ndarray((m.width,),'<f8',m.data,fields['timestamp'][0],(m.point_step,))
    if not np.isfinite(t).all() or abs(t.min()-stamp(m)) > 1e6 or not 0 < np.ptp(t) < 2e8:
        raise ValueError('check per-point clock units')
    return xyz, t.astype(np.int64)


def compensate(xyz, point_ns, imu_ns, omega, max_gap_ns=15_000_000):
    """Body angular rates (rad/s) integrated to the last point. No translation."""
    if (not len(point_ns) or xyz.shape != (len(point_ns),3)
            or omega.shape != (len(imu_ns),3) or len(imu_ns) < 2
            or not np.isfinite(omega).all() or not np.isfinite(point_ns).all()
            or not np.isfinite(imu_ns).all() or np.any(np.diff(imu_ns) <= 0)):
        raise ValueError('invalid sample data')
    i = np.searchsorted(imu_ns, point_ns.min(), 'right') - 1
    j = np.searchsorted(imu_ns, point_ns.max(), 'left')
    if i < 0 or j >= len(imu_ns) or i >= j:
        raise ValueError('uncovered')
    t = imu_ns[i:j+1]
    dt = np.diff(t)
    if np.any(dt > max_gap_ns):
        raise ValueError('gap')
    dq = (omega[i:j] + omega[i+1:j+1]) * (dt[:,None] * 0.5e-9)
    poses = np.empty((len(t),3,3))
    poses[0] = np.eye(3)
    for k, step in enumerate(Rotation.from_rotvec(dq).as_matrix()):
        poses[k+1] = poses[k] @ step
    k = np.clip(np.searchsorted(t, point_ns, 'right')-1, 0, len(dt)-1)
    partial = Rotation.from_rotvec(dq[k] * ((point_ns-t[k])/dt[k])[:,None])
    ref = point_ns.argmax()
    start_from_ref = poses[k[ref]] @ partial[ref].as_matrix()
    return np.einsum('nij,nj->ni', (start_from_ref.T @ poses)[k], partial.apply(xyz))


def ground_subset(p):
    # Select the same points for both evaluations from each original frame.
    # Nominal 20-degree pitch and 40 cm height, then a local robust plane.
    a = np.deg2rad(20)
    x = p[:,0]*np.cos(a) + p[:,2]*np.sin(a)
    z = -p[:,0]*np.sin(a) + p[:,2]*np.cos(a)
    mask = (x>.3) & (x<2.0) & (abs(p[:,1])<.95) & (abs(z+.4)<.15)
    for width in (.075,.04):
        if mask.sum() < 100:
            break
        A = np.column_stack([x[mask],p[mask,1],np.ones(mask.sum())])
        resid = z[mask] - A @ np.linalg.lstsq(A,z[mask],rcond=None)[0]
        mask[mask] = abs(resid-np.median(resid)) < width
    return mask


def thickness(p):
    # Median absolute orthogonal residual about one fitted plane in millimetres.
    q = p-p.mean(axis=0)
    normal = np.linalg.eigh(q.T@q)[1][:,0]
    return np.median(abs(q@normal))*1000


def run(db, n, stats, pairs):
    code = db.parent.name[:3]
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        ts,w,a,frame = read_imu(c)
        ids = [r[0] for r in c.execute("SELECT id FROM messages WHERE topic_id="
               "(SELECT id FROM topics WHERE name='/livox/lidar') ORDER BY timestamp,id")]
        dt = np.diff(ts)*1e-6
        if np.any(dt<=0):
            raise ValueError(code+' nonmonotonic IMU clock')
        used = 0
        starts = (range(len(ids)-2) if n is None else
                  np.unique(np.linspace(0,len(ids)-3,min(n,len(ids)//3),dtype=int)))
        for start in starts:
            data = [cloud(c, row, frame) for row in ids[start:start+3]]
            p = np.vstack([f[0] for f in data]).astype(float)
            t = np.concatenate([f[1] for f in data])
            prefix = [code,start+2]
            if not 250e6 < np.ptp(t) < 350e6:
                pairs.writerow(prefix+['scan_gap']+['']*10)
                continue
            try:
                aligned = compensate(p,t,ts,w)
            except ValueError as exc:
                if str(exc) not in ('uncovered','gap'):
                    raise
                pairs.writerow(prefix+[str(exc)]+['']*10)
                continue
            ground = [ground_subset(f[0]) for f in data]
            mask = np.concatenate(ground)
            result = prefix+['ok']
            for points in (p,aligned):
                r = detect_rail_geometry(level(points),field_config())
                value = thickness(points[mask]) if all(m.sum()>=100 for m in ground) else ''
                result += [value,int(r.detected)]+([r.spacing,r.heading,int(r.blocked)] if r.detected else ['']*3)
            pairs.writerow(result)
            used += 1
        stats.writerow([code,len(ids),len(ts),np.median(dt),np.max(dt),sum(dt>15),
                        np.median(np.linalg.norm(a,axis=1)),
                        np.percentile(np.linalg.norm(w,axis=1),95),used])
        print(code,used,'valid windows',flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--samples',type=int,default=25)
    parser.add_argument('--all-windows',action='store_true',help='sliding 3-frame windows, stride 1')
    parser.add_argument('--codes',nargs='+',help='only selected bags, for example E07 E10')
    args = parser.parse_args()
    files = sorted(args.bags.glob('E*/*.db3'))
    if args.codes:
        files = [p for p in files if p.parent.name[:3] in args.codes]
        if {p.parent.name[:3] for p in files} != set(args.codes):
            parser.error('missing requested bags')
    if not files or args.samples < 1:
        parser.error('need E-series bags and a positive sample count')
    args.output.mkdir(parents=True,exist_ok=False)
    with (args.output/'imu.csv').open('w',newline='') as s, (args.output/'paired.csv').open('w',newline='') as f:
        stats,pairs = csv.writer(s),csv.writer(f)
        stats.writerow('bag scans imu median_dt_ms max_dt_ms gaps_gt_15ms accel_norm_raw_median gyro_norm_p95_rad_s used'.split())
        pairs.writerow(['bag','end_index','status']+[prefix+key for prefix in ('raw_','rot_')
                       for key in ('plane_mm','candidate','spacing_m','heading_rad','blocked')])
        for db in files:
            run(db,None if args.all_windows else args.samples,stats,pairs)
            s.flush()
            f.flush()


if __name__ == '__main__':
    main()
