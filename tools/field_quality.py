"""Read completed ROS2 SQLite bags, including file-zstd. No ROS graph or data writes."""
import argparse
from collections import defaultdict
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import struct
import subprocess
from tempfile import TemporaryDirectory
import numpy as np
import yaml


def inspect_bag(folder,vehicle=False):
    info=yaml.safe_load((folder/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if info['storage_identifier']!='sqlite3' or info.get('compression_mode','') not in ('','file'):
        raise ValueError('expected sqlite3, raw or file compression')
    times=defaultdict(list)
    invalid=defaultdict(int)
    total=0
    for name in info['relative_file_paths']:
        src=folder/name
        if src.resolve().parent!=folder.resolve() or not src.is_file():
            raise ValueError('invalid split bag file')
        with TemporaryDirectory() as tmp:
            if src.suffix=='.zstd' or src.suffix=='.zst':
                dst=Path(tmp)/'split.db3'
                subprocess.run(['zstd','-qd',str(src.resolve()),'-o',str(dst)],check=True)
                src=dst
            with closing(sqlite3.connect(src.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
                for topic,kind,stamp,data in db.execute(
                        'SELECT t.name,t.type,m.timestamp,substr(m.data,1,12) FROM messages m '
                        'JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
                    total+=1
                    # Only parse CDR1 messages known to begin with a Header.
                    if kind in ('sensor_msgs/msg/PointCloud2','sensor_msgs/msg/Imu','livox_ros_driver2/msg/CustomMsg',
                                'nav_msgs/msg/Odometry','wr_interfaces/msg/ChassisState','wr_interfaces/msg/ReverseExitEvidence'):
                        if len(data)<12 or data[:2] not in (b'\0\1',b'\0\0'):
                            invalid[topic]+=1
                            continue
                        sec,ns=struct.unpack_from(('<' if data[1] else '>')+'iI',data,4)
                        stamp=sec*10**9+ns
                        if ns>=10**9 or stamp<=0:
                            invalid[topic]+=1
                            continue
                    times[topic].append(stamp)
    issues=[]
    if total!=info['message_count']:
        issues.append('message_count')
    if invalid:
        issues.append('invalid_headers')
    required=['/livox/lidar','/livox/imu' if times.get('/livox/imu') else '/imu/data_raw']
    if vehicle:
        required+=['/chassis_state','/wheel/odometry']
        if not times.get('/tf_static'):
            issues.append('missing /tf_static')
    stats={}
    for topic in required:
        a=np.array(times[topic],dtype=np.int64)
        if len(a)<2:
            issues.append('missing or short '+topic)
            continue
        dt=np.diff(a)*1e-9
        stats[topic]=dict(samples=len(a),max_gap_ms=round(1000*max(dt),3),
                          median_ms=round(1000*np.median(dt),3),nonincreasing=int(sum(dt<=0)))
        if min(dt)<=0 or max(dt)>min(.30,4*np.median(dt)):
            issues.append('timing '+topic)
    if len(stats)==len(required):
        imu=np.sort(np.array(times[required[1]],dtype=np.int64))
        lidar=np.array(times[required[0]],dtype=np.int64)
        i=np.searchsorted(imu,lidar)
        nearest=np.minimum(abs(lidar-imu[np.maximum(0,i-1)]),abs(lidar-imu[np.minimum(len(imu)-1,i)]))
        stats['nearest_imu_p99_ms']=round(np.percentile(nearest,99)/1e6,3)
        if stats['nearest_imu_p99_ms']>20:
            issues.append('imu_alignment')
        if vehicle:
            for k in required[2:]:
                if times[k][0]>min(lidar)+300000000 or times[k][-1]<max(lidar)-300000000:
                    issues.append('coverage '+k)
    return dict(messages=total,invalid=dict(invalid),timing=stats,issues=issues,vehicle=vehicle,
                topics={k:len(v) for k,v in times.items()},approved_for_robot=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--vehicle',action='store_true')
    args=p.parse_args()
    result=inspect_bag(args.folder,args.vehicle)
    print(json.dumps(result,indent=2))
    raise SystemExit(2 if result['issues'] else 0)
