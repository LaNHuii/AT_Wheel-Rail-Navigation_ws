"""Ordered handheld sequences. Compare single scans to rolling triples without commanding motion."""
from pathlib import Path
import sys
from contextlib import closing
import sqlite3
import csv
import numpy as np
from check_field_bags import field_config,level,detect_rail_geometry
from gyro_replay import read_imu,cloud,compensate
from wr_rail_perception.rail_geometry import EntranceConfirmation,combine_results


def run(folder,code_filter=(),lateral=None):
    config=field_config()
    if lateral is not None:
        config.use_entry_prior=1
        config.expected_lateral=lateral
    writer=csv.writer(sys.stdout)
    writer.writerow('bag window scans raw_clear blocked confirmed'.split())
    for path in sorted(folder.glob('E*/*.db3')):
        code=path.parent.name[:3]
        if code in ('E05','E09') or (code_filter and code not in code_filter):
            continue
        with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
            ts,w,_,frame=read_imu(db)
            rows=db.execute("select id from messages where topic_id=(select id from topics where name='/livox/lidar') order by id")
            block=[]
            gates=[EntranceConfirmation() for _ in range(3)]
            counts=np.zeros((3,4),int)
            for row, in rows:
                xyz,t=cloud(db,row,frame)
                block.append((xyz,t))
                fused = None
                for j in range(2):
                    if j and len(block)<3:
                        continue
                    pts=xyz
                    if j:
                        times=np.concatenate([v[1] for v in block])
                        pts=np.vstack([v[0] for v in block])
                        block.pop(0)
                        if times.min()<ts[0] or times.max()>ts[-1]:
                            gates[j].reset()
                            continue
                        pts=compensate(pts,times,ts,w)
                    r=detect_rail_geometry(level(pts),config)
                    if j==0:
                        single=r
                    else:
                        fused=combine_results(single,r)
                    counts[j]+=[1,r.detected and not r.blocked,r.blocked,gates[j].accept(r,int(t.max()))]
                r=single if fused is None else fused
                counts[2]+=[1,r.detected and not r.blocked,r.blocked,gates[2].accept(r,int(t.max()))]
            for j,a in enumerate(counts):
                writer.writerow([code,(1,3,'combined')[j],*a])
            sys.stdout.flush()


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('codes',nargs='*')
    parser.add_argument('--lateral',type=float)
    args=parser.parse_args()
    run(args.folder,args.codes,args.lateral)
