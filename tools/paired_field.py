#!/usr/bin/env python3
"""Same end frames, preprocessing, and detector thresholds; no reference labels."""
import argparse
import csv
from pathlib import Path
import sys
import numpy as np
from check_field_bags import frames, field_config, level, detect_rail_geometry


def evaluate(folder, samples, out):
    cfg=field_config()
    writer=csv.writer(out)
    writer.writerow(['bag','end_index','frames','candidate','blocked','spacing_m','lateral_m','heading_rad','confidence'])
    bags=sorted(folder.glob('E*/*.db3'))
    if not bags:
        raise ValueError('No E-series ROS 2 sqlite bags found')
    for db in bags:
        for start,block in frames(db,samples,5,separate=True):
            for count in (1,3,5):
                cloud=np.vstack(block[-count:])
                r=detect_rail_geometry(level(cloud),cfg)
                writer.writerow([db.parent.name[:3],start+4,count,int(r.detected)]+(
                    [int(r.blocked),r.spacing,r.lateral_error,r.heading,r.confidence]
                    if r.detected else ['']*5))
        out.flush()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags',type=Path)
    parser.add_argument('--samples',type=int,default=25)
    args=parser.parse_args()
    if args.samples<1:
        parser.error('samples must be positive')
    evaluate(args.bags,args.samples,sys.stdout)
