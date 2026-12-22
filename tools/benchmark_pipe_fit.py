#!/usr/bin/env python3
"""Compare the same noisy ray returns before/after fitting the known pipe surface."""
from pathlib import Path
from runpy import run_path
import numpy as np
from wr_rail_perception.rail_geometry import RailGeometryConfig, detect_rail_geometry

root = Path(__file__).resolve().parents[1]
ray_hits = run_path(str(root/'src/wr_gazebo/test/test_greenhouse_scene.py'))['ray_hits']


def config():
    return RailGeometryConfig(roi_min_x=.65,roi_max_x=3.85,roi_half_width=.82,
        minimum_line_points=15,line_distance_threshold=.027,minimum_visible_length=.68,
        maximum_heading=.32,pipe_radius=.025)


if __name__=='__main__':
    cfg=config()
    print('Synthetic 720 x 56 rays, 2 mm range noise. No Gazebo or real sensor measurements.')
    print('entry_m lateral_m yaw_rad pitch_rad lift_m radius_mm detected/30 lateral_abs_p95_mm yaw_abs_p95_mrad')
    for e,d,a,pitch,lift in [(.95,.118,-.077,0.,0.),(.95,-.11,.07,0.,0.),(.95,0.,0.,0.,0.),
                             (.95,-.008,.026,0.,0.),(.2,0.,0.,0.,0.),(-.52,0.,0.,0.,0.),
                             (-3.35,0.,0.,0.,0.),(-.36,-.008,.026,.030,.011)]:
        clouds=[ray_hits(e,d,a,i,pitch,lift) for i in range(30)]
        for radius in (0.,.025):
            cfg.pipe_radius=radius
            results=[detect_rail_geometry(cloud,cfg) for cloud in clouds]
            errors=[(r.lateral_error-d,r.heading-a) for r in results
                    if r.detected and r.confidence>=.62 and not r.blocked]
            p95=np.percentile(np.abs(errors)*1000,95,axis=0) if errors else [np.nan]*2
            print(e,d,a,pitch,lift,int(radius*1000),len(errors),*(round(x,3) for x in p95))
