"""Assemble route verification, localization conflicts and field checks. No hardware output."""
import argparse
import csv
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np
from rectangle_route import persistent_map,visibility,extents,search,RES
from e05_plan import costs,radius,plan


def read(folder,name):
    return np.loadtxt(folder/name,delimiter=',',skiprows=1,ndmin=2)


def report(folder):
    d=np.load(folder/'temporal.npz')
    origin=d['origin']
    grid=persistent_map(d)
    disputes=read(folder,'revisit.csv')
    all_hits=grid.copy()
    all_hits[tuple(np.floor((disputes[:,:2]-origin)/RES).astype(int).T)]=0
    start=np.array([17.65,40.35])
    end=np.zeros(2)
    cases=[('review',grid),('block_all_disputed',all_hits),('strict_016',visibility(d['votes'],.16))]
    with (folder/'robustness.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['map','Smac2D_circle','NavFn_circle','fixed_0_pad08','fixed_0_pad09'])
        for name,g in cases:
            cost=costs(g,radius())
            xy=[np.floor((p-origin)/RES).astype(int) for p in (start,end)]
            w.writerow([name,*[int(len(plan(cost,*xy,i))>0) for i in (0,1)],
                        *[int(search(g,origin,0.,extents(),pad,start,end) is not None) for pad in (.08,.09)]])
    route=read(folder,'fixed_trace.csv')
    seq=read(folder,'wide/sequence.csv')
    rejected=seq[:,11]==0
    meta={'offline_only':True,'approved_for_robot':False,'map_vote_frames':int(d['used']),
          'review_cells':len(disputes),'repeated_cells':int(disputes[:,-1].sum()),
          'query_count':len(seq),'sequence_rejected':int(rejected.sum()),
          'separation_median_m':float(np.median(seq[:,9])),
          'separation_p95_m':float(np.percentile(seq[:,9],95))}
    (folder/'status.json').write_text(json.dumps(meta,indent=2)+'\n')
    plt.rcParams['font.family']=['Noto Sans CJK JP','DejaVu Sans']
    fig=plt.figure(figsize=(13,7.2),layout='constrained')
    gs=fig.add_gridspec(2,2,width_ratios=[1.3,1])
    ax=fig.add_subplot(gs[:,0]); zoom=fig.add_subplot(gs[0,1]); line=fig.add_subplot(gs[1,1])
    for a in (ax,zoom):
        a.imshow(np.select([grid==0,grid==205],[0,1],default=2).T,
                 cmap=ListedColormap(['#445971','#e1e7ed','#ffffff']),interpolation='nearest',
                 extent=[origin[0],origin[0]+RES*grid.shape[0],origin[1],origin[1]+RES*grid.shape[1]],
                 origin='lower')
        a.plot(route[:,1],route[:,2],color='#008478',lw=2.3,label='四舵轮回放轨迹')
        a.set(xlabel='X (m)',ylabel='Y (m)')
    ax.set(xlim=(-9,36),ylim=(-3,46),title='E05 试验地图  |  固定朝向返航')
    ax.scatter(*start,c='#0c5561',s=50,label='测试起点')
    ax.scatter(0,0,c='#d24e22',s=125,marker='*',label='未标定原点')
    ax.add_patch(plt.Rectangle((16,5.9),4,3,fill=False,color='#cb4e21',lw=1.5))
    ax.legend(loc='upper left',frameon=False,fontsize=9)
    zoom.set(xlim=(16.15,19.65),ylim=(5.95,8.65),title='争议区  |  6 格重复回波按障碍处理')
    for val,color,lab in [(1,'#bc401e','重复回波'),(0,'#f1b325','仍需核验')]:
        q=disputes[disputes[:,-1]==val]
        zoom.scatter(q[:,0],q[:,1],s=32,c=color,marker='s',label=lab)
    zoom.legend(frameon=False,loc='upper right',fontsize=8)
    line.plot(seq[:,0],seq[:,9],color='#075677',lw=1.7)
    line.fill_between(seq[:,0],0,seq[:,9],where=rejected,color='#e5a183',alpha=.6)
    line.axhline(1,color='#c64c29',ls='--',lw=1,label='1 m 一致性门限')
    line.set(xlabel='E09 原始帧序号',ylabel='两次估计相距 (m)',ylim=(0,None),
             title='E09 独立复核  |  橙色区间不采信')
    line.legend(frameon=False,fontsize=9)
    fig.savefig(folder/'return_review.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    report(parser.parse_args().folder)
