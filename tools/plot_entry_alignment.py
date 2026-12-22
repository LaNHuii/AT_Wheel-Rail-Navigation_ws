#!/usr/bin/python3
"""Reconstruct signed errors from recorded point-cloud estimates, not simulator poses."""
import csv
from pathlib import Path
import math
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from wr_rail_controller.greenhouse import rail_offsets,aligned_for_entry

def plot(path):
    records=[]
    with path.open() as f:
        for row in csv.DictReader(f):
            t=float(row['sim_s'])
            if not 46.<=t<=74.65 or row['rail_status']!='1':
                continue
            dy,yaw=float(row['dy_m']),float(row['yaw_rad'])
            front,rear,ahead=rail_offsets(dy,yaw)
            records.append([t,math.degrees(yaw),front*1000,rear*1000,ahead*1000,
                            int(aligned_for_entry(dy,yaw))])
    target=path.with_name('alignment_'+path.stem.split('_')[-1])
    with target.with_suffix('.csv').open('w') as out:
        w=csv.writer(out)
        w.writerow(('sim_s','heading_deg','front_mm','rear_mm','ahead_mm','single_sample_ok'))
        w.writerows([[round(v,3) for v in row] for row in records])
    t,yaw,front,rear,ahead,_=zip(*records)
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig,(ax,bx)=plt.subplots(2,1,figsize=(10.5,6.2),sharex=True,gridspec_kw={'height_ratios':[2,1]})
    fig.subplots_adjust(left=.105,right=.95,top=.79,bottom=.12,hspace=.14)
    fig.text(.093,.927,'R1 进轨   /   前轮回正后，后轴偏差逐渐增大',weight='bold',fontsize=16,color='#132d46')
    fig.text(.093,.876,'10:51:52 启动的 Gazebo 试验   ·   由点云拟合中心线推算   ·   轴距 710 mm   ·   阴影为新版仿真判据',color='#455f71')
    for a in (ax,bx):
        a.grid(axis='y',color='#dae4ed',lw=.65)
        a.axhline(0,color='#6e8799',lw=.8)
        a.set_xlim(45.8,75.3)
        for x,label in [(53.,'前轮探测'),(58.95,'回正后推进'),(71.51,'后轮首次碰轨')]:
            a.axvline(x,color='#869bae',ls='--',lw=1)
            if a is ax:
                a.text(x,1.03,label,transform=a.get_xaxis_transform(),ha='center')
    ax.axhspan(-3,3,color='#e2f3ea',zorder=-3)
    ax.plot(t,front,'o-',color='#06718d',label='前轴',markersize=3)
    ax.plot(t,rear,'o-',color='#bb4222',label='后轴',markersize=3)
    ax.legend(loc='lower left',ncol=2,frameon=False)
    ax.set_ylabel('中心线偏差 (mm)')
    ax.set_ylim(-20,7)
    ax.annotate('后轴约 −17.2 mm',xy=(69.45,-17.23),xytext=(60.5,-17.9),
                color='#a43319',arrowprops={'arrowstyle':'->','color':'#a43319'})
    bx.axhspan(-math.degrees(.004),math.degrees(.004),color='#e2f3ea',zorder=-3)
    bx.plot(t,yaw,'o-',color='#6d528d',markersize=3)
    bx.set_ylabel('轨道相对航向 (°)')
    bx.set_xlabel('仿真时间 (秒)')
    fig.savefig(target.with_suffix('.png'),dpi=135)
    plt.close(fig)
if __name__=='__main__':
    plot(Path(sys.argv[1]))
