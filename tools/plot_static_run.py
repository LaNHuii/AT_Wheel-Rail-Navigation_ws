#!/usr/bin/python3
"""Plot measured steering, simultaneous holds, body excursion and solver normals."""
import csv
import gzip
import sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

def report(path):
    path=Path(path)
    trial=path.stem.split('_')[-1]
    data=np.genfromtxt(path,delimiter=',',names=True)
    t=data['sim_s']
    seq=data['seq']
    wheels=('FL','FR','RR','RL')
    names=('front_left','front_right','rear_right','rear_left')
    colors=('#006995','#dc7100','#973b7d','#139071')
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(3,1,figsize=(11,7.6),sharex=True)
    fig.subplots_adjust(left=.1,right=.965,top=.855,bottom=.1,hspace=.23)
    fig.text(.085,.935,'R1 直轨静置试验   /   轮盘夹轨与回正',fontsize=17,weight='bold',color='#122d45')
    fig.text(.085,.892,'Gazebo 关节与车身实测记录     '+path.name+'     ·     车身位移以首次探测开始时为零点',color='#446175')
    for ax in axes:
        ax.grid(axis='y',color='#dfe7ec',lw=.7)
        ax.spines['left'].set_color('#cedbe4')
        ax.spines['bottom'].set_color('#cedbe4')
        for k,title in enumerate(('前轮探测','回正','四轮重新探测','回正'),101):
            ts=t[seq==k]
            if k%2==0:
                ax.axvspan(ts[0],ts[-1],color='#e8eff3',zorder=-2)
            if ax is axes[0]:
                ax.text(ts.mean(),1.02,title,transform=ax.get_xaxis_transform(),ha='center',fontsize=9)
    for w,c,label in zip(wheels,colors,('左前','右前','右后','左后')):
        axes[0].plot(t,data[w+'_angle_deg'],color=c,lw=1.6,label=label)
        axes[1].plot(t,data[w+'_hold_s'],color=c,lw=1.6)
    axes[0].legend(ncol=2,loc='upper left',frameon=False)
    axes[0].set_ylabel('实测舵角 (°)')
    axes[1].set_ylabel('连续保持 (秒)')
    axes[1].axhline(3.,ls='--',color='#37485c',lw=1.)
    axes[1].text(t[seq==101][0]+.1,3.32,'3 秒判据',color='#37485c')
    for coord,c,label in zip('xyz',colors,('沿轨','横向','竖直')):
        a=data[coord]
        axes[2].plot(t,1000*(a-a[seq==101][0]),color=c,label=label,lw=1.5)
    axes[2].set_xlim(t[seq==101][0]-.1,t[-1]+.1)
    axes[2].set_xlabel('仿真时间 (秒)')
    axes[2].set_ylabel('车身位移 (mm)')
    axes[2].legend(loc='best',ncol=3,frameon=False)
    fig.savefig(path.with_suffix('.png'),dpi=160)
    plt.close(fig)
    with gzip.open(path.with_name(f'solver_{trial}.csv.gz'),'rt') as f:
        rows=list(csv.DictReader(f))
    for step in (101,103):
        ts=t[seq==step]
        print('seq',step,'t',ts[0],ts[-1])
        for wh,name in zip(wheels,names):
            points=[r for r in rows if r['wheel']==name and ts[0]<=float(r['sim_s'])<=ts[-1] and r['accepted']=='1']
            if not points:
                continue
            ny=np.abs([float(r['ny']) for r in points])
            stamps=np.unique([float(r['sim_s']) for r in points])
            print(wh,'samples',len(points),'median |ny| %.4f'%np.median(ny),
                  'max internal sample gap ms %.1f'%(np.diff(stamps).max(initial=0)*1000))
if __name__=='__main__':
    report(sys.argv[1])
