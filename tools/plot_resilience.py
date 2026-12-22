"""Plot measured replay outcomes separately from constructed perturbations."""
import csv
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def draw(folder):
    def read(name):
        with (folder/name).open() as f:
            return list(csv.DictReader(f))
    plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],'font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False})
    fig,(a,b,c)=plt.subplots(1,3,figsize=(14,4.9))
    fig.subplots_adjust(left=.055,right=.98,top=.77,bottom=.21,wspace=.32)
    fig.suptitle('轮轨导航  /  离线复核',x=.055,ha='left',fontsize=19,fontweight='bold')
    teal,blue,red='#007963','#556B98','#BF4C24'
    rows=read('confirm.csv')
    bags=sorted({r['bag'] for r in rows})
    y=np.arange(len(bags))
    for j,(key,label,color) in enumerate([('1','单帧',blue),('combined','单帧与三帧融合',teal)]):
        v=[100*int(r['confirmed'])/int(r['scans']) for r in rows if r['window']==key]
        bars=a.barh(y+(j-.5)*.34,v,height=.32,label=label,color=color)
        a.bar_label(bars,fmt='%.0f',padding=2,fontsize=8)
    a.set_yticks(y,bags)
    a.invert_yaxis()
    a.set_xlim(0,114)
    a.set_xlabel('连续确认帧占比（%），无入口先验')
    a.legend(loc='upper center',bbox_to_anchor=(.5,-.18),ncol=2,frameon=False,fontsize=9)
    a.set_title('轨道候选确认率，不代表准确率',loc='left',pad=12)
    conflict=read('review.csv')
    sec=np.array([float(r['since_first_sample_s']) for r in conflict])
    gap=np.array([float(r['separation_m']) for r in conflict])
    b.plot(sec,gap,color=red,lw=2)
    b.fill_between(sec,0,gap,color=red,alpha=.08)
    b.axhline(1.,ls='--',color='#667085',lw=1)
    b.set_ylim(0,5.1)
    b.set_title('E09  /  两组候选位置相距多远（m）',loc='left',pad=12)
    b.set_xlabel('距首个评估样本的时间（s）')
    b.text(.03,.92,f'122 个样本，中位数 {np.median(gap):.2f} m',transform=b.transAxes,color=red)
    v=[r for r in read('replan.csv') if r['map']=='review' and r['fraction']=='0']
    for i,r in enumerate(v):
        if r['margin_bound_m']:
            val=100*float(r['margin_bound_m'])
            c.bar(i,val,color=teal,width=.6)
            c.text(i,val+.12,f'{val:.2f}',ha='center',fontsize=9)
        else:
            c.text(i,.18,'无路',ha='center',color=red)
    c.set_ylim(0,5.8)
    c.set_xticks(range(len(v)),[r['yaw_bound_deg']+'°' for r in v])
    c.set_title('模拟偏航  /  最小余量下界（cm）',loc='left',pad=12)
    c.set_xlabel('偏航包络，规划每侧额外预留 5 cm')
    fig.text(.395,.038,'现场手持数据与运动学回放，仅供复核。严格地图下未找到全程通路。',color='#475467')
    fig.savefig(folder/'resilience.png',dpi=150)


if __name__=='__main__':
    draw(Path(sys.argv[1]))
