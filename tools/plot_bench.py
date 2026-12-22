#!/usr/bin/python3
"""用 ODE 原始记录画出前轮探测过程。"""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parents[1]/'docs/evidence'
with (root/'ode.csv').open() as f:
    data=[r for r in csv.DictReader(f) if r['mask']=='3']
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,
                     'axes.spines.top':False,'axes.spines.right':False,
                     'axes.spines.left':False,'axes.spines.bottom':False,
                     'text.color':'#183146','axes.labelcolor':'#183146',
                     'xtick.color':'#496478','ytick.color':'#496478'})
fig,axes=plt.subplots(2,2,figsize=(10,5.8))
fig.subplots_adjust(left=.10,right=.96,bottom=.12,top=.75,wspace=.18,hspace=.30)
fig.text(.05,.92,'前轮夹轨对照   /   固定转向轴与轮心高度',fontsize=18,weight='bold')
fig.text(.05,.86,'ODE 独立试验，角度取绝对值。各列显示到本次探测结束，未模拟整车上轨。',fontsize=11)
for j,(offset,limit,title) in enumerate([('0.046',12,'46 mm    右前轮未接触，12 s 超时'),
                                         ('0.028',5.28,'28 mm    两侧达到判据，用时 5.28 s')]):
    axes[0,j].set_title(title,loc='left',fontsize=13,pad=10)
    for i,(field,ymax) in enumerate([('measured_deg',48),('hold',10 if j==0 else 5)]):
        ax=axes[i,j]
        ax.grid(axis='y',color='#e0e7ed')
        ax.set_ylim(-.10,ymax)
        ax.set_xlim(0,limit)
        if i:
            ax.set_xlabel('仿真时间 (s)')
            ax.axhline(3,ls='--',lw=1.1,color='#8296a8')
        if not j:
            ax.set_ylabel('连续保持 (s)' if i else '实测转角 (°)')
        for wheel,color,label in [('front_left','#007c77','左前轮'),('front_right','#d75624','右前轮')]:
            a=[r for r in data if r['offset']==offset and r['wheel']==wheel]
            ax.plot([float(r['time']) for r in a],[abs(float(r[field])) for r in a],color=color,lw=2.4,label=label)
axes[0,0].legend(loc='upper left',frameon=False)
fig.savefig(root/'front_probe.png',dpi=145)
