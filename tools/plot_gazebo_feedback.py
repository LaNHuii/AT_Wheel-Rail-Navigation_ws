#!/usr/bin/python3
"""对照 Gazebo 实测速度、实测角度和旧控制器的保持时间。"""
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from wr_rail_controller.clamp_logic import SimulatedProbeFilter
root=Path(__file__).resolve().parents[1]/'docs/evidence'
d=np.genfromtxt(root/'gazebo_005151.csv',delimiter=',',names=True)
d=d[d['seq']==101]
t=d['sim_s']
window=SimulatedProbeFilter()
speeds=[]
for row in d:
    angles=[math.radians(row[w+'_angle_deg']) for w in ('FL','FR','RR','RL')]
    speeds.append(window.update(row['sim_s'],angles,[0.]*4,[False]*4)[0])
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.spines.top':False,
    'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False,
    'text.color':'#193349','axes.labelcolor':'#193349','xtick.color':'#425e77','ytick.color':'#425e77'})
fig,axes=plt.subplots(3,1,figsize=(10.6,7),sharex=True)
fig.subplots_adjust(left=.13,right=.95,bottom=.13,top=.82,hspace=.27)
fig.text(.055,.925,'Gazebo 静置试验    /    右前轮停稳判定',fontsize=18,weight='bold')
fig.text(.055,.866,'28 mm 工况，00:51:51 启动。阴影区内实测转角几乎不变，原始角速度仍较高。',fontsize=11)
for ax in axes:
    ax.grid(axis='y',color='#dde6ed')
    ax.set_xlim(t[0],t[-1])
    ax.axvspan(9,10,color='#fde5b8',alpha=.8)
    ax.set_xticks(range(3,15))
axes[0].plot(t,d['FR_angle_deg'],color='#006c69',lw=2)
axes[0].set_ylabel('实测转角 (°)')
axes[0].set_ylim(0,23)
axes[0].text(9.5,6.5,'角度极差\n0.012°',ha='center',fontsize=10)
axes[1].plot(t,abs(d['FR_speed_rad_s']),color='#bd5123',lw=.9,alpha=.75,label='关节瞬时速度绝对值')
axes[1].plot(t,np.array(speeds)[:,1],color='#006c69',lw=1.8,label='0.30 秒转角极差 / 窗口时长')
axes[1].axhline(.03,ls='--',color='#30435a',lw=1.1,label='停稳门限')
axes[1].set_ylabel('角速度 (rad/s)')
axes[1].set_ylim(-.01,.54)
axes[1].legend(loc='upper left',frameon=False,ncol=3,fontsize=10)
axes[2].plot(t,d['FR_jump_Nm'],color='#1a6387',lw=1.6,label='旧控制器记录的转矩跳变')
axes[2].plot(t,d['FR_support'],color='#006c69',lw=2,label='轮盘接触标志（1 表示接触）')
axes[2].set_ylabel('转矩 (N·m) / 标志')
axes[2].legend(loc='upper left',frameon=False,ncol=2,fontsize=10)
axes[2].set_ylim(-.1,5.2)
axes[2].set_xlabel('仿真时间 (s)')
fig.text(.055,.032,'绿色速度曲线由历史实测角度回算。本次实际运行前轮超时，未进入四轮终验。',fontsize=10)
fig.savefig(root/'gazebo_probe.png',dpi=128)
