"""Audited paired counts and map overlay of independent hypotheses (no connected path)."""
from collections import Counter,defaultdict
import csv
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from project_e05 import load_e05


def read(p):
    with p.open() as f:
        return list(csv.DictReader(f))


def summarize(out,root):
    with (out/'summary.csv').open('w',newline='') as f:
        write = csv.writer(f).writerow
        write(['group','policy','comparable','detected','supported','blocked','one','three','five'])
        for group in ('static','E07','E08','E10'):
            by_window = defaultdict(dict)
            for row in read(out/(group+'.csv')):
                if row['status']!='ok':
                    continue
                key = row['bag'],row['end_index']
                if row['policy'] in by_window[key]:
                    raise ValueError('duplicate result')
                by_window[key][row['policy']] = row
            if not by_window:
                raise ValueError('no usable data')
            for key,window in by_window.items():
                a = window['adaptive']
                origin = window['fixed'+a['frames']]
                if any(origin[k]!=a[k] for k in origin if k!='policy'):
                    raise ValueError('unmatched window')
                if window['fixed3']['blocked']=='1' and a['blocked']!='1':
                    raise ValueError('lost blockage')
            for policy in ('fixed1','fixed3','fixed5','adaptive'):
                results = [values[policy] for values in by_window.values()]
                write([group,policy,len(results)]+[sum(r[k]=='1' for r in results)
                        for k in ('detected','supported','blocked')]+
                      [sum(r['frames']==n for r in results) for n in ('1','3','5')])
    a,b = [read(out/(name+'.csv')) for name in ('polar_only','combined')]
    if not a or [r['e09_index'] for r in a]!=[r['e09_index'] for r in b]:
        raise ValueError('unpaired queries')
    for name,rows in [('polar',a),('combined',b)]:
        print(name,Counter(r['state'] for r in rows),
              'median overlap',np.median([float(r['overlap'] or 0) for r in rows]))
    with (out/'continuity.csv').open('w',newline='') as f:
        write = csv.writer(f).writerow
        write(['query','e09_index','previous_m','next_m','prev_to_next_m','detour_m'])
        for j in range(1,len(b)-1):
            trio = b[j-1:j+2]
            if not all(r['overlap'] for r in trio):
                continue
            x,y,z = (np.array([float(r['x_m']),float(r['y_m'])]) for r in trio)
            d1,d2,d3 = np.linalg.norm(y-x),np.linalg.norm(z-y),np.linalg.norm(z-x)
            write([j+1,b[j]['e09_index'],d1,d2,d3,d1+d2-d3])
    plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],'axes.unicode_minus':False})
    names = {'review':'待核对','ambiguous':'存在歧义','weak':'低重合','uncompared':'缺少对照'}
    track,points,_ = load_e05(root)
    fig,(ax,chart) = plt.subplots(2,1,figsize=(10,9),gridspec_kw={'height_ratios':[2,1]},layout='constrained')
    points = points[(points[:,2]>-.28)&(points[:,2]<1.7)][::4]
    ax.scatter(*points[:,:2].T,s=.25,c='#c1cacb',rasterized=True)
    ax.plot(*track[:,:2].T,c='#61718a',lw=1,label='E05 建图路线')
    ax.set(xlim=(track[:,0].min()-5,track[:,0].max()+5),ylim=(track[:,1].min()-6,track[:,1].max()+6),
           xlabel='x (m)',ylabel='y (m)')
    ax.set_aspect('equal')
    palette = {'review':'#007765','ambiguous':'#ba5500','weak':'#94325f','uncompared':'#484c55'}
    used=set()
    for i,r in enumerate(b):
        if not r['overlap']:
            continue
        state = r['state']
        x,y = float(r['x_m']),float(r['y_m'])
        if r['other_x_m'] and state=='ambiguous':
            xx,yy = float(r['other_x_m']),float(r['other_y_m'])
            ax.plot([x,xx],[y,yy],ls=':',c='#ba5500',lw=1)
            ax.scatter(xx,yy,s=42,c='#ba5500',marker='x',label='竞争位置' if 'other' not in used else None)
            used.add('other')
        ax.scatter(x,y,s=54,c=palette[state],edgecolors='white',zorder=4,label=names[state] if state not in used else None)
        used.add(state)
        if i==6:
            ax.annotate('7  ·  前后位置跳变',(x,y),xytext=(8,-28),textcoords='offset points',
                        color='#9c4000',bbox=dict(facecolor='white',alpha=.91,edgecolor='none'),
                        arrowprops=dict(arrowstyle='-',color='#ba5500'))
        else:
            ax.annotate(str(i+1),(x,y),xytext=(5,6 if i%2 else -12),textcoords='offset points',fontsize=9)
    ax.legend(loc='upper center',ncol=5,fontsize=9,framealpha=.95)
    ax.set_title('E09 在 E05 地图上的独立定位候选    ·    虚线连接同次查询的两个候选位置',loc='left')
    idx=np.arange(1,len(b)+1)
    for rows,offset,color,label in [(a,-.18,'#8595ae','Polar Context'),(b,.18,'#007765','Polar Context ＋ 体素搜索')]:
        chart.bar(idx+offset,[float(r['overlap'] or 0) for r in rows],width=.34,color=color,label=label)
    chart.scatter(idx+.18,[float(r['other_overlap'] or 'nan') for r in b],marker='_',s=140,lw=3,color='#f8a03d',label='竞争位置重合度')
    chart.set(xticks=idx,ylim=(0,1.18),xlabel='E09 查询序号',ylabel='距地图 0.20 米以内的点占比')
    chart.legend(ncol=3,loc='upper center',frameon=False)
    chart.set_title('点云几何重合度    ·    不能据此推算定位成功率',loc='left')
    fig.savefig(out/'e09.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    summarize(Path(sys.argv[1]),Path(sys.argv[2]))
