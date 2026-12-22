"""Plot estimates and their disagreements, without claiming ground truth."""
import csv
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

def plot(folder):
    with (folder/'audit.csv').open() as f:
        rows = list(csv.DictReader(f))
    with (folder/'tracks.csv').open() as f:
        tracks = list(csv.DictReader(f))
    fig,(ax,bx) = plt.subplots(1,2,figsize=(11,5),layout='constrained')
    for direction,color in [('forward','#007875'),('reverse','#8354ac')]:
        data = [r for r in tracks if r['direction']==direction]
        xy = np.array([[float(r['x']),float(r['y'])] for r in data])
        ax.plot(*xy.T,color=color,lw=2,label=direction)
        rejected = np.array([float(r['overlap'])==0 for r in data])
        ax.scatter(*xy[rejected].T,color=color,marker='x',s=28)
        bx.plot(range(2,len(rows)),[float(r[f'best_to_{direction}_m']) for r in rows[1:-1]],
                marker='o',ls='--' if direction=='reverse' else '-',color=color,label=direction)
    for n,r in enumerate(rows,1):
        x,y = float(r['best_x']),float(r['best_y'])
        ax.scatter(x,y,c='#d05524',s=24,label='single scan' if n==1 else None)
        if n==7:
            ax.annotate('#7',(x,y),xytext=(5,-9),textcoords='offset points')
    ax.axis('equal')
    ax.set(title='E09 in E05 map  /  crosses mark rejected updates',xlabel='X (m)',ylabel='Y (m)')
    bx.set(title='Distance from single-scan candidate',xlabel='Query number (anchors excluded)',ylabel='Planar difference (m)',xticks=range(2,len(rows)))
    for axis in (ax,bx):
        axis.legend(frameon=False)
        axis.grid(alpha=.2)
        axis.spines[['right','top']].set_visible(False)
    fig.savefig(folder/'comparison.png',dpi=150)
    plt.close(fig)

if __name__=='__main__':
    plot(Path(sys.argv[1]))
