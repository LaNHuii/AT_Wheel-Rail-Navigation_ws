"""Render E05 map and the reproducible side-obstacle test."""
import sys
from pathlib import Path
from PIL import Image
import yaml
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from e05_plan import radius,costs


def plot(folder):
    cfg = yaml.safe_load((folder/'trial.yaml').read_text())
    x,y,_ = cfg['origin']
    m = np.array(Image.open(folder/'trial.pgm'))[::-1].T
    side = np.array(Image.open(folder/'trial_side.pgm'))[::-1].T
    ext = [x,x+.1*m.shape[0],y,y+.1*m.shape[1]]
    fig,(a,b) = plt.subplots(1,2,figsize=(12,5),gridspec_kw={'width_ratios':[1.65,1]},layout='constrained')
    for ax,grid in [(a,m),(b,side)]:
        arr = np.select([grid==0,grid==205,costs(grid,radius())<253],[0,1,3],default=2)
        ax.imshow(arr.T,origin='lower',extent=ext,interpolation='nearest',
                  cmap=ListedColormap(['#455569','#dee4eb','#ffffff','#94d6bb']),vmin=0,vmax=3)
        ax.set(xlabel='X (m)',ylabel='Y (m)')
    a.scatter([0],[0],s=90,color='#c34418',marker='*',label='Nominal home')
    a.set_title('E05 trial map  /  green = eligible chassis centers')
    for algo,col in [('NavFn','#02559e'),('Smac2D','#a12962')]:
        for case in ['largest','side']:
            path = np.loadtxt(folder/f'trial_{case}_{algo}.csv',delimiter=',',skiprows=1)
            if case=='largest':
                a.plot(*path.T,c=col,lw=1.6,label=algo)
            b.plot(*path.T,c=col,lw=1.6,ls='--' if case=='largest' else '-',
                   label=algo+(' before' if case=='largest' else ' after'))
    q = np.argwhere(side!=m)*.1+[x+.05,y+.05]
    cx,cy = q.mean(0)
    b.add_patch(plt.Rectangle((cx-.15,cy-.15),.3,.3,color='#f57422'))
    b.set(xlim=(cx-3,cx+3),ylim=(cy-3,cy+3),title='Added 0.30 m square obstacle')
    for ax in (a,b):
        ax.legend(loc='upper center',bbox_to_anchor=(.5,-.14),ncol=2,fontsize=9,frameon=False)
    fig.savefig(folder/'routes.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    plot(Path(sys.argv[1]))
