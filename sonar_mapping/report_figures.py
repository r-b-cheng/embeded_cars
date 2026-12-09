"""Render actual result grids, no metric plots. Read final_results or a fresh A-G run."""
import argparse, pathlib, json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon as Patch, Wedge
from mapping import OCC, FREE
from experiment import SCENES,segments

PALETTE=ListedColormap(['#273344','#e6b86b','#e1e5e9','#ffffff'])
LABELS={'A':'A | Ray + wheels','B':'B | Cone + wheels','C':'C | Cone + IMU','D':'D | + arc carving','E':'E | + map matching','F':'F | + full-chain loop','G':'G | C + surveyed loop'}

def base(ax,scene):
    w,h=scene[1];ax.set_xlim(-.14,w+.14);ax.set_ylim(-.14,h+.14);ax.set_aspect('equal');ax.set_xticks([]);ax.set_yticks([])
    for s in ax.spines.values():s.set_color('#c7d0d9')

def actual(ax,scene,z,mode):
    base(ax,scene);w,h=scene[1];x,y=z['origin']
    if mode=='truth':
        ax.set_facecolor('white');
        for p in scene[2]:ax.add_patch(Patch(p,facecolor='#dce5ec',edgecolor='none'))
        for e in segments(scene):ax.plot(*e.T,color='#243647',lw=1.8)
        ax.plot(*z['truth'][:,:2].T,color='#167d8d',lw=1.6);ax.set_title('Truth | operator route',fontsize=10,fontweight='medium')
    else:
        p=z[mode+'_prob'];seen=z[mode+'_seen'];state=np.full(p.shape,2,dtype=int);state[(p<=FREE)&seen]=3;state[(p>.54)&(p<OCC)&seen]=1;state[p>=OCC]=0
        ax.imshow(state,origin='lower',extent=[x,x+8,y,y+8],vmin=0,vmax=3,cmap=PALETTE,interpolation='nearest')
        for e in segments(scene):ax.plot(*e.T,color='#197d9a',lw=.85,ls=(0,(4,3)),alpha=.9)
        ax.plot(*z[mode+'_track'][:,:2].T,color='#d16b36',lw=1.15,alpha=.95)
        ax.set_title(LABELS[mode],fontsize=10,fontweight='medium')
    ax.scatter(*z['truth'][0,:2],s=12,marker='o',c='#167d8d',edgecolor='white',linewidth=.5,zorder=5)

def panel(scene,z,dest):
    fig,axes=plt.subplots(2,4,figsize=(13.3,6.5));fig.patch.set_facecolor('white')
    for ax,mode in zip(axes.flat,['truth',*'ABCDEFG']):actual(ax,scene,z,mode)
    fig.subplots_adjust(left=.02,right=.98,bottom=.03,top=.94,wspace=.10,hspace=.20);fig.savefig(dest,dpi=155,bbox_inches='tight',pad_inches=.06);plt.close(fig)

def wall_demo(scene,z,replay,dest):
    fig,axes=plt.subplots(1,2,figsize=(10.8,4.0))
    for ax,i in zip(axes,[0,14]):
        p=z['truth'][i];a,d,q=replay['frames'][i]['scan'][3];sx,sy=p[:2]+.06*np.array([np.cos(p[2]),np.sin(p[2])]);yaw=np.degrees(p[2]+a);ang=p[2]+a
        for e in segments(scene):ax.plot(*e.T,color='#263344',lw=3)
        ax.add_patch(Wedge((sx,sy),d,yaw-15,yaw+15,facecolor='#7fbcbb',edgecolor='#197d9a',alpha=.27,lw=1))
        ax.add_patch(Wedge((sx,sy),d+.04,yaw-15,yaw+15,width=.08,facecolor='#e5ac5b',edgecolor='none',alpha=.7))
        ax.plot([sx,sx+d*np.cos(ang)],[sy,sy+d*np.sin(ang)],color='#b95e35',ls='--',lw=1.5);ax.scatter([sx+d*np.cos(ang)],[sy+d*np.sin(ang)],marker='x',c='#b95e35',s=60,lw=2)
        ax.scatter([p[0]],[p[1]],c='#167d8d',s=55);ax.set_xlim(1.35,3.72);ax.set_ylim(.8,2.8);ax.set_aspect('equal');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)');ax.set_title(f'Keyframe {i} | center echo {d*100:.1f} cm',fontsize=11)
    fig.tight_layout();fig.savefig(dest,dpi=165,bbox_inches='tight');plt.close(fig)

def main():
    p=argparse.ArgumentParser();p.add_argument('--results',default='final_results');p.add_argument('--out',default='figures');a=p.parse_args();src=pathlib.Path(a.results);out=pathlib.Path(a.out);out.mkdir(parents=True,exist_ok=True)
    for scene in SCENES:
        for stress in (0,1):
            z=np.load(src/f'{scene[0]}_{stress}.npz');panel(scene,z,out/f'{scene[0]}_{stress}.png')
    scene=SCENES[-1];z=np.load(src/'staggered_0.npz');r=json.loads((src/'staggered_0_replay.json').read_text());wall_demo(scene,z,r,out/'staggered_echo.png')

if __name__=='__main__':main()
