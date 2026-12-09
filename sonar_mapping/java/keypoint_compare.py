"""Analyze matched geometry/uniform rescan results, retaining incomplete runs."""
from __future__ import annotations
import argparse,csv,json,pathlib
from collections import Counter
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from keypoint_bench import base,STATIONS,ROI_RADIUS
from mapping import OCC,FREE

def read(p):
    with p.open(newline='',encoding='utf-8') as f:return list(csv.DictReader(f))
def avg(rows,k):return float(np.mean([float(r[k]) for r in rows])) if rows else float('nan')
def yes(rows,k):return sum(r[k]=='true' for r in rows)
def contrast(rows,a,b,k):
    d=np.array([float(r[a][k])-float(r[b][k]) for r in rows])
    return d.mean(),int((d>1e-9).sum()),int((abs(d)<=1e-9).sum()),int((d< -1e-9).sum())
def walls(ax,scene):
    for e in base.segments(scene):ax.plot(*e.T,color='#344050',lw=1.1)
def route_plot(root,out):
    fig,axs=plt.subplots(2,3,figsize=(13,9),layout='constrained')
    g=json.loads((root/'keypoint-geometry-live3'/'routes.json').read_text())
    u=json.loads((root/'keypoint-uniform-live3'/'routes.json').read_text())
    for ax,scene,gg,uu in zip(axs.flat,base.SCENES,g,u):
        walls(ax,scene);p=np.asarray(gg['targets'])
        ax.plot(p[:,0],p[:,1],color='#657989',lw=1.4)
        ax.scatter(*p[0,:2],marker='s',s=35,color='#252b31',label='start')
        for c in uu['checkpoints']:
            ax.scatter(c['x'],c['y'],s=50,facecolor='none',edgecolor='#c47737',lw=1.7,marker='s',zorder=3)
        for c in gg['checkpoints']:
            ax.scatter(c['x'],c['y'],s=46,color='#227b86',zorder=4)
            ax.annotate('G'+str(c['point']),(c['x'],c['y']),xytext=(4,6),textcoords='offset points',fontsize=8)
            ax.plot([c['x'],c['feature'][0]],[c['y'],c['feature'][1]],ls=':',color='#227b86',lw=.9)
            ax.add_patch(plt.Circle(c['feature'],ROI_RADIUS,fill=False,edgecolor='#227b86',alpha=.35,ls='--'))
        ax.set_title(scene[0]);ax.set_aspect('equal');ax.set(xlabel='x (m)',ylabel='y (m)')
    fig.suptitle('Original manual routes | square: uniform station | dot: geometry station | dashed: fixed feature ROI',fontsize=13)
    fig.savefig(out/'route_comparison.png',dpi=170);plt.close(fig)

def map_plot(root,out,scene,protocol='live3'):
    # Predesignated seed 100 nominal only; all six maps, never select by gain.
    fig,axs=plt.subplots(2,3,figsize=(13,8),layout='constrained')
    for i,schedule in enumerate(('uniform','geometry')):
        for j in range(3):
            cp=j+1;ax=axs[i,j];folder=root/f'keypoint-{schedule}-{protocol}'
            tag=f'{scene[0]}-100-nominal-{protocol}-active-cp{cp}.npz'
            path=folder/tag
            if not path.exists():
                ax.text(.5,.5,'Station not reached',ha='center',va='center',transform=ax.transAxes);ax.set_axis_off();continue
            with np.load(path) as z:
                region=z['region'];origin=z['origin'];p0=z['before'];p1=z['after']
                # Show changes in confident occupancy/free classification within fixed ROI.
                a=np.where(p0>=OCC,2,np.where(p0<=FREE,0,1))
                b=np.where(p1>=OCC,2,np.where(p1<=FREE,0,1))
                changes=np.where(region,np.where(a==b,0,np.where(b==2,1,np.where(b==0,2,3))),np.nan)
                ext=[origin[0],origin[0]+p0.shape[1]*base.CELL,origin[1],origin[1]+p0.shape[0]*base.CELL]
                ax.imshow(changes,origin='lower',extent=ext,cmap=ListedColormap(['#e7e9eb','#d45d55','#77a8c7','#e1ba72']),vmin=0,vmax=3,interpolation='nearest')
                walls(ax,scene)
                coords=np.argwhere(region);lo=coords.min(0);hi=coords.max(0)+1
                ax.set_xlim(origin[0]+lo[1]*base.CELL-.08,origin[0]+hi[1]*base.CELL+.08)
                ax.set_ylim(origin[1]+lo[0]*base.CELL-.08,origin[1]+hi[0]*base.CELL+.08)
                ax.set_aspect('equal');ax.set_title(f'{schedule} / station {cp}')
    fig.suptitle(scene[0]+' / seed 100 nominal: red -> occupied, blue -> free, amber -> unknown; gray unchanged')
    fig.savefig(out/f'{scene[0]}-feature_changes.png',dpi=145);plt.close(fig)

def main():
    a=argparse.ArgumentParser();a.add_argument('root',type=pathlib.Path);a.add_argument('--out',type=pathlib.Path,required=True);args=a.parse_args()
    root=args.root;out=args.out;out.mkdir(parents=True,exist_ok=True)
    routes={};rows=[];stations=[];tasks=[]
    protocols=('live3','legacy7');schedules=('uniform','geometry')
    for schedule in schedules:
        for protocol in protocols:
            folder=root/f'keypoint-{schedule}-{protocol}'
            routes[schedule,protocol]=json.loads((folder/'routes.json').read_text())
            rows+=read(folder/'metrics.csv');stations+=read(folder/'stations.csv');tasks+=read(folder/'tasks.csv')
    assert len(rows)==720 and len(stations)==2160
    for protocol in protocols:
        for u,g in zip(routes['uniform',protocol],routes['geometry',protocol]):
            assert u['name']==g['name'] and u['targets']==g['targets'] and u['route_m']==g['route_m']
            assert [c['feature'] for c in u['checkpoints']]==[c['feature'] for c in g['checkpoints']]
    pairs={}
    for r in rows:
        key=tuple(r[k] for k in ('scene','seed','profile','protocol'))
        name=r['schedule']+'_'+r['group'];p=pairs.setdefault(key,{})
        assert name not in p;p[name]=r
    assert len(pairs)==120 and all(len(p)==6 for p in pairs.values())
    # Pure manual must be identical; instrumentation cannot alter the plant or route.
    for key,p in pairs.items():
        for k,v in p['uniform_manual'].items():
            if k!='schedule':assert v==p['geometry_manual'][k],(key,k)
    old=read(base.ROOT/'sonar_mapping/reports/fixed_route_metrics.csv')
    old_by={tuple(r[k] for k in ('scene','seed','profile','protocol','group')):r for r in old}
    max_old_delta=max(abs(float(r['f1'])-float(old_by[tuple(r[k] for k in ('scene','seed','profile','protocol','group'))]['f1']))
                      for r in rows if r['schedule']=='uniform')
    lines=['# Geometry vs uniform rescan stations — executed comparison','',
        '720 route outcomes; 120 paired scene/seed/noise/protocol cases; all failed routes retained. '
        'Original manual targets and feature evaluation regions match across schedules. '
        f'All duplicate manual controls agree exactly. Maximum absolute F1 difference from previously committed uniform run: {max_old_delta:.9g}.',
        '', '## Final map quality: all paired routes','',
        '| Protocol | Noise | N | Geometry active F1 | Uniform active F1 | Delta | W/T/L | Feature F1 delta | Geometry active - stationary | Geometry active - manual |',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for protocol in protocols:
        for profile in ('all','nominal','stress'):
            p=[v for k,v in pairs.items() if k[3]==protocol and (profile=='all' or k[2]==profile)]
            ga=[r['geometry_active'] for r in p];ua=[r['uniform_active'] for r in p]
            d,w,t,l=contrast(p,'geometry_active','uniform_active','f1')
            f,*_=contrast(p,'geometry_active','uniform_active','feature_f1')
            st,*_=contrast(p,'geometry_active','geometry_stationary','f1')
            m,*_=contrast(p,'geometry_active','geometry_manual','f1')
            lines.append(f'| {protocol} | {profile} | {len(p)} | {avg(ga,"f1"):.4f} | {avg(ua,"f1"):.4f} | {d:+.4f} | {w}/{t}/{l} | {f:+.4f} | {st:+.4f} | {m:+.4f} |')
    lines+=['','## Per-scene results (both noise profiles)','',
        '| Protocol | Scene | Manual F1 | Uniform active | Geometry stationary | Geometry active | Geometry - uniform active | Feature F1 delta | Geometry true returns / started |',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for protocol in protocols:
        for scene in STATIONS:
            p=[v for k,v in pairs.items() if k[0]==scene and k[3]==protocol]
            q=[v['geometry_active'] for v in p]
            d,*_=contrast(p,'geometry_active','uniform_active','f1')
            f,*_=contrast(p,'geometry_active','uniform_active','feature_f1')
            lines.append(f'| {protocol} | {scene} | {avg([r["geometry_manual"] for r in p],"f1"):.4f} | {avg([r["uniform_active"] for r in p],"f1"):.4f} | {avg([r["geometry_stationary"] for r in p],"f1"):.4f} | {avg(q,"f1"):.4f} | {d:+.4f} | {f:+.4f} | {sum(int(r["true_returns"]) for r in q)}/{sum(int(r["tasks_started"]) for r in q)} |')
    lines+=['','## Cost and integrity','',
        '| Protocol | Schedule | Group | N | F1 | Feature F1 | Known % | Ghost | False free | XY RMSE cm | Extra frames | Extra seconds | True returns / started | Complete | Contacts |',
        '|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for protocol in protocols:
        for schedule in schedules:
            for group in ('manual','stationary','active'):
                r=[r for r in rows if (r['protocol'],r['schedule'],r['group'])==(protocol,schedule,group)]
                lines.append(f'| {protocol} | {schedule} | {group} | {len(r)} | {avg(r,"f1"):.4f} | {avg(r,"feature_f1"):.4f} | {avg(r,"known")*100:.1f} | {avg(r,"ghost"):.1f} | {avg(r,"false_free"):.1f} | {avg(r,"xy_rmse_m")*100:.1f} | {avg(r,"extra_frames"):.1f} | {avg(r,"extra_seconds"):.1f} | {sum(int(x["true_returns"]) for x in r)}/{sum(int(x["tasks_started"]) for x in r)} | {yes(r,"completed")}/{len(r)} | {sum(int(x["contacts"]) for x in r)} |')
    lines+=['','## Local feature gains: pre/post at scheduled stations','',
        'Before/after deltas are defined only for reached stations. Count all planned stations and show actual starts. '
        'The final ROI comparison above retains failures. Stationary and active may have different costs or initial maps.','',
        '| Protocol | Scene | Feature | Schedule | Group | Reached / planned | Started | Mean local ΔF1 | Mean final feature F1 |',
        '|---|---|---|---|---|---:|---:|---:|---:|']
    for protocol in protocols:
        for scene in STATIONS:
            for i in range(1,4):
                for schedule in schedules:
                    for group in ('stationary','active'):
                        r=[r for r in stations if (r['protocol'],r['scene'],int(r['checkpoint']),r['schedule'],r['group'])==(protocol,scene,i,schedule,group)]
                        reached=[x for x in r if x['reached']=='true']
                        lines.append(f'| {protocol} | {scene} | {r[0]["reason"]} | {schedule} | {group} | {len(reached)}/{len(r)} | {yes(r,"started")} | {avg(reached,"delta_f1"):+.4f} | {avg(r,"final_f1"):.4f} |')
    lines+=['','## Scope','',
        'Synthetic analytical plant, original noise assumptions, development seeds 100–104. Selection uses surveyed geometry only before simulation; not an online keypoint detector or a field test. No changes to production controller, Android App or firmware. A favorable result would not alone prove that keypoint placement explains the original regression.']
    report='\n'.join(lines)+'\n';(out/'comparison.md').write_text(report)
    for name,r in [('metrics',rows),('stations',stations),('tasks',tasks)]:base.save_csv(out/(name+'.csv'),r)
    route_plot(root,out)
    for scene in base.SCENES:map_plot(root,out,scene)
    print(report,flush=True)
if __name__=='__main__':main()
