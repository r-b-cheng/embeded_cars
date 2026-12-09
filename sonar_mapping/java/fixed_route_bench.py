"""Original full-route paired benchmark: generate inputs from experiment.py and
score actual production Java hybrid controller on continuous synthetic telemetry.
No production source edits. Physical operator may rejoin a marked route, with
odometry preserved. Original P0-P4 exact seven-beam replay is a separate reference.
"""
from __future__ import annotations
import argparse,csv,json,math,pathlib,subprocess,sys
import numpy as np
ROOT=pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'sonar_mapping'))
from experiment import SCENES,segments,route,truth_grid,metrics,simulate
from mapping import move,run,CELL

def spec(scene,path):
    start,ops=route(scene)
    targets=[];p=start.copy();length=0;lengths=[]
    for s,a in ops:
        p=move(p,(s,a));targets.append(p.copy());length+=abs(s);lengths.append(length)
    translation=[i for i,(s,a) in enumerate(ops) if s>0 and i<len(ops)-1]
    checkpoints={min(translation,key=lambda i:abs(lengths[i]-length*f)):k for k,f in enumerate((.25,.50,.75),1)}
    edges=segments(scene).reshape(-1,4)
    with path.open('w') as f:
        print(scene[0],*scene[1],len(edges),len(targets),file=f)
        for e in edges:print(*e,file=f)
        for i,t in enumerate(targets):print(*t,checkpoints.get(i,0),file=f)
    return dict(name=scene[0],route_m=length,stops=len(ops),targets=np.array(targets).tolist(),
                checkpoints=[dict(op=i,point=k,x=targets[i][0],y=targets[i][1],yaw=targets[i][2]) for i,k in sorted(checkpoints.items())])

def read_csv(p):
    with p.open(newline='',encoding='utf-8') as f:return list(csv.DictReader(f))

def save_csv(p,rows):
    with p.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def read_map(path,scene):
    # Project app's fixed start-centred grid onto the same survey-area grid used
    # by experiment.py. Outside the app grid is UNKNOWN, never discarded.
    with path.open('rb') as f:
        app_origin=np.fromfile(f,dtype='>f8',count=2).astype(float)
        z=np.fromfile(f,dtype=[('p','>f4'),('seen','u1')],count=160*160)
    assert z.size==160*160
    origin=np.array(scene[1])/2-4
    xx,yy=np.meshgrid(origin[0]+(np.arange(160)+.5)*CELL,origin[1]+(np.arange(160)+.5)*CELL)
    ix=np.floor((xx-app_origin[0])/CELL+1e-8).astype(int)
    iy=np.floor((yy-app_origin[1])/CELL+1e-8).astype(int)
    valid=(ix>=0)&(ix<160)&(iy>=0)&(iy<160)
    p=np.full((160,160),.5);seen=np.zeros((160,160),bool)
    p[valid]=z['p'][iy[valid]*160+ix[valid]]
    seen[valid]=z['seen'][iy[valid]*160+ix[valid]].astype(bool)
    return origin,p,seen,valid,app_origin,z['p'].reshape(160,160).astype(float)

def evaluate(scene,folder,output):
    rows=read_csv(folder/'runs.csv');tasks=read_csv(folder/'tasks.csv')
    for row in rows:
        tag='-'.join(row[k] for k in ('scene','seed','profile','protocol','group'))
        origin,p,seen,valid,app_origin,app_p=read_map(folder/(tag+'.bin'),scene)
        stops=np.genfromtxt(folder/(tag+'-stops.csv'),delimiter=',',names=True,ndmin=1)
        truth=np.stack([stops[k] for k in ('true_x','true_y','true_yaw')],axis=1)
        track=np.stack([stops[k] for k in ('est_x','est_y','est_yaw')],axis=1)
        wall,region=truth_grid(scene,origin,p.shape)
        if len(truth):
            m=metrics(dict(prob=p,seen=seen,track=track,matches=0,closed=False),truth,wall,region)
        else:
            m=dict(f1=0,precision=0,recall=0,ghost=0,false_free=0,xy_rmse_m=float('nan'),yaw_rmse_deg=float('nan'),known=0,matches=0,closed=0)
        row.update(m,grid_roi_coverage=float(np.mean(valid[region])))
        if row['seed']=='100':
            trace=np.genfromtxt(folder/(tag+'-trace.csv'),delimiter=',',names=True,ndmin=1)
            np.savez_compressed(output/(tag+'.npz'),origin=origin,prob=p,seen=seen,truth=truth,track=track,
                trace=trace,stops=stops,wall=wall,region=region,app_origin=app_origin,app_prob=app_p)
    return rows,tasks

def main():
    a=argparse.ArgumentParser();a.add_argument('--out',type=pathlib.Path,required=True);a.add_argument('--seeds',type=int,default=5)
    a.add_argument('--first-seed',type=int,default=100);a.add_argument('--scene',choices=[s[0] for s in SCENES]);a.add_argument('--protocols',nargs='+',choices=['live3','legacy7'],default=['live3','legacy7'])
    a.add_argument('--reference',action='store_true',help='also reproduce exact P0-P4 Python Mode C reference')
    args=a.parse_args();out=args.out.resolve();out.mkdir(parents=True,exist_ok=True)
    classes=out/'classes';classes.mkdir(exist_ok=True)
    jsrc=ROOT/'patrol/android/src/org/embeddedcars/patrol'
    subprocess.run(['javac','--release','8','-encoding','UTF-8','-d',str(classes),
        str(ROOT/'sonar_mapping/java/Mapping.java'),str(jsrc/'Frame.java'),str(jsrc/'HybridSonar.java'),str(ROOT/'patrol/tests/FixedRouteBench.java')],check=True)
    rows=[];tasks=[];references=[];routes=[]
    for scene in SCENES:
        if args.scene and scene[0]!=args.scene:continue
        name=scene[0];sp=out/(name+'.route');routes.append(spec(scene,sp))
        for protocol in args.protocols:
            work=out/(name+'-'+protocol);work.mkdir(exist_ok=True)
            subprocess.run(['java','-Xmx512m','-cp',str(classes),'org.embeddedcars.patrol.FixedRouteBench',
                str(sp),str(work),str(args.first_seed),str(args.seeds),protocol],check=True)
            r,t=evaluate(scene,work,out);rows+=r;tasks+=t
            # Raw full-resolution maps for all trials remain reproducible from seeds;
            # keep representative NPZ and all per-case metrics, remove large duplicates.
            for p in work.glob('*.bin'):p.unlink()
        if args.reference:
            for stress in (False,True):
                for seed in range(args.first_seed,args.first_seed+args.seeds):
                    record=dict(scene=name,seed=seed,profile='stress' if stress else 'nominal')
                    try:
                        frames,truth,start=simulate(scene,seed,stress)
                    except ValueError as exc:
                        references.append(dict(**record,completed=False,f1='',known='',ghost='',false_free='',reason=str(exc)));continue
                    origin=np.array(scene[1])/2-4;wall,region=truth_grid(scene,origin,(160,160))
                    r=run(frames,'C',start,origin=origin);m=metrics(r,truth,wall,region)
                    references.append(dict(**record,completed=True,f1=m['f1'],known=m['known'],ghost=m['ghost'],false_free=m['false_free'],reason=''))
        save_csv(out/'metrics.csv',rows);save_csv(out/'tasks.csv',tasks)
        if references:save_csv(out/'original_mode_c.csv',references)
        (out/'routes.json').write_text(json.dumps(routes,indent=2))
    print('FIXED_ROUTE_RUNS',len(rows),'LOCAL_STATION_ROWS',len(tasks))
    # Explicitly retain all incomplete missions. Primary contrast is paired by
    # scene, seed, profile, scan protocol; no exclusion of hybrid failures.
    groups={}
    for r in rows:
        key=tuple(r[k] for k in ('scene','seed','profile','protocol'))
        groups.setdefault(key,{})[r['group']]=r
    assert all(set(v)=={'manual','stationary','active'} for v in groups.values())
    for protocol in args.protocols:
        for profile in ('nominal','stress'):
            pp=[v for k,v in groups.items() if k[2:]==(profile,protocol)]
            if not pp:continue
            result=dict(protocol=protocol,profile=profile,n=len(pp))
            for g in ('manual','stationary','active'):
                rr=[v[g] for v in pp]
                result[g]={k:float(np.mean([float(x[k]) for x in rr])) for k in ('f1','known','ghost','false_free','frames','extra_frames','extra_seconds','max_radius_m','max_route_error_m','xy_rmse_m','yaw_rmse_deg')}
                result[g].update(completed=sum(x['completed']=='true' for x in rr),contacts=sum(int(x['contacts']) for x in rr),
                    tasks_started=sum(int(x['tasks_started']) for x in rr),true_returns=sum(int(x['true_returns']) for x in rr),assists=sum(int(x['assists']) for x in rr))
            for g in ('manual','stationary'):
                delta=np.array([float(v['active']['f1'])-float(v[g]['f1']) for v in pp])
                result['vs_'+g]=dict(mean=float(delta.mean()),wins=int((delta>1e-9).sum()),ties=int((abs(delta)<=1e-9).sum()),losses=int((delta< -1e-9).sum()))
            print('FIXED_ROUTE_SUMMARY',json.dumps(result,ensure_ascii=False),flush=True)
    print('FIXED_ROUTE_METRICS_BEGIN')
    print((out/'metrics.csv').read_text(),end='')
    print('FIXED_ROUTE_METRICS_END')
    print('FIXED_ROUTE_TASKS_BEGIN')
    print((out/'tasks.csv').read_text(),end='')
    print('FIXED_ROUTE_TASKS_END')
if __name__=='__main__':main()
