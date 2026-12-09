"""Geometry-keypoint experiment, using the exact original manual route and V6.
Run from any directory; see KEYPOINT_EXPERIMENT.md. No production edits.
"""
from __future__ import annotations
import argparse, csv, json, pathlib, subprocess
import numpy as np
from scipy.ndimage import distance_transform_edt
import fixed_route_bench as base
from mapping import OCC, FREE

# Frozen before experiments. (Zero-based original route leg, desired stop xy,
# feature xy, reason.) Features are only offline experimental design/evaluation.
# The autonomous controller does not receive any geometry, feature, or true pose.
STATIONS = {
    'room': [
        (0,(2,.65),(2,0),'straight wall control'),
        (1,(3.35,3.16),(4,4),'far corner approach'),
        (2,(.85,3.35),(0,4),'opposite corner approach')],
    'box': [
        (0,(1.5,.65),(1.5,1.4),'lower-left obstacle corner'),
        (1,(3.35,2.45),(2.3,2.5),'upper-right obstacle corner'),
        (2,(1.5,3.35),(1.5,2.5),'upper-left obstacle corner')],
    'L': [
        (2,(3.5,1.35),(3.5,2),'horizontal inner wall'),
        (2,(2.05,1.35),(2,2),'inner elbow'),
        (3,(1.35,2.8),(2,2.8),'vertical inner wall')],
    'T': [
        (0,(2.3,1.85),(1.8,2),'junction entry'),
        (1,(.65,2.45),(0,2.45),'left arm end'),
        (2,(3.8,2.45),(3.2,2),'right junction edge')],
    'slant': [
        (0,(2.2,.65),(2.2,1.3),'central slant obstacle tip'),
        (1,(4.25,1.55),(5,1.2),'right slanted wall endpoint'),
        (4,(.9,2.45),(0,2.5),'left slanted wall endpoint')],
    'staggered': [
        (0,(2.18,1.06),(1.9,1.7),'front wall end'),
        (2,(3.25,1.65),(3.6,2.5),'far wall right end'),
        (3,(2.45,1.85),(2.25,2.5),'back wall beyond front edge')],
}
ROI_RADIUS=.75

def clearance(x, edges):
    a=edges[:,0];v=edges[:,1]-a
    t=np.clip(np.sum((x-a)*v,axis=1)/np.sum(v*v,axis=1),0,1)
    return float(np.min(np.linalg.norm(x-a-t[:,None]*v,axis=1)))

def spec(scene, path, schedule):
    # Import the original generator; only replace checkpoint labels.
    info=base.spec(scene,path)
    targets=np.asarray(info['targets'])
    _,ops=base.route(scene)
    travel=np.cumsum([abs(s) for s,a in ops])
    bounds=np.r_[0,np.cumsum(np.linalg.norm(np.diff(scene[-1],axis=0),axis=1))]
    translation=[i for i,(s,a) in enumerate(ops) if s>0 and i<len(ops)-1]
    edges=base.segments(scene)
    uniform=[cp['op'] for cp in info['checkpoints']]
    cps=[]
    for n,(leg,mark,feature,label) in enumerate(STATIONS[scene[0]],1):
        choices=[i for i in translation if bounds[leg]+1e-7<travel[i]<=bounds[leg+1]+1e-7]
        g=min(choices,key=lambda i:np.linalg.norm(targets[i,:2]-mark))
        assert np.linalg.norm(targets[g,:2]-mark)<=.11, (scene[0],label)
        assert clearance(targets[g,:2],edges)>=.4, (scene[0],label)
        assert clearance(np.asarray(feature),edges)<1e-7, (scene[0],label)
        assert np.linalg.norm(targets[g,:2]-feature)<=2, (scene[0],label)
        i=g if schedule=='geometry' else uniform[n-1]
        cps.append(dict(op=int(i),point=n,x=float(targets[i,0]),y=float(targets[i,1]),
                        yaw=float(targets[i,2]),feature=list(feature),reason=label,
                        geometry_op=int(g),uniform_op=int(uniform[n-1]),
                        route_distance_m=float(travel[i]),
                        nominal_clearance_m=clearance(targets[i,:2],edges)))
    assert all(a['op']<b['op'] for a,b in zip(cps,cps[1:]))
    assert len(cps)==3
    info['checkpoints']=cps;info['schedule']=schedule
    labels={c['op']:c['point'] for c in cps}
    # Exact original geometry and all original manual targets, including turns.
    with path.open('w') as f:
        print(scene[0],*scene[1],len(edges),len(targets),file=f)
        for e in edges.reshape(-1,4):print(*e,file=f)
        for i,t in enumerate(targets):print(*t,labels.get(i,0),file=f)
    return info

def roi(origin,shape,center,region):
    y,x=np.indices(shape)
    return region & (((origin[0]+(x+.5)*base.CELL-center[0])**2+
                       (origin[1]+(y+.5)*base.CELL-center[1])**2)<=ROI_RADIUS**2)

def quality(p,seen,wall,region):
    # Same wall threshold and 10 cm matching tolerance as the original report.
    # Both predictions and true wall cells are restricted to this fixed ROI.
    gt=wall&region;pred=(p>=OCC)&region
    assert gt.any() and region.any()
    dt=distance_transform_edt(~gt)*base.CELL
    dp=distance_transform_edt(~pred)*base.CELL if pred.any() else np.full_like(dt,99.)
    precision=float(np.mean(dt[pred]<=.10)) if pred.any() else 0.
    recall=float(np.mean(dp[gt]<=.10))
    return dict(f1=2*precision*recall/max(1e-12,precision+recall),
                precision=precision,recall=recall,
                known=float(np.mean(((p>=OCC)|(p<=FREE))[region])),
                ghost=int(np.sum(pred&(dt>.10))),
                false_free=int(np.sum(gt&seen&(p<=FREE))))

def evidence(scene, folder, out, info, rows, tasks):
    by_task={(t['scene'],t['seed'],t['profile'],t['protocol'],t['group'],int(t['checkpoint'])):t for t in tasks}
    stations=[]
    for row in rows:
        key=tuple(row[k] for k in ('scene','seed','profile','protocol','group'))
        tag='-'.join(key)
        origin,p,seen,valid,*_=base.read_map(folder/(tag+'.bin'),scene)
        wall,region=base.truth_grid(scene,origin,p.shape)
        masks=[roi(origin,p.shape,c['feature'],region) for c in info['checkpoints']]
        union=np.logical_or.reduce(masks)
        row['schedule']=info['schedule']
        row.update({'feature_'+k:v for k,v in quality(p,seen,wall,union).items()})
        for cp,mask in zip(info['checkpoints'],masks):
            i=cp['point'];bpath=folder/(tag+f'-cp{i}-before.bin')
            apath=folder/(tag+f'-cp{i}-after.bin')
            task=by_task.get((*key,i),{})
            reached=bpath.exists()
            rec={k:row[k] for k in ('scene','seed','profile','protocol','group','schedule')}
            rec.update(checkpoint=i,op=cp['op'],x=cp['x'],y=cp['y'],
                       feature_x=cp['feature'][0],feature_y=cp['feature'][1],
                       reason=cp['reason'],reached=str(reached).lower(),
                       started=task.get('started','false'),true_return=task.get('true_return',''),
                       extra_frames=task.get('extra_frames','0'),status=task.get('status','NO_LOCAL_TASK' if reached else 'NOT_REACHED'))
            rec.update({'final_'+k:v for k,v in quality(p,seen,wall,mask).items()})
            if reached:
                _,pb,sb,*_=base.read_map(bpath,scene)
                if row['group']=='manual':
                    pa,sa=pb,sb
                else:
                    assert apath.exists(), (tag,i)
                    _,pa,sa,*_=base.read_map(apath,scene)
                before=quality(pb,sb,wall,mask);after=quality(pa,sa,wall,mask)
                if row['seed']=='100':
                    np.savez_compressed(out/(tag+f'-cp{i}.npz'),origin=origin,wall=wall,
                        region=mask,before=pb,after=pa,before_seen=sb,after_seen=sa)
            else:
                before={k:'' for k in quality(p,seen,wall,mask)}
                after=before.copy()
            for k in before:
                rec['before_'+k]=before[k];rec['after_'+k]=after[k]
                rec['delta_'+k]=after[k]-before[k] if reached else ''
            stations.append(rec)
    for t in tasks:t['schedule']=info['schedule']
    return stations

def main():
    a=argparse.ArgumentParser()
    a.add_argument('--out',type=pathlib.Path,required=True)
    a.add_argument('--schedule',choices=['geometry','uniform'],required=True)
    a.add_argument('--protocol',choices=['live3','legacy7'],required=True)
    a.add_argument('--seeds',type=int,default=5);a.add_argument('--first-seed',type=int,default=100)
    a.add_argument('--scene',choices=list(STATIONS))
    a.add_argument('--design-only',action='store_true')
    args=a.parse_args();out=args.out.resolve();out.mkdir(parents=True,exist_ok=True)
    routes=[];rows=[];tasks=[];stations=[]
    if not args.design_only:
        classes=out/'classes';classes.mkdir(exist_ok=True)
        jsrc=base.ROOT/'patrol/android/src/org/embeddedcars/patrol'
        subprocess.run(['javac','--release','8','-encoding','UTF-8','-d',str(classes),
            str(base.ROOT/'sonar_mapping/java/Mapping.java'),str(jsrc/'Frame.java'),str(jsrc/'HybridSonar.java'),
            str(base.ROOT/'patrol/tests/FixedRouteBench.java'),str(base.ROOT/'patrol/tests/KeypointBench.java')],check=True)
    for scene in base.SCENES:
        if args.scene and scene[0]!=args.scene:continue
        name=scene[0];sp=out/(name+'.route');info=spec(scene,sp,args.schedule);routes.append(info)
        if args.design_only:continue
        work=out/(name+'-'+args.protocol);work.mkdir(exist_ok=True)
        subprocess.run(['java','-Xmx512m','-cp',str(classes),'org.embeddedcars.patrol.KeypointBench',
            str(sp),str(work),str(args.first_seed),str(args.seeds),args.protocol],check=True)
        r,t=base.evaluate(scene,work,out);stations+=evidence(scene,work,out,info,r,t)
        rows+=r;tasks+=t
        for p in work.glob('*.bin'):p.unlink()
        base.save_csv(out/'metrics.csv',rows);base.save_csv(out/'tasks.csv',tasks)
        base.save_csv(out/'stations.csv',stations)
    (out/'routes.json').write_text(json.dumps(routes,indent=2))
    if not args.design_only:
        assert len(rows)==len(routes)*args.seeds*2*3
        assert len(stations)==len(rows)*3
        print('KEYPOINT_EVIDENCE',args.schedule,args.protocol,len(rows),len(tasks),len(stations),flush=True)

if __name__=='__main__':main()
