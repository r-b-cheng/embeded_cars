"""Reproduce fixed-route robustness evaluation without changing plant or scoring.
All six original scenes, three frozen stations, live three-direction sonar.
No ground-truth pose or geometry is passed into HybridSonar. Failed routes count.
"""
from __future__ import annotations
import argparse, json, pathlib, subprocess
from pathlib import Path
import numpy as np
import fixed_route_bench as base
from keypoint_bench import STATIONS, spec, evidence

def main():
    a=argparse.ArgumentParser()
    a.add_argument('--out',type=pathlib.Path,required=True)
    a.add_argument('--variant',type=int,default=7)
    a.add_argument('--seeds',type=int,default=10)
    a.add_argument('--first-seed',type=int,default=1000)
    a.add_argument('--source-dir',type=pathlib.Path,help='Archived HybridSonar.java and Mapping.java candidate')
    a.add_argument('--stationary-variant',type=int,default=6)
    a.add_argument('--scene',choices=list(STATIONS))
    args=a.parse_args()
    if args.seeds<1 or args.first_seed<0:a.error('seeds must be positive; first seed nonnegative')
    out=args.out.resolve();out.mkdir(parents=True,exist_ok=True)
    classes=out/'classes';classes.mkdir(exist_ok=True)
    jsrc=base.ROOT/'patrol/android/src/org/embeddedcars/patrol'
    mapping=args.source_dir/'Mapping.java' if args.source_dir else base.ROOT/'sonar_mapping/java/Mapping.java'
    hybrid=args.source_dir/'HybridSonar.java' if args.source_dir else jsrc/'HybridSonar.java'
    subprocess.run(['javac','--release','8','-encoding','UTF-8','-d',str(classes),
        str(mapping),str(jsrc/'Frame.java'),str(hybrid),
        str(base.ROOT/'patrol/tests/FixedRouteBench.java'),str(base.ROOT/'patrol/tests/RobustRouteBench.java')],check=True)
    import hashlib, shutil, time
    srcs=[mapping,hybrid,jsrc/'Frame.java',Path(__file__),base.ROOT/'sonar_mapping/java/keypoint_bench.py',base.ROOT/'sonar_mapping/java/fixed_route_bench.py',base.ROOT/'patrol/tests/FixedRouteBench.java',base.ROOT/'sonar_mapping/experiment.py',base.ROOT/'patrol/tests/RobustRouteBench.java']
    (out/'manifest.json').write_text(json.dumps(dict(args={k:str(v) for k,v in vars(args).items()},sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in srcs}),indent=2))
    shutil.copy(hybrid,out/'HybridSonar.java')
    shutil.copy(mapping,out/'Mapping.java')
    rows=[];tasks=[];routes=[];stations=[]
    for scene in base.SCENES:
        if args.scene and scene[0]!=args.scene:continue
        sp=out/(scene[0]+'.route');info=spec(scene,sp,'geometry');routes.append(info)
        work=out/(scene[0]+'-live3');work.mkdir(exist_ok=True)
        subprocess.run(['java','-Xmx512m','-cp',str(classes),'org.embeddedcars.patrol.RobustRouteBench',
            str(sp),str(work),str(args.first_seed),str(args.seeds),'live3',str(args.variant),str(args.stationary_variant)],check=True)
        r,t=base.evaluate(scene,work,out);stations+=evidence(scene,work,out,info,r,t)
        # Preserve every final map and trace; all runs, including failures, are scored.
        for row in r:
            tag='-'.join(str(row[k]) for k in ('scene','seed','profile','protocol','group'))
            origin,p,seen,*_=base.read_map(work/(tag+'.bin'),scene)
            wall,region=base.truth_grid(scene,origin,p.shape)
            np.savez_compressed(out/(tag+'.npz'),origin=origin,prob=p,seen=seen,wall=wall,region=region)
        rows+=r;tasks+=t
        base.save_csv(out/'metrics.csv',rows);base.save_csv(out/'tasks.csv',tasks);base.save_csv(out/'stations.csv',stations)
    (out/'routes.json').write_text(json.dumps(routes,indent=2))
    assert len(rows)==len(routes)*args.seeds*2*3
    keys=['f1','feature_f1','xy_rmse_m','extra_seconds','extra_frames','false_free','true_returns','contacts']
    summary=[]
    for profile in ('nominal','stress'):
        for group in ('manual','stationary','active'):
            rr=[row for row in rows if row['profile']==profile and row['group']==group]
            entry=dict(profile=profile,group=group,n=len(rr))
            entry.update({k:float(np.mean([float(row[k]) for row in rr])) for k in keys})
            summary.append(entry)
            print(profile,group,json.dumps(entry),flush=True)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
if __name__=='__main__':main()
