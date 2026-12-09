"""No-new-hardware feedback from existing DriveLog TSV or exported grid CSV.
All metrics are repeatability/self-consistency, not externally measured accuracy.
"""
from __future__ import annotations
import argparse,csv,json,pathlib,subprocess
import numpy as np
ROOT=pathlib.Path(__file__).resolve().parents[2]

def replay(log:pathlib.Path,out:pathlib.Path,start:int|None,end:int|None):
    out.mkdir(parents=True,exist_ok=True);classes=out/'classes';classes.mkdir(exist_ok=True)
    src=ROOT/'patrol/android/src/org/embeddedcars/patrol'
    subprocess.run(['javac','--release','8','-encoding','UTF-8','-d',str(classes),
        str(ROOT/'sonar_mapping/java/Mapping.java'),str(src/'Frame.java'),str(src/'HybridSonar.java'),
        str(ROOT/'patrol/tests/RobustLogReplay.java')],check=True)
    cmd=['java','-cp',str(classes),'org.embeddedcars.patrol.RobustLogReplay',str(log.resolve()),str(out.resolve())]
    if (start is None)!=(end is None):raise ValueError('Specify both --from-ms and --to-ms')
    if start is not None:cmd += [str(start),str(end)]
    subprocess.run(cmd,check=True)
    a=np.genfromtxt(out/'observations.csv',names=True,delimiter=',',ndmin=1)
    stats=[]
    for channel in range(3):
        q=a[a['channel']==channel];z=q['range_mm'];valid=(z>=30)&(z<=2000)
        stats.append(dict(channel=channel,unique_echoes=len(q),invalid_fraction=float(np.mean(~valid)) if len(q) else None,
            valid_echoes=int(valid.sum())))
    # No global range standard deviation: a moving car sees changing true distances.
    result=dict(warning='No external truth. Range spread over a moving route is NOT sensor noise.',channels=stats)
    (out/'echo-summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))

def compare(first:pathlib.Path,second:pathlib.Path,out:pathlib.Path):
    a=np.genfromtxt(first,names=True,delimiter=',',ndmin=1)
    b=np.genfromtxt(second,names=True,delimiter=',',ndmin=1)
    for z in (a,b):
        if not {'x_m','y_m','probability','seen'}<=set(z.dtype.names):raise ValueError('Expected HybridPanel map CSV')
        if not np.isfinite(z['probability']).all():raise ValueError('Non-finite probabilities')
    a=a[np.lexsort((a['x_m'],a['y_m']))];b=b[np.lexsort((b['x_m'],b['y_m']))]
    if len(a)!=len(b) or not np.allclose(np.c_[a['x_m'],a['y_m']],np.c_[b['x_m'],b['y_m']],atol=.00001,rtol=0):
        raise ValueError('Grid origins/cell coordinates differ. Repeat with same physical and app origin; no automatic fitting is applied.')
    pa,pb=a['probability'],b['probability'];oa,ob=pa>=.65,pb>=.65;fa,fb=pa<=.35,pb<=.35
    known_a=oa|fa;known_b=ob|fb;observed=(a['seen']>0)|(b['seen']>0)
    result=dict(warning='Repeatability only; two consistently wrong maps can agree. No ICP/rotation/scale alignment applied.',
        grid_cells=len(a),observed_union_cells=int(observed.sum()),known_cells_a=int(known_a.sum()),known_cells_b=int(known_b.sum()),
        occupied_cells_a=int(oa.sum()),occupied_cells_b=int(ob.sum()),
        occupied_iou=float(np.sum(oa&ob)/np.sum(oa|ob)) if (oa|ob).any() else None,
        occupied_free_disagreement_cells=int(np.sum((oa&fb)|(ob&fa))),
        mean_probability_difference_on_observed_union=float(np.mean(np.abs(pa[observed]-pb[observed]))) if observed.any() else None)
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))

def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='task',required=True)
    q=sub.add_parser('replay');q.add_argument('log',type=pathlib.Path);q.add_argument('--out',type=pathlib.Path,required=True)
    q.add_argument('--from-ms',type=int);q.add_argument('--to-ms',type=int)
    q=sub.add_parser('compare');q.add_argument('first',type=pathlib.Path);q.add_argument('second',type=pathlib.Path)
    q.add_argument('--out',type=pathlib.Path,required=True)
    args=p.parse_args()
    if args.task=='replay':replay(args.log,args.out,args.from_ms,args.to_ms)
    else:compare(args.first,args.second,args.out)
if __name__=='__main__':main()
