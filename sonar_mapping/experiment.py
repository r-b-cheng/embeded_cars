"""Paired manual-route replay. Default analytic bench; --backend gym uses repository RobotPort.
Ground truth is returned to evaluator, never passed to mapping.run (except surveyed anchors).
"""
import argparse, json, math, csv, pathlib, time
import numpy as np
from scipy.ndimage import distance_transform_edt
from shapely.geometry import LineString, Polygon, Point, box
from shapely.ops import unary_union
from mapping import CELL,PITCH,TRACK,HALF,BEARINGS,wrap,move,run,OCC,FREE

# First five scenes mirror repository envs/maps/01..05. Sixth is a dedicated staggered-wall test.
SCENES=[('room',(4,4),[],[],[(.65,.65),(3.35,.65),(3.35,3.35),(.65,3.35),(.65,.65)]),
 ('box',(4,4),[[(1.5,1.4),(2.3,1.4),(2.3,2.5),(1.5,2.5)]],[],[(.65,.65),(3.35,.65),(3.35,3.35),(.65,3.35),(.65,.65)]),
 ('L',(5,5),[[(2,2),(5,2),(5,5),(2,5)]],[],[(.7,.7),(4.3,.7),(4.3,1.35),(1.35,1.35),(1.35,4.3),(.7,4.3),(.7,.7)]),
 ('T',(5,5),[[(0,0),(1.8,0),(1.8,2),(0,2)],[(3.2,0),(5,0),(5,2),(3.2,2)],[(0,3.2),(5,3.2),(5,5),(0,5)]],[],[(2.3,.65),(2.3,2.45),(.65,2.45),(4.35,2.45),(2.7,2.45),(2.7,.65),(2.3,.65)]),
 ('slant',(5,4),[[(0,2.5),(0,4),(1.8,4)],[(5,0),(3.4,0),(5,1.2)],[(2.2,1.3),(2.7,2.2),(1.8,2.4)]],[],[(.65,.65),(3.45,.65),(4.25,1.55),(4.25,3.35),(1.7,3.35),(.65,2.15),(.65,.65)]),
 ('staggered',(4,4),[],[[(.4,1.7),(1.90,1.7)],[(.4,2.5),(3.6,2.5)]],[(2.02,1.06),(2.65,1.06),(3.25,1.06),(3.25,1.85),(2.45,1.85),(2.45,1.06),(2.02,1.06)])]

def cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]

def segments(scene):
    _,(w,h),poly,walls,_=scene; b=np.array([(0,0),(w,0),(w,h),(0,h)])
    return np.concatenate([np.stack((b,np.roll(b,-1,axis=0)),axis=1)]+[np.stack((np.array(p),np.roll(p,-1,axis=0)),axis=1) for p in poly]+[np.array(w)[None,:,:] for w in walls])

def cone(p,angle,edges,half=HALF):
    # Same nearest-reflector geometric model as envs/robot_sim/geometry.py; no acoustic material model.
    a=edges[:,0]-p; v=edges[:,1]-edges[:,0]; f=np.clip(-np.sum(a*v,axis=1)/np.sum(v*v,axis=1),0,1)
    c=np.concatenate((edges.reshape(-1,2)-p,a+f[:,None]*v)); phi=np.abs(wrap(np.arctan2(c[:,1],c[:,0])-angle))
    vals=list(np.linalg.norm(c[phi<=half+1e-10],axis=1))
    for b in (angle-half,angle+half):
        u=np.array([np.cos(b),np.sin(b)]); den=cross(u,v); ok=np.abs(den)>1e-10
        t=cross(a[ok],v[ok])/den[ok]; s=cross(a[ok],u)/den[ok]; vals+=list(t[(t>=0)&(s>=0)&(s<=1)])
    return min(vals+[np.inf])

def route(scene):
    """Survey operator script, deterministic turns <=30deg and travel <=20cm; no teleportation."""
    p=scene[-1]; first=math.pi/2 if scene[0]=='staggered' else math.atan2(p[1][1]-p[0][1],p[1][0]-p[0][0]); yaw=first
    ops=[(0.,0.)]
    def turn(target):
        nonlocal yaw
        a=wrap(target-yaw); n=max(1,math.ceil(abs(a)/math.radians(30)))
        if abs(a)>1e-8:ops.extend([(0.,a/n)]*n)
        yaw=target
    for a,b in zip(p[:-1],p[1:]):
        d=np.array(b)-a; turn(math.atan2(d[1],d[0])); length=np.linalg.norm(d); n=math.ceil(length/.20); ops.extend([(length/n,0.)]*n)
    turn(first)
    return np.array([*p[0],first]),ops

def simulate(scene,seed,stress=False):
    """Independent analytical bench. Quantized wheel totals + IMU, synthetic errors, collision guard."""
    rng=np.random.default_rng(seed); edges=segments(scene); start,ops=route(scene); p=start.copy(); path=[p.copy()]; frames=[]
    total=np.zeros(2); ticks=np.zeros(2,dtype=int); seen_points=[]
    slip=np.array([.009,.016])+rng.normal(0,.003,2); scale=1+rng.normal(0,.006,2)
    if stress:slip+=np.array([.012,.018]);scale+=np.array([.008,-.008])
    forbidden=unary_union([LineString(e) for e in edges]+[Polygon(x) for x in scene[2]])
    for s,a in ops:
        # An operator follows the scripted trajectory; truth follows bounded constant twist, not exact reset.
        # Control model compensates direction; residual lateral caster slip intentionally unobservable.
        p0=p.copy(); motion=[]; steps=max(1,math.ceil(max(abs(s)/.035,abs(a)/.13)))
        for _ in range(steps):
            sa=s/steps; aa=a/steps; actual_a=aa+rng.normal(0,math.radians(.09 if not stress else .18)) if abs(s)+abs(a)>0 else 0.
            actual_s=sa*(1+rng.normal(0,.006)) if s else (rng.normal(0,.0018 if not stress else .003) if a else 0.)
            q=move(p,(actual_s,actual_a))
            if a:q[:2]+=rng.normal(0,.0008 if not stress else .0018)*np.array([-np.sin(p[2]),np.cos(p[2])])
            if forbidden.distance(Point(*q[:2]))<.15 or any(Polygon(v).contains(Point(*q[:2])) for v in scene[2]):raise ValueError(f'collision {scene[0]} seed {seed} {q}')
            wheels=np.array([actual_s-actual_a*TRACK/2,actual_s+actual_a*TRACK/2])/(1-slip)*scale
            total+=wheels; nt=np.rint(total/PITCH).astype(int); inc=(nt-ticks)*PITCH; ticks=nt
            gyro=actual_a+(math.radians(.10 if not stress else .25)*np.sign(aa)*abs(aa)/.13)+rng.normal(0,math.radians(.045 if not stress else .09)) if abs(s)+abs(a)>0 else 0.
            motion.append([*inc,float(gyro)]);p=q
        scan=[]; sensor=p[:2]+.06*np.array([np.cos(p[2]),np.sin(p[2])])
        for bearing in BEARINGS:
            true_d=cone(sensor,p[2]+bearing,edges); raw=[]
            for _ in range(3):
                if true_d>2 or rng.random()<(.05 if not stress else .12):continue
                v=true_d+rng.normal(0,.010 if not stress else .018)
                if stress and rng.random()<.05:v+=rng.uniform(.15,.5)
                if .03<=v<=2:raw.append(v)
            d=float(np.median(raw)) if len(raw)>=2 and max(raw)-min(raw)<.09 else None
            scan.append([float(bearing),d,len(raw)/3 if d is not None else 0.])
        frames.append({'motion':motion,'scan':scan});path.append(p.copy())
    return frames,np.array(path[1:]),start

def truth_grid(scene,origin,shape):
    edges=segments(scene); y,x=np.indices(shape); xy=np.stack((origin[0]+(x+.5)*CELL,origin[1]+(y+.5)*CELL),axis=-1)
    d=np.full(shape,np.inf)
    for a,b in edges:
        v=b-a; t=np.clip(np.sum((xy-a)*v,axis=-1)/(v@v),0,1);d=np.minimum(d,np.linalg.norm(xy-a-t[...,None]*v,axis=-1))
    w,h=scene[1]; region=(xy[...,0]>=-.10)&(xy[...,0]<=w+.10)&(xy[...,1]>=-.10)&(xy[...,1]<=h+.10)
    return d<=CELL*.72,region

def metrics(r,truth,wall,region):
    pred=(r['prob']>=OCC)&region; gt=wall&region
    dt=distance_transform_edt(~gt)*CELL; dp=distance_transform_edt(~pred)*CELL if pred.any() else np.full_like(dt,99.)
    precision=float(np.mean(dt[pred]<=.10)) if pred.any() else 0.; recall=float(np.mean(dp[gt]<=.10))
    free=(r['prob']<=FREE)&r['seen']; safe=gt&free
    e=r['track']-truth;e[:,2]=wrap(e[:,2]); xy=np.linalg.norm(e[:,:2],axis=1)
    return {'f1':2*precision*recall/max(1e-12,precision+recall),'precision':precision,'recall':recall,'ghost':int(np.sum(pred&(dt>.10))), 'false_free':int(safe.sum()),'xy_rmse_m':float(np.sqrt(np.mean(xy**2))),'yaw_rmse_deg':float(np.degrees(np.sqrt(np.mean(e[:,2]**2)))),'known':float(np.mean(((r['prob']>=OCC)|(r['prob']<=FREE))[region])),'matches':r['matches'],'closed':int(r['closed'])}

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',default='results');parser.add_argument('--seeds',type=int,default=5);parser.add_argument('--first-seed',type=int,default=100);parser.add_argument('--scene',choices=[x[0] for x in SCENES]);parser.add_argument('--backend',choices=['analytic','gym'],default='analytic');parser.add_argument('--modes',default='ABCDEF'); args=parser.parse_args(); out=pathlib.Path(args.out);out.mkdir(parents=True,exist_ok=True)
    rows=[]; skipped=[]
    for scene in SCENES:
        if args.scene and scene[0]!=args.scene:continue
        for stress in (False,True):
            for seed in range(args.first_seed,args.first_seed+args.seeds):
                try:
                    if args.backend=='gym':
                        from gym_adapter import collect_gym
                        frames,truth,start=collect_gym(scene,seed,stress)
                    else:frames,truth,start=simulate(scene,seed,stress)
                except ValueError as e:skipped.append(str(e));continue
                # Surveyed start/end: final anchor is the nominal ground mark, with explicit physical measurement assumption.
                # The simulator's actual endpoint is measured with survey noise (not fed to A-E).
                arng=np.random.default_rng(seed+10000); anchor=truth[-1]+arng.normal(0,[.012,.012,math.radians(1.)]);anchor[2]=wrap(anchor[2]);origin=(scene[1][0]/2-4,scene[1][1]/2-4)
                wall,region=truth_grid(scene,origin,(160,160)); bundle={'truth':truth,'wall':wall,'region':region,'origin':origin}
                for mode in args.modes:
                    t=time.perf_counter();r=run(frames,mode,start,anchor,origin);m=metrics(r,truth,wall,region);rows.append({'scene':scene[0],'stress':int(stress),'seed':seed,'mode':mode,**m,'seconds':time.perf_counter()-t});bundle[mode+'_prob']=r['prob'];bundle[mode+'_track']=r['track'];bundle[mode+'_seen']=r['seen']
                if seed==args.first_seed:
                    np.savez_compressed(out/f'{scene[0]}_{int(stress)}.npz',**bundle)
                    (out/f'{scene[0]}_{int(stress)}_replay.json').write_text(json.dumps({'start':start.tolist(),'anchor':anchor.tolist(),'origin':origin,'frames':frames},allow_nan=False))
                print(scene[0],stress,seed,flush=True)
    if not rows:raise RuntimeError('No valid runs')
    with (out/'metrics.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (out/'skipped.json').write_text(json.dumps(skipped));(out/'config.json').write_text(json.dumps(vars(args),indent=2));print('runs',len(rows),'skipped',skipped)

if __name__=='__main__':main()
