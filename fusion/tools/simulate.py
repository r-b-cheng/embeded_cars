"""Five equal-input replay scenes; actual C car_feedback and production Android Java.
Ground truth is confined to sensor generation and scoring. No map/true pose is
passed to production filters. 100 Hz C feedback, 10 Hz phone packets. All mm/rad.
"""
from __future__ import annotations
import argparse, csv, ctypes as C, io, json, math, subprocess, sys, hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'envs'))
from robot_sim.geometry import cone_distance

def scenes():
    room=[[-2000,-2000,2000,-2000],[2000,-2000,2000,2000],[2000,2000,-2000,2000],[-2000,2000,-2000,-2000]]
    return {
      'room':room,
      'staggered':room+[[650,120,650,1300],[1450,-1200,1450,120]],
      'corner':room+[[800,-400,800,2000],[800,-400,2000,-400]],
      'corridor':[[-2000,-650,2000,-650],[2000,-650,2000,650],[2000,650,-2000,650],[-2000,650,-2000,-650]],
      'oblique':room+[[650,-800,1300,650],[-1000,-500,-650,-500],[-650,-500,-650,-150],[-650,-150,-1000,-150],[-1000,-150,-1000,-500]]}

class Firmware:
    def __init__(self,path):
        self.lib=C.CDLL(str(path));self.lib.fb_step.argtypes=[C.c_uint,C.c_uint,C.c_uint,C.c_double,C.c_int,C.c_int]
        self.lib.fb_pose.argtypes=[C.POINTER(C.c_double)];self.out=(C.c_double*3)()
    def reset(self):self.lib.fb_reset()
    def step(self,*args):self.lib.fb_step(*args)
    def pose(self):self.lib.fb_pose(self.out);return list(self.out)

def compile_sources(out):
    out.mkdir(parents=True,exist_ok=True)
    # Baseline is immutable and pinned; git is available in CI. An explicit
    # baseline source copy also supports a source archive without .git history.
    old=out/'legacy_control.c'
    if not old.exists():
        old.write_bytes(subprocess.check_output(['git','show','1dff8256f2018f795680c0c907f7f4ec82c99a60:patrol/firmware/control.c'],cwd=ROOT))
    if hashlib.sha256(old.read_bytes()).hexdigest() != 'f5278e47b0698d0815fd7d3dfa941c640348cefbe1c0bb6e115cdbe6d4aab1fa':
        raise RuntimeError('baseline source hash mismatch')
    for name,src in [('legacy',old),('signed',ROOT/'patrol/firmware/control.c')]:
        subprocess.run(['cc','-O2','-std=c11','-Wall','-Wextra','-Werror','-fPIC','-shared','-I'+str(ROOT/'patrol/firmware'),str(src),str(ROOT/'fusion/tests/feedback_bridge.c'),'-lm','-o',str(out/(name+'.so'))],check=True)
    java=ROOT/'patrol/android/src/org/embeddedcars/patrol'
    subprocess.run(['javac','--release','8','-encoding','UTF-8','-d',str(out/'java'),*[str(java/f) for f in ['ActiveSonar.java','Frame.java','PoseFusion.java','SonarMatcher.java']],str(ROOT/'fusion/tests/FusionReplay.java')],check=True)

class Case:
    tick_mm=204.2*1.021/20
    def __init__(self,fw,seed,stress,wall,summary,record_cpu=False):
        self.fw=fw
        for f in fw:f.reset()
        self.rng=np.random.default_rng(seed);self.stress=stress;self.wall=np.array(wall,float).reshape(-1,2,2)
        self.xy=np.zeros(2);self.yaw=0.;self.travel=np.zeros(2);self.phase=self.rng.uniform(0,1,2);self.now=0;self.lines=[];self.max_radius=0
        self.mcu=[]
        self.record_cpu=record_cpu
        self.cpu_rng=np.random.default_rng(seed+100000) # independent: never changes estimator inputs
        self.summary=summary;self.yaw_bias=self.rng.normal(0,.025 if stress else .005)
    def tick(self,l,r,dyaw,gyro_error=0,lateral=0):
        self.now+=10
        ds=(l+r)*.5;h=dyaw*.5;mid=self.yaw+h
        self.xy+=ds*np.sinc(h/math.pi)*np.array([math.cos(mid),math.sin(mid)])
        self.xy+=lateral*np.array([-math.sin(mid),math.cos(mid)])
        self.yaw+=dyaw;self.travel+=np.abs([l,r]);self.max_radius=max(self.max_radius,float(np.linalg.norm(self.xy)))
        counts=np.floor(self.travel/self.tick_mm+self.phase).astype(int)
        gyro=math.degrees(dyaw)+gyro_error+self.yaw_bias*.01+self.rng.normal(0,.002)
        entry=[self.now,int(counts[0]),int(counts[1]),gyro,int(np.sign(l))*70,int(np.sign(r))*70]
        echo_sector=-1;echo_mm=-1
        if self.record_cpu and self.now%150==0:
            echo_sector=(0,1,0,2)[(self.now//150-1)%4]
            bearing=(0,35,-35)[echo_sector]
            origin=self.xy+60*np.array([math.cos(self.yaw),math.sin(self.yaw)])
            d=cone_distance(origin,self.yaw+math.radians(bearing),math.radians(30),self.wall,3500)
            if math.isfinite(d) and d>=20 and self.cpu_rng.random()>=.05:
                echo_mm=max(20,int(round(d+self.cpu_rng.normal(0,10))))
        self.mcu.append(entry+[echo_sector,echo_mm])
        for f in self.fw:f.step(*entry)
        if self.now%100==0:
            a,b=[f.pose() for f in self.fw]
            # Mirrors mm and millidegree wire quantization, not ground truth.
            a=[round(a[0]),round(a[1]),round(a[2],3)];b=[round(b[0]),round(b[1]),round(b[2],3)]
            self.lines.append('P '+str(self.now)+' '+' '.join(f'{v:.6f}' for v in a+b+list(self.xy)))
    def stop(self,n=20):
        for _ in range(n):self.tick(0,0,0)
    def turn(self):
        # Reuse measured wheel asymmetry/effective rotation scale from the 90deg
        # bench segment, with its limits stated in profile.json (no XY truth).
        row=self.summary[int(self.rng.choice([0,2,4,6,7]))];scale=90/abs(float(row['cmd_angle']));left=float(row['wheel_left_mm'])*scale;right=float(row['wheel_right_mm'])*scale;angle=math.radians(float(row['gyro_angle'])*scale)
        asym=self.rng.normal(0,.025 if self.stress else .005)
        left*=1+asym;right*=1-asym
        n=100;err=self.rng.normal(0,1.0 if self.stress else .41)
        lateral=self.rng.normal(0,8 if self.stress else 0)
        for _ in range(n):self.tick(-left/n,right/n,angle/n,err/n,lateral/n)
        self.stop()
    def straight(self):
        n=120
        l=180*(1+self.rng.normal(0,.006));r=180*(1+self.rng.normal(0,.006));yaw=(r-l)/135
        for _ in range(n):self.tick(l/n,r/n,yaw/n)
        self.stop()
    def scan(self):
        self.lines.append('B')
        for _ in range(4):
            for servo in [-35,0,35]:
                self.stop(20)
                mount=self.xy+60*np.array([math.cos(self.yaw),math.sin(self.yaw)])
                d=cone_distance(mount,self.yaw+math.radians(servo),math.radians(30),self.wall,3500)
                if not math.isfinite(d) or self.rng.random()<.05:d=-1
                else:
                    d+=self.rng.normal(0,10)
                    if self.stress and self.rng.random()<.05:d+=self.rng.uniform(200,700)
                    d=max(20,d)
                self.lines.append(f'R {d:.3f} {servo}')
            self.lines.append('U');self.turn()
    def run(self):
        self.stop();self.scan()
        for _ in range(4):self.straight();self.scan();self.turn()
        self.lines.append('E')
        return self.lines

def main():
    p=argparse.ArgumentParser();p.add_argument('--seeds',type=int,default=10);p.add_argument('--seed-start',type=int,default=100);p.add_argument('--out',type=Path,default=ROOT/'fusion/results');args=p.parse_args()
    out=args.out;out.mkdir(parents=True,exist_ok=True);build=ROOT/'fusion/build';compile_sources(build)
    fw=[Firmware(build/(s+'.so')) for s in ['legacy','signed']]
    summary=list(csv.DictReader((ROOT/'chassis_cal/data/measured/summary.csv').open()))
    lines=[];radii=[]
    for name,wall in scenes().items():
      for profile in ['nominal','stress']:
        for seed in range(args.seed_start,args.seed_start+args.seeds):
            lines.append(f'C {name} {profile} {seed}')
            lines+=['W '+' '.join(map(str,w)) for w in wall]
            case=Case(fw,seed,profile=='stress',wall,summary,seed==args.seed_start and profile=='nominal');lines+=case.run();radii.append(case.max_radius)
            if seed==args.seed_start and profile=='nominal':
                with (out/(name+'_mcu.csv')).open('w',newline='') as f:
                    writer=csv.writer(f);writer.writerow(['ms','left','right','gyro_deg','duty_left','duty_right','echo_sector','echo_mm']);writer.writerows(case.mcu)
    trace='\n'.join(lines)+'\n'
    import gzip
    with gzip.open(out/'replay.txt.gz','wt') as f:f.write(trace)
    proc=subprocess.run(['java','-Dfile.encoding=UTF-8','-cp',str(build/'java'),'org.embeddedcars.patrol.FusionReplay',str(out/'grids')],input=trace,text=True,capture_output=True,check=True)
    header='scene,profile,seed,mode,pose_rmse_mm,pose_max_mm,end_pose_error_mm,wall_precision,wall_recall,wall_f1,corrections,max_phone_update_ms\n'
    (out/'five_scenes.csv').write_text(header+proc.stdout)
    (out/'scenes.json').write_text(json.dumps(scenes(),indent=2))
    meta={'scenes':5,'seeds':args.seeds,'seed_start':args.seed_start,'profiles':['nominal','stress'],'modes':['legacy_pivot_freeze','signed_odometry','signed_plus_fusion'],
      'mcu_feedback_hz':100,'phone_hz':10,'beam_deg_assumed':30,'range_sigma_mm_assumed':10,'dropout_assumed':.05,
      'gyro_error_per_turn_deg_nominal_assumed_from_internal_consistency':.41,'stress_gyro_error_deg_assumed':1.,'stress_lateral_per_turn_mm_assumed':8,
      'stress_long_echo_probability_assumed':.05,'wheel_tick_mm':Case.tick_mm,'max_true_center_radius_mm':max(radii),
      'scope':'Equal commanded-trajectory replay; no truth in production filter; this is not a new autonomous return-rate trial.'}
    (out/'profile.json').write_text(json.dumps(meta,indent=2))
    print(proc.stdout.splitlines()[-3:]);print(meta)
if __name__=='__main__':main()
