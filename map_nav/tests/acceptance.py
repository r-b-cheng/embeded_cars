#!/usr/bin/env python3
"""50 deterministic navigation trials in the repository's existing robot_sim.
The evaluator alone reads ground_truth. Java Navigator receives a known-map file
and protocol telemetry; portable production C receives sensor observations only.
"""
from __future__ import annotations
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import ctypes as C
import gzip
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time
from collections import deque
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
NAV=ROOT/'map_nav'
sys.path.insert(0,str(ROOT/'envs'));sys.path.insert(0,str(NAV/'tools'))
from robot_sim import RobotEnvironment, WorldMap
from convert_map import convert


def manifest() -> list[dict]:
    """Farthest-point sampling on footprint-safe cells, not a hand-picked route."""
    cases=[]
    for mi,source in enumerate(sorted((ROOT/'envs/maps').glob('*.json'))):
        w=WorldMap.load(source);x0,y0,x1,y1=w.bounds
        step=.1
        width=round((x1-x0)/step);height=round((y1-y0)/step)
        free={(ix,iy) for iy in range(height) for ix in range(width)
              if w.clearance((x0+(ix+.5)*step,y0+(iy+.5)*step))>.38}
        components=[];unseen=set(free)
        while unseen:
            start=min(unseen);unseen.remove(start);component={start};q=deque([start])
            while q:
                a,b=q.popleft()
                for p in ((a+1,b),(a-1,b),(a,b+1),(a,b-1)):
                    if p in unseen:unseen.remove(p);component.add(p);q.append(p)
            components.append(component)
        comp=max(components,key=len)
        candidates=sorted(p for p in comp if p[0]%2==0 and p[1]%2==0 and
                          w.clearance((x0+(p[0]+.5)*step,y0+(p[1]+.5)*step))>.45)
        if len(candidates)<5:raise RuntimeError(f'{source.name}: fewer than five dispersed feasible starts')
        chosen=[candidates[0]]
        while len(chosen)<5:
            remaining=[p for p in candidates if p not in chosen]
            chosen.append(max(remaining,key=lambda p:(min((p[0]-q[0])**2+(p[1]-q[1])**2 for q in chosen),p)))
        for si,p in enumerate(chosen):
            # Opposite, reachable part of the largest navigable component.
            dist={p:0};q=deque([p])
            while q:
                a,b=q.popleft()
                for r in ((a+1,b),(a-1,b),(a,b+1),(a,b-1)):
                    if r in comp and r not in dist:dist[r]=dist[(a,b)]+1;q.append(r)
            goal=max(candidates,key=lambda r:(dist[r],r))
            yaw=[0,math.pi/2,math.pi,-math.pi/2,math.pi/4][si]
            start=[x0+(p[0]+.5)*step,y0+(p[1]+.5)*step,yaw]
            end=[x0+(goal[0]+.5)*step,y0+(goal[1]+.5)*step]
            cases.append({'case':f'{mi+1:02d}-{si+1}','map':source.name,'seed':41000+mi*100+si,
                          'start':start,'goal':end,'map_sha256':w.sha256,
                          'shortest_grid_m':dist[goal]*step,'selection':'farthest-point, largest 4-connected safe component'})
    return cases


class Controller:
    def __init__(self):
        self.lib=C.CDLL(str(NAV/'build/libmapnav.so'))
        self.lib.sim_reset.argtypes=[];self.lib.sim_reset.restype=None
        self.lib.sim_feedback.argtypes=[C.c_uint32,C.c_uint32,C.c_uint32,C.c_float,C.c_int]
        self.lib.sim_feedback.restype=None
        self.lib.sim_tick.argtypes=[C.c_uint32,C.c_int];self.lib.sim_tick.restype=None
        self.lib.sim_range.argtypes=[C.c_uint32,C.c_int];self.lib.sim_range.restype=None
        self.lib.sim_output.argtypes=[C.c_uint];self.lib.sim_output.restype=C.c_int
        self.lib.sim_command.argtypes=[C.c_char_p,C.c_uint32];self.lib.sim_command.restype=C.c_int
        self.lib.sim_reply.argtypes=[C.c_uint];self.lib.sim_reply.restype=C.c_char_p
        self.lib.sim_trigger.argtypes=[];self.lib.sim_trigger.restype=C.c_int
        self.lib.sim_reset()
    def output(self,i):return self.lib.sim_output(i)
    def request(self,command,seq,now):
        line=f'{seq} N {command}'.encode()
        if not self.lib.sim_command(line,now):raise AssertionError(f'bad generated request {line!r}')
    def reply(self,seq):return self.lib.sim_reply(seq).decode().strip()


def run_case(case:dict,profile:str='nominal',outdir:str|None=None,limit_s:int=600,trace_inputs:bool=False,engine:str='native')->dict:
    out=Path(outdir) if outdir else NAV/'reports'/profile
    out.mkdir(parents=True,exist_ok=True)
    source=ROOT/'envs/maps'/case['map'];mapfile=out/(Path(case['map']).stem+'.nav')
    # Concurrent identical conversion is avoided by parent; single-case use still works.
    if not mapfile.exists():convert(source,mapfile)
    if engine=='arm':
        from arm_engine import ArmController
        c=ArmController()
    else:c=Controller()
    rng=random.Random(case['seed']+555)
    noisy=profile!='nominal'
    sensors={
      'sonar':{'type':'ultrasonic','frequency_hz':100,'mount':[.06,0,0],
               'noise_std_m':.008 if noisy else 0,'dropout_probability':.03 if noisy else 0,
               'servo_min_rad':math.radians(-35),'servo_max_rad':math.radians(35)},
      'imu':{'type':'imu','frequency_hz':100,'gyro_bias_rad_s':.012 if noisy else 0,
             'gyro_noise_std_rad_s':.002 if noisy else 0,'gyro_bias_walk_rad_s_sqrt_s':.00002 if noisy else 0},
      'encoder':{'type':'encoder','frequency_hz':100,'ticks_per_rev':20}}
    robot={'radius_m':.1,'wheel_base_m':.135,'wheel_radius_m':.0325,
           'motor_tau_s':.08,'max_wheel_speed_m_s':.30,
           'left_gain':.96 if noisy else 1,'right_gain':1.04 if noisy else 1,
           'left_slip':.005 if noisy else 0,'right_slip':.010 if noisy else 0}
    env=RobotEnvironment(source,sensors=sensors,robot=robot,seed=case['seed'])
    true_start=case['start'].copy()
    if noisy:true_start[0]+=.02;true_start[1]-=.015;true_start[2]+=math.radians(1)
    env.reset(pose=true_start)
    args=['java','-Xmx128m','-cp',str(NAV/'build/java'),'org.embeddedcars.mapnav.HostRunner',str(mapfile),
          str(case['start'][0]*1000),str(case['start'][1]*1000),str(case['start'][2]),
          str(case['goal'][0]*1000),str(case['goal'][1]*1000)]
    host=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1)
    log=gzip.open(out/(case['case']+'.jsonl.gz'),'wt',encoding='utf-8')
    raw=gzip.open(out/(case['case']+'-inputs.jsonl.gz'),'wt',encoding='utf-8') if trace_inputs else None
    unsigned=[0,0];previous=[0,0];pending=None;last_servo=0;last_imu_seq=-1
    max_cpu_ms=0.0;budget_misses=0
    seq=0;command='S';last_command='';result='timeout';reason='simulation time limit';navstats=[0]*4
    estimates=[];truth_path=[];errors=[];commands=0;max_host_ms=0;wall=time.perf_counter()
    initial={'event':'header','case':case,'profile':profile,'sensors':sensors,'robot':robot,
             'truth_usage':'evaluation only','sonar_adapter':'100 Hz cached world sampling, only used at C trigger; echo flight delay applied'}
    log.write(json.dumps(initial,ensure_ascii=False)+'\n')
    try:
        for tick in range(limit_s*100):
            now=tick*10;obs=env.robot.get_observations()
            enc=obs['encoder']['data']
            for i,k in enumerate(('left_ticks','right_ticks')):
                unsigned[i]+=abs(enc[k]-previous[i]);previous[i]=enc[k]
            imu=obs['imu'];valid=imu['sequence']!=last_imu_seq
            last_imu_seq=imu['sequence']
            valid=valid and not(noisy and rng.random()<.02)
            if profile=='fault' and 16000<=now<16250:valid=False
            gyro=float(imu['data']['angular_velocity_rad_s'][2])
            c.lib.sim_feedback(now,*unsigned,gyro,int(valid))
            if raw:raw.write(json.dumps(['feedback',now,*unsigned,gyro,int(valid)])+'\n')
            if pending and now>=pending[0]:
                c.lib.sim_range(now,pending[1])
                if raw:raw.write(json.dumps(['range',now,pending[1]])+'\n')
                pending=None
            c.lib.sim_tick(now,0)
            if raw:raw.write(json.dumps(['tick',now,0])+'\n')
            servo=c.output(2)
            if servo!=last_servo:
                env.robot.set_servo('sonar',servo*math.pi/180000);last_servo=servo;pending=None
            trigger=c.lib.sim_trigger()
            if raw:raw.write(json.dumps(['trigger',trigger])+'\n')
            if trigger:
                sonar=obs['sonar']['data'];d=sonar['distance_m']
                valid_range=sonar['status']=='hit' and abs(sonar['bearing_rad']-servo*math.pi/180000)<.001
                mm=round(d*1000) if valid_range else -1
                delay=math.ceil((sonar['echo_time_s'] or .030)*100)*10
                pending=(now+max(10,delay),mm)
            if tick%10==0:
                frame=c.reply(seq)
                before=time.perf_counter()
                host.stdin.write(frame+'\n');host.stdin.flush()
                response=host.stdout.readline().strip()
                max_host_ms=max(max_host_ms,(time.perf_counter()-before)*1000)
                fields=response.split('|')
                if len(fields)!=5:raise RuntimeError('host response: '+response+' '+host.stderr.read())
                command,status,pose,stats,reason=fields
                estimate=list(map(float,pose.split()));navstats=list(map(int,stats.split()))
                c.request(command,seq,now)
                if raw:raw.write(json.dumps(['command',now,f'{seq} N {command}'])+'\n')
                if raw:raw.write(json.dumps(['check',now,c.reply(seq),c.output(0),c.output(1),c.output(2)])+'\n')
                # Evaluation-only true pose; not returned to either controller.
                truth=env.ground_truth()
                error=math.hypot(estimate[0]/1000-truth['pose'][0],estimate[1]/1000-truth['pose'][1])
                errors.append(error);estimates.append(estimate);truth_path.append(truth['pose'])
                if command!=last_command:commands+=1;last_command=command
                log.write(json.dumps({'t_ms':now,'request':command,'telemetry':frame,'estimate':estimate,
                                      'truth':truth['pose'],'collisions':truth['collision_count'],'status':reason},ensure_ascii=False)+'\n')
                if status in ('done','failed'):
                    result=status;break
                seq=(seq+1)&65535
            env.robot.set_motor_pwm(c.output(0),c.output(1))
            if engine=='arm':
                cpu_ms=c.budget_ms();max_cpu_ms=max(max_cpu_ms,cpu_ms)
                if cpu_ms>10:
                    budget_misses+=1;c.request('S',seq,now);env.robot.stop()
                    result='budget_miss';reason='assumed MCU budget exceeded 10 ms';break
            env.step(.01)
        # Remove drive and let simulated wheels settle; stopping command must be effective.
        c.request('S',seq,now);env.robot.stop();env.step(.5)
        truth=env.ground_truth()
        final_error=math.hypot(truth['pose'][0]-case['goal'][0],truth['pose'][1]-case['goal'][1])
        success=result=='done' and final_error<=.15 and truth['collision_count']==0
        report={**case,'profile':profile,'success':success,'result':result,'reason':reason,
                'sim_seconds':round(env.time_s,3),'wall_seconds':round(time.perf_counter()-wall,3),
                'terminal_error_m':round(final_error,5),'pose_rmse_m':round(float(np.sqrt(np.mean(np.square(errors)))),5) if errors else None,
                'max_pose_error_m':round(max(errors),5) if errors else None,'collision_count':truth['collision_count'],
                'scans':navstats[0],'corrections':navstats[1],'plans':navstats[2],'recoveries':navstats[3],
                'commands':commands,'max_host_step_ms':round(max_host_ms,2),'final_truth':truth['pose'],
                'trace':case['case']+'.jsonl.gz','engine':engine,
                'cpu_budget_max_ms':round(max_cpu_ms,4),'budget_misses':budget_misses,
                'cpu':c.metrics() if engine=='arm' else None}
        (out/(case['case']+'.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        return report
    finally:
        env.robot.stop();env.close();log.close()
        if raw:raw.close()
        host.stdin.close()
        try:host.wait(timeout=3)
        except subprocess.TimeoutExpired:host.kill();host.wait()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile',choices=['nominal','noisy','fault'],default='nominal')
    p.add_argument('--engine',choices=['native','arm'],default='native')
    p.add_argument('--case');p.add_argument('--workers',type=int,default=4)
    p.add_argument('--limit',type=int,default=600);p.add_argument('--trace-inputs',action='store_true')
    a=p.parse_args();cases=manifest();out=NAV/'reports'/(a.profile+'-'+a.engine)
    out.mkdir(parents=True,exist_ok=True)
    (NAV/'reports/manifest.json').write_text(json.dumps(cases,indent=2)+'\n')
    for file in sorted((ROOT/'envs/maps').glob('*.json')):convert(file,out/(file.stem+'.nav'))
    selected=[c for c in cases if not a.case or c['case']==a.case]
    if not selected: p.error('unknown case identifier')
    if a.workers<1 or a.workers>16 or a.limit<1 or a.limit>1800: p.error('invalid worker count or simulation limit')
    results=[]
    if a.case:
        results=[run_case(selected[0],a.profile,str(out),a.limit,a.trace_inputs,a.engine)]
        print(json.dumps(results[0],ensure_ascii=False,indent=2),flush=True)
    else:
        with ProcessPoolExecutor(max_workers=a.workers) as pool:
            futures={pool.submit(run_case,c,a.profile,str(out),a.limit,a.trace_inputs,a.engine):c for c in selected}
            for f in as_completed(futures):
                result=f.result();results.append(result)
                print(result['case'],result['success'],result['reason'],result['terminal_error_m'],flush=True)
    results.sort(key=lambda r:r['case'])
    (out/'summary.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    print(f"Passed {sum(r['success'] for r in results)}/{len(results)}; collisions {sum(r['collision_count'] for r in results)}")
    if not all(r['success'] for r in results): raise SystemExit(1)

if __name__=='__main__':main()
