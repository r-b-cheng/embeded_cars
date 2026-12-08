"""Optional original envs RobotEnvironment backend. The scripted operator alone reads truth.
Mapping gets the same schema as the analytic bench; do not treat ideal signed simulator ticks as physical direction sensing.
"""
import math
import numpy as np
from mapping import BEARINGS, PITCH, TRACK, wrap
from experiment import route


def collect_gym(scene, seed, stress=False):
    from robot_sim import RobotEnvironment
    name,(w,h),poly,walls,_=scene
    world={'version':1,'units':'m','name':name,'bounds':[0,0,w,h],'polygons':poly,'walls':walls}
    start,ops=route(scene); rng=np.random.default_rng(seed)
    robot={'radius_m':.15,'wheel_base_m':TRACK,'wheel_radius_m':PITCH*20/(2*np.pi),'motor_tau_s':.06,'max_wheel_speed_m_s':.30,'left_slip':.01 if not stress else .022,'right_slip':.016 if not stress else .034,'left_gain':1.0,'right_gain':.98}
    sensors={'ultrasonic':{'frequency_hz':10,'min_range_m':.03,'max_range_m':2.,'beam_width_deg':30,'mount':[.06,0,0],'servo_settle_s':.14,'noise_std_m':.010 if not stress else .018,'dropout_probability':.05 if not stress else .12},'imu':{'frequency_hz':100,'gyro_noise_std_rad_s':.005,'gyro_bias_rad_s':.004,'gyro_bias_walk_rad_s_sqrt_s':.0002},'encoder':{'frequency_hz':100,'ticks_per_rev':20}}
    frames=[];truth=[]
    with RobotEnvironment(world,sensors=sensors,robot=robot,physics_dt_s=.01,seed=seed) as env:
        env.reset(pose=start);port=env.robot;old=np.array([0,0]);bias=0.;motion=[];acc=np.zeros(3); ticks=0
        def step():
            nonlocal old,acc,ticks
            o=env.step();e=o['encoder']['data']; counts=np.array([e['left_ticks'],e['right_ticks']]);inc=(counts-old)*PITCH;old=counts
            g=o['imu']['data']['angular_velocity_rad_s'][2]-bias;acc+=np.array([*inc,g*.01]);ticks+=1
            if ticks==10:motion.append(acc.tolist());acc=np.zeros(3);ticks=0
            return o
        def stop():
            port.stop()
            for _ in range(40):step()
        # Calibrate from stationary sensor samples; never use truth in estimator.
        bias=float(np.mean([env.step()['imu']['data']['angular_velocity_rad_s'][2] for _ in range(100)]))
        for distance,angle in ops:
            p=np.array(env.ground_truth()['pose']); desired=wrap(p[2]+angle); begin=p.copy()
            if abs(angle)>1e-7:
                for _ in range(500):
                    yaw=env.ground_truth()['pose'][2]; err=wrap(desired-yaw)
                    if abs(err)<math.radians(.6):break
                    power=float(np.clip(abs(err)*95,15,48));sign=np.sign(err);port.set_motor_pwm(-sign*power,sign*power);step()
                else:raise ValueError('operator turn timeout')
            elif distance>0:
                for _ in range(500):
                    pose=np.array(env.ground_truth()['pose']); err=distance-(pose[:2]-begin[:2])@np.array([np.cos(desired),np.sin(desired)])
                    if err<.006:break
                    power=float(np.clip(err*250,14,45));adjust=float(np.clip(wrap(desired-pose[2])*90,-12,12));port.set_motor_pwm(power-adjust,power+adjust);step()
                else:raise ValueError('operator travel timeout')
            stop()
            if env.ground_truth()['collision_count']:raise ValueError('operator route collided in original Gym')
            scan=[]
            for a in BEARINGS:
                port.set_servo('ultrasonic',float(a)); raw=[];seen=set()
                for i in range(65):
                    o=step()['ultrasonic']; d=o['data'];seq=o['sequence']
                    if i>=35 and seq not in seen:
                        seen.add(seq)
                        if d['status']=='hit':raw.append(d['distance_m'])
                r=float(np.median(raw)) if len(raw)>=2 and max(raw)-min(raw)<.09 else None
                scan.append([float(a),r,min(1.,len(raw)/3) if r is not None else 0.])
            if ticks:motion.append(acc.tolist());acc=np.zeros(3);ticks=0
            # Stationary IMU residuals integrate only once; use actual sampled increments above.
            frames.append({'motion':motion,'scan':scan});motion=[];truth.append(env.ground_truth()['pose'])
    return frames,np.array(truth),start
