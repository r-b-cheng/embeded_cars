"""Five closed-loop phone/production-C-control missions, not mere replay.
Reuses the existing 10 ms differential-drive test plant; replaces only its world
and sonar with independent finite-sector geometry. No perfect pose to Java.
"""
from __future__ import annotations
import ctypes as ct,json,math,subprocess,sys
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'fusion/tools'))
from simulate import ROOT,scenes

GEOMETRY=r'''
static int scene;
static const double edges[5][9][4] = { EDGES };
static const int edge_counts[5]={COUNTS};
void sim_set_scene(int n){scene=n;}
static double wrap(double x){return remainder(x,2*pi);}
static double point_distance(double x,double y,const double *e){
    double dx=e[2]-e[0],dy=e[3]-e[1],u=fmax(0,fmin(1,((x-e[0])*dx+(y-e[1])*dy)/(dx*dx+dy*dy)));
    return hypot(x-e[0]-u*dx,y-e[1]-u*dy);
}
static bool solid(double a,double b){
    if(fabs(a)>2000||fabs(b)>2000)return true;
    for(int i=0;i<edge_counts[scene];i++)if(point_distance(a,b,edges[scene][i])<10)return true;
    return false;
}
static double range_cone(double px,double py,double a){
    double best=INFINITY,half=15*pi/180;
    for(int i=0;i<edge_counts[scene];i++){
        const double *e=edges[scene][i];double ax=e[0]-px,ay=e[1]-py,bx=e[2]-px,by=e[3]-py;
        double dx=bx-ax,dy=by-ay,u=fmax(0,fmin(1,-(ax*dx+ay*dy)/(dx*dx+dy*dy)));
        double candidates[3][2]={{ax,ay},{bx,by},{ax+u*dx,ay+u*dy}};
        for(int k=0;k<3;k++){double x=candidates[k][0],y=candidates[k][1];
            if(fabs(wrap(atan2(y,x)-a))<=half)best=fmin(best,hypot(x,y));}
        for(int k=-1;k<=1;k+=2){double ux=cos(a+k*half),uy=sin(a+k*half),den=ux*dy-uy*dx;
            if(fabs(den)<1e-9)continue;
            double t=(ax*dy-ay*dx)/den,v=(ax*uy-ay*ux)/den;
            if(t>=0&&v>=0&&v<=1)best=fmin(best,t);}
    }
    return best;
}
double sim_true_heading(void){return theta*180/pi;}
'''
def main():
    build=ROOT/'sonar_mapping/hybrid-build';build.mkdir(parents=True,exist_ok=True)
    s=(ROOT/'patrol/tests/sim_car.c').read_text()
    start=s.index('static const double boxes');end=s.index('void sim_reset',start)
    worlds=list(scenes().values())
    edges=','.join('{'+','.join('{'+','.join(map(str,e))+'}' for e in w)+'}' for w in worlds)
    s=s[:start]+GEOMETRY.replace('EDGES',edges).replace('COUNTS',','.join(str(len(w)) for w in worlds))+s[end:]
    before='''        int mm = 20;
        while (mm <= 4000 && !solid(x + mm * cos(a), y + mm * sin(a)))
            mm += 10;'''
    assert before in s
    s=s.replace(before,'''        double range = range_cone(x+60*cos(theta),y+60*sin(theta),a);
        int mm = isfinite(range) ? (int)lround(range) : 4001;''')
    (build/'scene_car.c').write_text(s)
    subprocess.run(['cc','-O2','-shared','-fPIC','-std=c11','-Wall','-Wextra','-Werror','-I'+str(ROOT/'patrol/firmware'),str(build/'scene_car.c'),str(ROOT/'patrol/firmware/control.c'),str(ROOT/'patrol/firmware/protocol.c'),'-lm','-o',str(build/'scene_car.so')],check=True)
    subprocess.run(['javac','--release','8','-encoding','UTF-8','-cp',str(build),'-d',str(build),str(ROOT/'patrol/tests/HybridProtocolMission.java'),str(ROOT/'patrol/android/src/org/embeddedcars/patrol/WallCalibration.java'),str(ROOT/'patrol/android/src/org/embeddedcars/patrol/HybridSonar.java'),str(ROOT/'patrol/android/src/org/embeddedcars/patrol/Frame.java'),str(ROOT/'sonar_mapping/java/Mapping.java')],check=True)
    sim=ct.CDLL(str(build/'scene_car.so'));sim.sim_line.argtypes=[ct.c_char_p,ct.c_uint32];sim.sim_line.restype=ct.c_char_p;sim.sim_true_heading.restype=ct.c_double
    results=[]
    for idx,name in enumerate(scenes()):
        sim.sim_reset();sim.sim_set_scene(idx)
        child=subprocess.Popen(['java','-ea','-cp',str(build),'org.embeddedcars.patrol.HybridProtocolMission'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        now=0;radius=0
        try:
            for line in child.stdout:
                if now>135000:raise RuntimeError('mission deadline')
                for tick in range(now+10,now+101,10):
                    sim.sim_tick(tick);radius=max(radius,math.hypot(sim.sim_true_x(),sim.sim_true_y()))
                now+=100;reply=sim.sim_line(line.rstrip(b'\r\n'),now)
                if not reply:raise RuntimeError('invalid protocol')
                child.stdin.write(reply if reply.endswith(b'\n') else reply+b'\n');child.stdin.flush()
            child.wait(timeout=10)
            stderr=child.stderr.read().decode()
            if child.returncode:raise RuntimeError(stderr)
            result=json.loads(stderr.strip().splitlines()[-1]);result.update(scene=name,true_x_mm=sim.sim_true_x(),true_y_mm=sim.sim_true_y(),true_heading_deg=math.remainder(sim.sim_true_heading(),360),max_radius_mm=radius,contacts=sim.sim_contacts(),sim_seconds=now/1000)
            assert result['contacts']==0 and radius<=530
            results.append(result);print(result)
        finally:
            if child.poll() is None:child.kill();child.wait()
    (build/'protocol_scenes.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':main()
