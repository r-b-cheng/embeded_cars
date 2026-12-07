package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Arrays;
import java.util.HashSet;

/** Phone-side, task-local sonar mapper. All distances in mm and angles in degrees.
 * Conservative inverse model, view-conditioned arc carving, and bounded NBV.
 * Independent of Android APIs so the actual controller can be host-tested.
 */
final class ActiveSonar {
    static final int N=161, MID=N/2, CELL=50, RANGE=3500;
    static final int LIMIT=500, PLAN_LIMIT=420, CLEAR=225, SEED_CLEAR=400;
    static final long DEADLINE=90000, EXPLORE_UNTIL=55000, WAIT_SCAN=2600;
    static final int MAX_VIEWS=3, PWM=55, TURN_PWM=70;
    // Provisional 60 mm transducer mount from envs/configs/noisy.json. Measure on the car.
    static final int MOUNT_FORWARD=60;
    static final double HIT_HALF=15, FREE_HALF=7.5, BAND=60;
    static final float OCC=.65f, FREE=-.8f;
    static final class Reading {
        final double x,y,a,d;
        Reading(double x,double y,double a,double d) {this.x=x;this.y=y;this.a=a;this.d=d;}
    }
    static final class Arc {
        final double x,y,a,d;
        final BitSet cells;
        Arc(Reading r,BitSet c) {x=r.x;y=r.y;a=r.a;d=r.d;cells=c;}
    }
    static final class LocalMap {
        final float[] free=new float[N*N], evidence=new float[N*N];
        final short[] freeViews=new short[N*N];
        final int[] lastFreeKey=new int[N*N];
        final ArrayList<Arc> arcs=new ArrayList<>();
        final BitSet possibleHit=new BitSet(N*N);
        final HashSet<Long> used=new HashSet<>();
        int independentViews;
        double safetyMargin;
        final boolean carving;
        static int id(double x,double y) {
            int i=(int)Math.round(x/CELL)+MID,j=(int)Math.round(y/CELL)+MID;
            return i<0||i>=N||j<0||j>=N?-1:i*N+j;
        }
        static double x(int id){return (id/N-MID)*CELL;}
        static double y(int id){return (id%N-MID)*CELL;}
        static long key(double x,double y,double a) {
            return (((long)Math.round(x/100)+1000)*2001+Math.round(y/100)+1000)*24+
                Math.floorMod((int)Math.round(a/15),24);
        }
        LocalMap(){this(true);}
        LocalMap(boolean carving){this.carving=carving;Arrays.fill(lastFreeKey,-1);}
        void integrate(ArrayList<Reading> batch, double px,double py,double heading) {
            // Repeated telemetry and repeated scans at an unchanged view do not multiply confidence.
            if (!used.add(key(px,py,heading))) return;
            int view=++independentViews;
            BitSet batchFree=new BitSet(N*N);
            ArrayList<Arc> additions=new ArrayList<>();
            for (Reading r:batch) {
                if (!(r.d>=20 && r.d<=RANGE)) continue; // missing echo is unknown
                BitSet arc=new BitSet(N*N);
                int reach=(int)Math.ceil((r.d+BAND)/CELL);
                int cx=(int)Math.round(r.x/CELL)+MID,cy=(int)Math.round(r.y/CELL)+MID;
                double angle=Math.toRadians(r.a), ux=Math.cos(angle),uy=Math.sin(angle);
                double fcos=Math.cos(Math.toRadians(FREE_HALF)),hcos=Math.cos(Math.toRadians(HIT_HALF));
                for(int i=Math.max(0,cx-reach);i<=Math.min(N-1,cx+reach);i++)
                    for(int j=Math.max(0,cy-reach);j<=Math.min(N-1,cy+reach);j++){
                        int id=i*N+j; double dx=x(id)-r.x,dy=y(id)-r.y,d=Math.hypot(dx,dy);
                        if(d<45||d>r.d+BAND) continue;
                        double c=(dx*ux+dy*uy)/d;
                        if(c>=fcos && d<r.d-BAND) batchFree.set(id);
                        if(c>=hcos && Math.abs(d-r.d)<=BAND) arc.set(id);
                    }
                if(!arc.isEmpty()) additions.add(new Arc(r,arc));
            }
            // A hit in this batch takes precedence over free evidence from another beam.
            for(Arc a:additions) batchFree.andNot(a.cells);
            for(int id=batchFree.nextSetBit(0);id>=0;id=batchFree.nextSetBit(id+1)){
                if(lastFreeKey[id]!=view){
                    free[id]=Math.max(-4,free[id]-.85f);
                    freeViews[id]=(short)Math.min(100,freeViews[id]+1);lastFreeKey[id]=view;
                }
            }
            // Arc carving: remove contradicted candidate cells only from independent views,
            // with a second free observation. No invented center-ray hit.
            if(carving) for(Arc old:arcs){
                if(Math.hypot(old.x-px,old.y-py)<90 &&
                   Math.abs(wrap(old.a-heading))<25) continue;
                for(int id=old.cells.nextSetBit(0);id>=0;id=old.cells.nextSetBit(id+1))
                    if(batchFree.get(id)&&freeViews[id]>=2) old.cells.clear(id);
            }
            arcs.removeIf(a->a.cells.isEmpty());
            arcs.addAll(additions);
            rebuild();
        }
        void rebuild(){
            System.arraycopy(free,0,evidence,0,free.length);
            possibleHit.clear();
            for(Arc a:arcs){
                possibleHit.or(a.cells);
                float weight=(float)(1.8/Math.sqrt(Math.max(1,a.cells.cardinality())));
                for(int i=a.cells.nextSetBit(0);i>=0;i=a.cells.nextSetBit(i+1))
                    evidence[i]=Math.min(4,evidence[i]+weight);
            }
        }
        boolean safeDisk(double px,double py) {
            if(Math.hypot(px,py)>PLAN_LIMIT+1) return false;
            int reach=(int)Math.ceil((CLEAR+CELL+safetyMargin)/CELL);
            int cx=(int)Math.round(px/CELL)+MID,cy=(int)Math.round(py/CELL)+MID;
            for(int i=cx-reach;i<=cx+reach;i++)for(int j=cy-reach;j<=cy+reach;j++){
                if(i<0||j<0||i>=N||j>=N)return false;
                int id=i*N+j;double xx=x(id),yy=y(id);
                if(Math.hypot(xx-px,yy-py)>CLEAR+CELL*.71+safetyMargin)continue;
                // Any surviving arc is a possible collision, even if its occupancy score is low.
                if(possibleHit.get(id)) return false;
                if(evidence[id]>=OCC)return false;
                // Only the explicitly operator-verified initial disk can supply prior free space.
                if(Math.hypot(xx,yy)+CELL*.71<=SEED_CLEAR)continue;
                if(evidence[id]>FREE||freeViews[id]<2)return false;
            }
            return true;
        }
        boolean safePath(double x,double y,double a,double b){
            int n=Math.max(1,(int)Math.ceil(Math.hypot(a-x,b-y)/25));
            for(int i=0;i<=n;i++)if(!safeDisk(x+(a-x)*i/n,y+(b-y)*i/n))return false;
            return true;
        }
        // A cheap occlusion-aware NBV proxy: visible frontier/uncertain cells plus
        // angular separation from unresolved arcs. This is not exact mutual information.
        double gain(double px,double py,double heading){
            BitSet visited=new BitSet(N*N);
            double value=0;
            for(int offset=-80;offset<=80;offset+=10){
                double a=Math.toRadians(heading+offset);
                for(int d=100;d<=2500;d+=CELL){
                    int id=id(px+d*Math.cos(a),py+d*Math.sin(a));
                    if(id<0)break;
                    if(evidence[id]>=OCC)break;
                    if(!visited.get(id)){
                        visited.set(id);
                        double p=1/(1+Math.exp(-evidence[id]));
                        double entropy=-p*Math.log(p)-(1-p)*Math.log(1-p);
                        value+=entropy*Math.exp(-d/2200.0)*(freeViews[id]==0?.45:1);
                    }
                }
            }
            for(Arc arc:arcs){
                int count=arc.cells.cardinality();
                if(count<2)continue;
                int i=arc.cells.nextSetBit(0); double dx=x(i)-px,dy=y(i)-py;
                double a=Math.toDegrees(Math.atan2(dy,dx));
                if(Math.abs(wrap(a-heading))>80||Math.hypot(dx,dy)>2500)continue;
                double original=Math.toDegrees(Math.atan2(y(i)-arc.y,x(i)-arc.x));
                value+=Math.min(8,count)*Math.abs(Math.sin(Math.toRadians(a-original)));
            }
            return value;
        }
        double[] best(double px,double py,ArrayList<double[]> visited){
            // Reserve maximum task uncertainty for both outbound and return paths.
            double savedMargin=safetyMargin;safetyMargin=50;
            double best=Double.NEGATIVE_INFINITY;double[] result=null;
            for(int radius:new int[]{75,150,225,300,375}) for(int a=0;a<360;a+=45){
                double x=radius*Math.cos(Math.toRadians(a)),y=radius*Math.sin(Math.toRadians(a));
                boolean old=false;
                for(double[] p:visited)if(Math.hypot(x-p[0],y-p[1])<60){old=true;break;}
                if(old||!safePath(px,py,x,y)||!safePath(x,y,0,0))continue;
                for(int h=0;h<360;h+=45){
                    double score=gain(x,y,h)-.035*(Math.hypot(x-px,y-py)+Math.hypot(x,y));
                    if(score>best){best=score;result=new double[]{x,y,h,score};}
                }
            }
            safetyMargin=savedMargin;
            return result!=null&&best>5?result:null;
        }
    }
    enum Phase { SCAN, MOVE, RETURN, RESTORE, DONE }
    final LocalMap map=new LocalMap();
    final PoseFusion pose=new PoseFusion();
    final SonarMatcher reference=new SonarMatcher();
    final ArrayList<double[]> visited=new ArrayList<>(), trace=new ArrayList<>();
    final double originX,originY,originHeading;
    final long started,epoch;
    boolean running=true, returned=false;
    String status="局部建图 · 初始扫描", command="S";
    Phase phase=Phase.SCAN;
    int id,views=1,scanIndex,actions;
    long actionAt,parkAt=-1,parkBoard,invalidAt=-1;
    long maxUpdateNs,maxPlanNs;
    double gx,gy,scanHeading,px,py,heading;
    int[] offsets={0,90,180,270};
    final Reading[] samples=new Reading[3];
    ActiveSonar(Frame f,long now,int lastId){
        originX=f.x;originY=f.y;originHeading=f.headingDegrees();heading=originHeading;
        pose.reset(0,0,originHeading,f.boardMs);
        started=now;epoch=f.scanEpoch;id=Math.max(lastId,f.taskId)%65535;
        scanHeading=originHeading;visited.add(new double[]{0,0});trace.add(new double[]{0,0});
    }
    static double wrap(double a){return Math.IEEEremainder(a,360);}
    static boolean ready(Frame f){
        return f!=null&&f.full&&f.peripherals&&f.imuReady&&f.parked()&&
            f.sonarEnabled&&!f.sonarStopOnly&&f.servoMode==0&&f.fault==0&&
            f.routeStatus!=Frame.ROUTE_ACTIVE;
    }
    void abort(String why){
        if(!running)return;running=false;phase=Phase.DONE;command="S";
        status="局部建图未完成 · "+why;
    }
    void beginReturn(){
        phase=Phase.RETURN;parkAt=-1;gx=gy=0;status="局部建图 · 返回起点";
    }
    void issue(char action,int amount,long now){
        if(++actions>80){abort("动作次数上限");return;}
        id=id%65535+1;command=action+" "+id+" "+amount+" "+(action=='A'?TURN_PWM:PWM)+" 0";
        actionAt=now;invalidAt=-1;parkAt=-1;
    }
    boolean turn(Frame f,double target,long now){
        double e=wrap(target-heading);
        if(Math.abs(e)<=2)return false;
        if(!map.safeDisk(px,py)){abort("转向净空不足");return true;}
        issue('A',(int)Math.round(Math.max(-90,Math.min(90,e))),now);
        return true;
    }
    void tick(Frame f,long now){
        if(!running)return;
        if(!pose.predict(f.x-originX,f.y-originY,f.headingDegrees(),f.boardMs)) {
            abort("位姿时间戳或增量异常");return;
        }
        px=pose.x;py=pose.y;heading=pose.degrees();
        if(pose.positionSigma()>100){abort("定位不确定性过大");return;}
        map.safetyMargin=Math.min(50,2*pose.positionSigma());
        if(Math.hypot(px,py)>LIMIT||now-started>=DEADLINE){abort("越界或任务超时，已请求停车");return;}
        if(!f.full||!f.peripherals||!f.imuReady||f.fault!=0||f.scanEpoch!=epoch||
            !f.sonarEnabled||f.sonarStopOnly||f.servoMode!=0||f.routeStatus==Frame.ROUTE_ACTIVE||
            f.state==2||f.state==4||f.state==5||f.state>=7){
            abort("外设状态、障碍或控制反馈异常");return;
        }
        if(!"S".equals(command)){
            if(f.state==3){
                if(invalidAt<0)invalidAt=now;
                if(now-invalidAt>1500){abort("有效回波不足");return;}
            }else invalidAt=-1;
            if(now-actionAt>10000){abort("单段动作超时");return;}
            if(f.taskId==id&&f.state==6){
                command="S";parkAt=-1;
                trace.add(new double[]{px,py});
            }
            return;
        }
        if(!f.parked())return;
        if(now-started>=EXPLORE_UNTIL&&(phase==Phase.SCAN||phase==Phase.MOVE))beginReturn();
        if(phase==Phase.MOVE||phase==Phase.RETURN){
            double d=Math.hypot(gx-px,gy-py);
            if(d<=25){
                if(phase==Phase.RETURN){phase=Phase.RESTORE;return;}
                visited.add(new double[]{px,py});views++;
                offsets=new int[]{-45,0,45};scanIndex=0;parkAt=-1;phase=Phase.SCAN;
                reference.beginView();
                status="局部建图 · 第 "+views+" 个观测位置";
                return;
            }
            if(!map.safePath(px,py,gx,gy)||!map.safePath(px,py,0,0)){
                abort("没有已确认的安全往返通道");return;
            }
            double target=Math.toDegrees(Math.atan2(gy-py,gx-px));
            if(turn(f,target,now))return;
            int step=(int)Math.round(Math.min(100,d));
            double a=Math.toRadians(heading);
            if(!map.safePath(px,py,px+step*Math.cos(a),py+step*Math.sin(a))){
                abort("直行扫掠净空不足");return;
            }
            issue('D',step,now);return;
        }
        if(phase==Phase.RESTORE){
            if(turn(f,originHeading,now))return;
            returned=Math.hypot(px,py)<=30&&Math.abs(wrap(heading-originHeading))<=3;
            running=false;phase=Phase.DONE;
            status=returned?(map.independentViews==0?"无有效回波 · 估计位姿已返回":views==1?"原地建图结束 · 无安全或预算充足的选点":"局部建图完成 · 估计位姿已返回"):"局部建图结束 · 返程误差超标";
            return;
        }
        if(phase!=Phase.SCAN)return;
        if(scanIndex>=offsets.length){
            if(views>=MAX_VIEWS||now-started>EXPLORE_UNTIL-12000){beginReturn();return;}
            long cpu=System.nanoTime();
            double[] next=map.independentViews>=3?map.best(px,py,visited):null;
            maxPlanNs=Math.max(maxPlanNs,System.nanoTime()-cpu);
            if(next==null){beginReturn();return;}
            gx=next[0];gy=next[1];scanHeading=next[2];phase=Phase.MOVE;parkAt=-1;
            status="局部建图 · 主动选择观测点";return;
        }
        if(turn(f,scanHeading+offsets[scanIndex],now))return;
        if(parkAt<0){parkAt=now;parkBoard=f.boardMs;Arrays.fill(samples,null);return;}
        boolean all=true;
        for(int i=0;i<3;i++){
            Frame.Ray r=f.rays[i];
            if(r!=null&&samples[i]==null){
                long delta=(r.stamp-parkBoard)&0xffffffffL,age=(f.boardMs-r.stamp)&0xffffffffL;
                if(delta>0&&delta<0x80000000L&&age<=1400&&r.mm>=20&&r.mm<=RANGE&&
                   Math.hypot(r.x-f.x,r.y-f.y)<=40&&Math.abs(wrap(r.angle-f.angle))<=45){
                    // car_measure_echo stores chassis center, not transducer position.
                    double body=Math.toRadians(r.angle-f.bearing[i]);
                    samples[i]=new Reading(r.x-originX+MOUNT_FORWARD*Math.cos(body),
                        r.y-originY+MOUNT_FORWARD*Math.sin(body),r.angle,r.mm);
                }
            }
            if(samples[i]==null)all=false;
        }
        if(!all&&now-parkAt<WAIT_SCAN)return;
        ArrayList<Reading> batch=new ArrayList<>();
        for(Reading r:samples)if(r!=null)batch.add(r);
        if(!batch.isEmpty()){
            long cpu=System.nanoTime();
            reference.correct(pose,batch); // Frozen before this position's first scan.
            px=pose.x;py=pose.y;heading=pose.degrees();
            ArrayList<Reading> corrected=new ArrayList<>();
            for(Reading r:batch)corrected.add(pose.transform(r));
            map.integrate(corrected,px,py,heading);
            maxUpdateNs=Math.max(maxUpdateNs,System.nanoTime()-cpu);
        }
        scanIndex++;parkAt=-1;
        status="局部建图 · 视角 "+map.independentViews+" · 圆弧 "+map.arcs.size();
    }
    String summary(){
        int occupied=0,clear=0;
        for(float e:map.evidence){if(e>=OCC)occupied++;else if(e<=FREE)clear++;}
        return status+"\n有效扫描视角 "+map.independentViews+"；观测位置 "+views+
            "\n障碍格 "+occupied+"；空闲格 "+clear+
            "\n墙面修正 "+pose.accepted+" 次；位置 σ "+Math.round(pose.positionSigma())+" mm"+
            String.format(java.util.Locale.ROOT,"\n估计返程误差 %.1f cm / %.1f°",
                Math.hypot(px,py)/10,Math.abs(wrap(heading-originHeading)))+
            String.format(java.util.Locale.ROOT,"\n手机计算峰值：更新 %.1f ms / 选点 %.1f ms",maxUpdateNs/1e6,maxPlanNs/1e6);
    }
}
