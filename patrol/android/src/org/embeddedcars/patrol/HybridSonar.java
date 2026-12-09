package org.embeddedcars.patrol;

import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

/** Opt-in manual + bounded local active mapping. Java 8; no Android API.
 * Board coordinates in metres, headings in radians. K protocol preserves main's
 * stop-only (5 cm) protection. Missing echoes are missing observations, never
 * task cancellation, invented free space, or motor bypass. */
final class HybridSonar {
    static final double RADIUS=.50, SEED=.40, BODY=.225, STEP=.05;
    static final long BUDGET=240000, EXPLORE=180000, SCAN_MS=4000;
    static final int MAX_VIEWS=5, STRATEGY=7; // R15 experimental self-calibration; strategy ID retained for existing replay tools
    final Mapping.Live map;
    final SonarYawCalibration calibration=new SonarYawCalibration();
    boolean calibrationSweep,calibrationSeek;
    double wallSupport;
    int homeMotion;
    final int variant, explorationVariant;
    int startFrames;
    double yawAccum,lastYaw;
    boolean imuPaused;
    long imuStableSince=-1,lastImuStamp=-1,lastRecoveryBoardMs,lastRecoveryAt;
    final Set<String> used=new HashSet<>();
    final ArrayList<double[]> visits=new ArrayList<>();
    final ArrayList<double[]> samples=new ArrayList<>();
    final long[] stamps={-1,-1,-1};
    boolean open=true,running=false,returned=false,scanReady=false;
    long still=-1,stillBoard,started;
    double[] pose, frozen, home, goal;
    double[] headings;
    int headingIndex,views,id,missingScans;
    int pwm;
    String command="S", status="人工建图 · 停稳采样";
    enum Phase { SCAN, MOVE, RETURN, RESTORE, DONE }
    Phase phase=Phase.DONE;

    HybridSonar(Frame f) {this(f,STRATEGY);}
    HybridSonar(Frame f,int variant) {
        if(variant<0||variant>7)throw new IllegalArgumentException("strategy");this.variant=variant;this.explorationVariant=variant==7?3:variant==6?1:variant;
        pose=pose(f);
        map=new Mapping.Live(new double[]{pose[0]-4,pose[1]-4});
        for(int i=0;i<3;i++)samples.add(new double[0]);
    }
    static double[] pose(Frame f){return new double[]{f.x/1000.0,f.y/1000.0,Math.toRadians(f.headingDegrees())};}
    static double dist(double[] a,double[] b){return Math.hypot(a[0]-b[0],a[1]-b[1]);}
    static double wrap(double a){return Mapping.wrap(a);}
    static long elapsed(long newer,long older){return (newer-older)&0xffffffffL;}
    void resetScan(){still=-1;frozen=null;scanReady=false;for(int i=0;i<3;i++)samples.set(i,new double[0]);}
    void observe(Frame f,long now) {
        if(!open||!f.full||f.rawSonar)return;
        if(!f.imuFresh()){resetScan();return;}
        double[] measured=pose(f);
        pose=variant==7?calibration.predict(measured):measured;
        if(running){yawAccum=variant==7?calibration.turnSince(homeMotion):yawAccum+wrap(pose[2]-lastYaw);lastYaw=pose[2];}
        if(!f.parked()||!f.sonarEnabled||f.servoMode!=0) {resetScan();return;}
        if(frozen==null||dist(measured,frozen)>.012||Math.abs(wrap(measured[2]-frozen[2]))>Math.toRadians(2)){
            resetScan();frozen=measured.clone();still=now;stillBoard=f.boardMs;
        }
        if(scanReady)return;
        if(now-still<500)return;
        for(int i=0;i<3;i++){
            Frame.Ray r=f.rays[i];
            if(r==null||r.stamp==stamps[i]||r.mm<30||r.mm>2000)continue;
            long since=elapsed(r.stamp,stillBoard),age=elapsed(f.boardMs,r.stamp);
            if(since<500||since>=0x80000000L||age>1000||
                Math.hypot(r.x/1000.0-frozen[0],r.y/1000.0-frozen[1])>.04||
                Math.abs(wrap(Math.toRadians(r.angle-f.bearing[i])-frozen[2]))>Math.toRadians(4))continue;
            stamps[i]=r.stamp;
            double[] old=samples.get(i);
            if(old.length<8){double[] next=Arrays.copyOf(old,old.length+1);next[old.length]=r.mm/1000.;samples.set(i,next);}
        }
        ArrayList<Mapping.Beam> beams=new ArrayList<>();
        for(int i=0;i<3;i++){
            Mapping.Beam b=variant==7?robustBeam(Math.toRadians(f.bearing[i]),samples.get(i)):Mapping.Beam.fromEchoes(Math.toRadians(f.bearing[i]),samples.get(i));
            if(b.quality>0&&Double.isFinite(b.distance))beams.add(b);
        }
        if(beams.size()<3&&now-still<SCAN_MS)return;
        if(beams.isEmpty()){
            missingScans++;
            if(running)scanReady=true; // advance to next bearing; no no-range abort
            else resetScan(); // manual recording remains enabled
            return;
        }
        String key=Math.round(frozen[0]/.08)+":"+Math.round(frozen[1]/.08)+":"+
            Math.floorMod((int)Math.round(frozen[2]/Math.toRadians(15)),24);
        Mapping.Beam[] scan=beams.toArray(new Mapping.Beam[0]);
        if(variant==7){
            SonarWallFusion.Wall wall=SonarWallFusion.fit(frozen,scan);
            wallSupport=wall==null?0:wall.quality;
            boolean changed=calibration.observe(frozen,scan,!running||calibrationSweep);
            if(changed){
                calibration.rebuildMap(map);pose=calibration.at(measured);
                if(running){home=calibration.poseAt(homeMotion);visits.set(0,home.clone());yawAccum=calibration.turnSince(homeMotion);lastYaw=pose[2];}
            }
            if(used.add(key))calibration.accepted(map,scan);
        }else if(used.add(key))map.accept(frozen,scan);
        scanReady=true;
    }
    /** Median/MAD-initialized Huber estimate. Every finite echo contributes;
     * an isolated far echo no longer invalidates an otherwise usable scan. */
    static Mapping.Beam robustBeam(double bearing,double[] echoes) {
        double[] x=Arrays.stream(echoes).filter(v->v>=.03&&v<=2).sorted().toArray();
        int n=x.length;
        if(n<2)return new Mapping.Beam(bearing,Double.NaN,0);
        double center=(x[(n-1)/2]+x[n/2])/2;
        double[] dev=new double[n];for(int i=0;i<n;i++)dev[i]=Math.abs(x[i]-center);
        Arrays.sort(dev);double scale=Math.max(.01,1.4826*(dev[(n-1)/2]+dev[n/2])/2);
        for(int k=0;k<3;k++) {
            double sum=0,weight=0;
            for(double v:x){double w=1/Math.max(1,Math.abs(v-center)/(1.5*scale));sum+=w*v;weight+=w;}
            center=sum/weight;
        }
        double effective=0;for(double v:x)effective+=1/Math.max(1,Math.abs(v-center)/(1.5*scale));
        double quality=Math.min(1,effective/3)/(1+Math.max(0,scale-.018)/.03);
        return new Mapping.Beam(bearing,center,quality);
    }
    void start(Frame f,long now,int previousId,int requestedPwm) {
        if(!open||running)throw new IllegalStateException("mapping session");
        pose=variant==7?calibration.predict(pose(f)):pose(f);homeMotion=calibration.index();home=pose.clone();goal=null;visits.clear();visits.add(home.clone());
        startFrames=map.views();started=now;id=Math.max(previousId,f.taskId);pwm=Math.max(1,Math.min(60,requestedPwm));
        running=true;returned=false;views=1;phase=Phase.SCAN;command="S";
        yawAccum=0;lastYaw=pose[2];imuPaused=false;imuStableSince=lastImuStamp=-1;
        headings=ordered(variant==7?
            new double[]{home[2],home[2]+Math.PI/3,home[2]+2*Math.PI/3,home[2]+Math.PI,home[2]-2*Math.PI/3,home[2]-Math.PI/3}:
            new double[]{home[2],home[2]+Math.PI/2,home[2]+Math.PI,home[2]-Math.PI/2});
        calibrationSweep=variant==7;calibrationSeek=calibrationSweep;
        if(calibrationSweep)headings=calibrationHeadings();
        headingIndex=0;resetScan();status="局部补图 · 初始扫描";
    }
    double[] calibrationHeadings(){
        double[] result=new double[9];for(int i=0;i<result.length;i++)result[i]=i*Math.PI/4;return result;
    }
    void cancel(String why){if(!running)return;running=false;phase=Phase.DONE;command="S";status=why+" · 地图保留";}
    void end(){cancel("结束任务");open=false;resetScan();}
    void beginReturn(){calibrationSweep=false;phase=Phase.RETURN;goal=home;resetScan();status="局部补图 · 返回起点";}
    void issue(char kind,int amount) {
        id=id%65535+1;command=kind+" "+id+" "+amount+" "+pwm+" 0";resetScan();
    }
    // For the winding-aware variants, use a heading representative near the
    // task's original yaw rather than accidentally accumulating full rotations.
    double representative(double target,double from){
        double a=wrap(target-home[2]);
        if(Math.abs(Math.abs(a)-Math.PI)<=Math.toRadians(8)){
            double other=a>0?a-2*Math.PI:a+2*Math.PI;
            if(Math.abs(other-from)<Math.abs(a-from))a=other;
        }
        return a;
    }
    double[] ordered(double[] targets){
        if(explorationVariant<3)return targets;
        double[] work=new double[targets.length],best=new double[targets.length];
        double[] score={Double.POSITIVE_INFINITY};
        orderSearch(targets,0,0,yawAccum,0,work,best,score);return best;
    }
    void orderSearch(double[] a,int n,int mask,double from,double cost,double[] work,double[] best,double[] score){
        if(n==a.length){cost+=.3*Math.abs(from);if(cost<score[0]){score[0]=cost;System.arraycopy(work,0,best,0,n);}return;}
        for(int i=0;i<a.length;i++)if((mask&(1<<i))==0){
            double to=representative(a[i],from);work[n]=a[i];
            orderSearch(a,n+1,mask|(1<<i),to,cost+Math.abs(to-from),work,best,score);
        }
    }
    boolean turn(double target,Planner plan) {
        double e=calibrationSweep?target-yawAccum:(explorationVariant>=2||explorationVariant>=1&&phase==Phase.RESTORE)?
            representative(target,yawAccum)-yawAccum:wrap(target-pose[2]);
        if(Math.abs(e)<=Math.toRadians(3))return false;
        if(!plan.safe(pose[0],pose[1])){cancel("转向空间不足");return true;}
        issue('A',(int)Math.round(Math.toDegrees(Math.max(-Math.PI/2,Math.min(Math.PI/2,e)))));return true;
    }
    // Preserve main's IMU pause/recovery policy: temporary lack of fresh
    // IMU feedback is not itself a terminal event. Replan on recovery.
    boolean imuReadyForMission(Frame f,long now){
        if(!imuPaused&&f.imuFresh()&&!f.imuFeedbackFault())return true;
        if(!imuPaused){
            imuPaused=true;imuStableSince=lastImuStamp=-1;command="S";resetScan();
        }else if(!Frame.continuesUptime(lastRecoveryBoardMs,f.boardMs,now-lastRecoveryAt)){
            cancel("车端时钟已改变，请确认位置");return false;
        }else if(now-lastRecoveryAt>500)imuStableSince=-1;
        lastRecoveryBoardMs=f.boardMs;lastRecoveryAt=now;
        if(!f.imuFresh()||!f.parked()||f.leftRpm10!=0||f.rightRpm10!=0){
            imuStableSince=lastImuStamp=-1;status="局部补图暂停 · 等待 IMU 恢复和车轮停稳";return false;
        }
        if(lastImuStamp<0||(int)(f.imuMs-lastImuStamp)<=0||imuStableSince<0)imuStableSince=now;
        lastImuStamp=f.imuMs;status="局部补图暂停 · 确认 IMU 持续更新";
        if(now-imuStableSince<1000)return false;
        imuPaused=false;resetScan();status="IMU 已恢复 · 重新规划";return true;
    }
    void tick(Frame f,long now) {
        if(!running)return;
        if(now-started>=BUDGET){cancel("任务预算耗尽，请人工接管");return;}
        // Existing board stop/fault feedback; state 3 (no echo) is explicitly not terminal.
        if(f.state==2||f.state==4||f.state==5||(f.state>=7&&!f.imuFeedbackFault())){cancel("车端已停车 · "+Frame.STATES[f.state]);return;}
        if(!imuReadyForMission(f,now))return;
        // MainActivity negotiates the existing K stop-only mode before motor commands.
        if(!f.sonarStopOnly)return;
        if(!"S".equals(command)){
            if(f.taskId==id&&f.state==6){command="S";resetScan();}
            return;
        }
        if(!f.parked())return;
        Planner plan=new Planner(map.snapshot(),home,explorationVariant,variant==7);
        if(dist(pose,home)>RADIUS+.03){cancel("超出任务范围，请人工接管");return;}
        if((phase==Phase.SCAN||phase==Phase.MOVE)&&now-started>=EXPLORE)beginReturn();
        if(phase==Phase.SCAN){
            if(headingIndex<headings.length){
                if(turn(headings[headingIndex],plan))return;
                if(scanReady){
                    if(calibrationSweep&&calibrationSeek&&wallSupport>.35){
                        // Seek a data-identifiable wall, then observe that SAME
                        // direction on both sides of a full physical sweep.
                        calibrationSeek=false;double anchor=yawAccum;
                        headings=new double[17];for(int k=0;k<headings.length;k++)headings[k]=anchor+(k<=8?k:16-k)*Math.PI/4;
                        headingIndex=1;
                    }else headingIndex++;
                    resetScan();
                }
                return;
            }
            if(calibrationSweep){
                calibrationSweep=false;
                // The physical robot has completed a sweep; ordinary path
                // planning resumes with its usual winding-aware heading policy.
            }
            double[] next=views>=MAX_VIEWS||now-started>EXPLORE-14000?null:plan.best(pose,visits);
            if(next==null){beginReturn();return;}
            goal=next;phase=Phase.MOVE;status="局部补图 · 前往新观测点";return;
        }
        if(phase==Phase.MOVE||phase==Phase.RETURN){
            if(dist(pose,goal)<=(variant>=6&&phase==Phase.RETURN?.015:.025)){
                if(phase==Phase.RETURN){phase=Phase.RESTORE;return;}
                visits.add(pose.clone());views++;phase=Phase.SCAN;headingIndex=0;
                headings=ordered(variant==7?new double[]{goal[2],goal[2]+Math.toRadians(35),goal[2]-Math.toRadians(35)}:new double[]{goal[2],goal[2]+Math.PI/4,goal[2]-Math.PI/4});
                resetScan();status="局部补图 · 观测点 "+views;return;
            }
            double[] next=plan.waypoint(pose,goal);
            if(next==null){
                if(phase==Phase.MOVE){beginReturn();return;}
                cancel("返程通道不可用，请人工接管");return;
            }
            double target=Math.atan2(next[1]-pose[1],next[0]-pose[0]);
            if(turn(target,plan))return;
            double len=Math.min(.10,dist(pose,next));
            if(len<.01){cancel("运动分辨率不足，请人工接管");return;}
            double nx=pose[0]+len*Math.cos(pose[2]),ny=pose[1]+len*Math.sin(pose[2]);
            if(!plan.segment(pose[0],pose[1],nx,ny)){
                if(phase==Phase.MOVE){beginReturn();return;}
                cancel("返程扫掠空间不足，请人工接管");return;
            }
            issue('D',(int)Math.round(len*1000));return;
        }
        if(phase==Phase.RESTORE){
            if(turn(home[2],plan))return;
            if(variant>=6&&dist(pose,home)>.025){beginReturn();return;}
            returned=dist(pose,home)<=.03&&Math.abs(wrap(pose[2]-home[2]))<=Math.toRadians(3);
            running=false;phase=Phase.DONE;command="S";
            status=returned?(map.views()==startFrames?"未获得新观测 · 估计已回位":"局部补图结束 · 估计已回位"):"局部补图结束 · 回位误差超标";
        }
    }
    String summary(){
        return status+String.format(Locale.ROOT,"\n转角系数 %.4f · 墙面配对 %d",calibration.gain,calibration.pairs)+"\n有效关键帧 "+map.views()+" · 自主观测位置 "+views+" · 无有效回波扫描 "+missingScans+
            (home==null?"":String.format(Locale.ROOT,"\n估计距任务起点 %.1f cm / %.1f°",dist(pose,home)*100,Math.abs(Math.toDegrees(wrap(pose[2]-home[2])))));
    }

    /** Small lattice shortest-path planner in the task disk. Unknown space may
     * not be used as a general path; the explicitly confirmed initial disk is
     * a planning prior only and never written into the probability map. */
    static final class Planner {
        static final int M=21, CENTER=10, COUNT=M*M;
        final Mapping.Result grid; final double[] home;final int variant; final boolean boundaryGain;
        final boolean[] allowed=new boolean[COUNT];
        Planner(Mapping.Result g,double[] home,int variant){this(g,home,variant,false);}
        Planner(Mapping.Result g,double[] home,int variant,boolean boundaryGain){
            grid=g;this.home=home;this.variant=variant;this.boundaryGain=boundaryGain;
            for(int i=0;i<COUNT;i++)allowed[i]=safe(x(i),y(i));
        }
        double x(int i){return home[0]+(i%M-CENTER)*STEP;}
        double y(int i){return home[1]+(i/M-CENTER)*STEP;}
        int cell(double x,double y){
            int a=(int)Math.floor((x-grid.origin[0])/Mapping.CELL),b=(int)Math.floor((y-grid.origin[1])/Mapping.CELL);
            return a<0||b<0||a>=Mapping.SIZE||b>=Mapping.SIZE?-1:b*Mapping.SIZE+a;
        }
        boolean safe(double x,double y){
            if(Math.hypot(x-home[0],y-home[1])>RADIUS+1e-9)return false;
            double r=BODY+Mapping.CELL*Math.sqrt(2)/2;
            int a=(int)Math.floor((x-grid.origin[0])/Mapping.CELL),b=(int)Math.floor((y-grid.origin[1])/Mapping.CELL);
            int k=(int)Math.ceil(r/Mapping.CELL)+1;
            for(int j=b-k;j<=b+k;j++)for(int i=a-k;i<=a+k;i++){
                double cx=grid.origin[0]+(i+.5)*Mapping.CELL,cy=grid.origin[1]+(j+.5)*Mapping.CELL;
                if(Math.hypot(cx-x,cy-y)>r)continue;
                if(i<0||j<0||i>=Mapping.SIZE||j>=Mapping.SIZE)return false;
                double p=grid.probability[j*Mapping.SIZE+i];
                if(p>=Mapping.OCC)return false;
                if(Math.hypot(cx-home[0],cy-home[1])+Mapping.CELL*Math.sqrt(2)/2<=SEED)continue;
                if(p>Mapping.FREE)return false;
            }
            return true;
        }
        boolean segment(double x,double y,double a,double b){
            int n=Math.max(1,(int)Math.ceil(Math.hypot(a-x,b-y)/.025));
            for(int i=0;i<=n;i++)if(!safe(x+(a-x)*i/n,y+(b-y)*i/n))return false;
            return true;
        }
        int connect(double[] p){
            int best=-1;double d=.08;
            for(int i=0;i<COUNT;i++)if(allowed[i]){
                double dd=Math.hypot(x(i)-p[0],y(i)-p[1]);
                if(dd<d&&segment(p[0],p[1],x(i),y(i))){d=dd;best=i;}
            }
            return best;
        }
        static final class Search {
            final double[] d=new double[COUNT];final int[] parent=new int[COUNT];
            Search(){Arrays.fill(d,Double.POSITIVE_INFINITY);Arrays.fill(parent,-1);}
        }
        Search search(int start){
            Search s=new Search();if(start<0)return s;
            boolean[] done=new boolean[COUNT];s.d[start]=0;
            for(int k=0;k<COUNT;k++){
                int u=-1;double best=Double.POSITIVE_INFINITY;
                for(int i=0;i<COUNT;i++)if(!done[i]&&s.d[i]<best){best=s.d[i];u=i;}
                if(u<0)break;done[u]=true;
                for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                    int a=u%M+dx,b=u/M+dy;if(dx==0&&dy==0||a<0||b<0||a>=M||b>=M)continue;
                    int v=b*M+a;double d=best+STEP*Math.hypot(dx,dy);
                    if(allowed[v]&&!done[v]&&d<s.d[v]&&segment(x(u),y(u),x(v),y(v))){s.d[v]=d;s.parent[v]=u;}
                }
            }
            return s;
        }
        double[] waypoint(double[] p,double[] target){
            if(segment(p[0],p[1],target[0],target[1]))return target;
            int a=connect(p),b=connect(target);if(a<0||b<0)return null;
            Search s=search(a);if(!Double.isFinite(s.d[b]))return null;
            for(int v=b;v>=0;v=s.parent[v]){
                if(Math.hypot(x(v)-p[0],y(v)-p[1])>.025&&segment(p[0],p[1],x(v),y(v)))
                    return new double[]{x(v),y(v),0};
            }
            return null;
        }
        double gain(double x,double y,double heading){
            BitSet seen=new BitSet(Mapping.SIZE*Mapping.SIZE);double gain=0;
            if(variant>=5){
                // Use the actual sensor origin for each body heading and the
                // three finite sonar sectors, rather than one fictitious mount.
                for(int shift:new int[]{-45,0,45}){
                    double body=heading+Math.toRadians(shift);
                    double cx=x+.06*Math.cos(body),cy=y+.06*Math.sin(body);
                    for(int bearing:new int[]{-35,0,35})for(int offset=-10;offset<=10;offset+=10){
                        double angle=body+Math.toRadians(bearing+offset);
                        for(double d=.10;d<=2;d+=Mapping.CELL){
                            int i=cell(cx+d*Math.cos(angle),cy+d*Math.sin(angle));if(i<0)break;
                            double p=grid.probability[i];if(p>=Mapping.OCC)break;
                            if(!seen.get(i)){seen.set(i);if(p>Mapping.FREE)gain+=(1-Math.abs(2*p-1))*Math.exp(-d/1.6)*(boundaryGain&&p>.52?4:1);}
                        }
                    }
                }
                return gain;
            }
            // All later headings (-45,0,+45) plus the three nominal servo bearings.
            for(int offset=-80;offset<=80;offset+=10){
                double angle=heading+Math.toRadians(offset),cx=x+.06*Math.cos(heading),cy=y+.06*Math.sin(heading);
                for(double d=.10;d<=2;d+=Mapping.CELL){
                    int i=cell(cx+d*Math.cos(angle),cy+d*Math.sin(angle));if(i<0)break;
                    double p=grid.probability[i];if(p>=Mapping.OCC)break;
                    if(!seen.get(i)){seen.set(i);if(p>Mapping.FREE)gain+=(1-Math.abs(2*p-1))*Math.exp(-d/1.6)*(boundaryGain&&p>.52?4:1);}
                }
            }
            return gain;
        }
        double[] best(double[] p,List<double[]> visited){
            int a=connect(p),b=connect(home);if(a<0||b<0)return null;
            Search out=search(a),back=search(b);
            double score=5;double[] result=null;
            for(int i=0;i<COUNT;i++){
                if(!allowed[i]||!Double.isFinite(out.d[i])||!Double.isFinite(back.d[i])||
                    (variant<4&&((i%M)%2!=0||(i/M)%2!=0)))continue;
                double[] q={x(i),y(i),0};double novelty=Double.POSITIVE_INFINITY;
                for(double[] v:visited)novelty=Math.min(novelty,dist(q,v));if(novelty<.085)continue;
                for(int h=0;h<8;h++){
                    double angle=h*Math.PI/4;
                    double value=gain(q[0],q[1],angle)-(variant>=4?20:35)*(out.d[i]+back.d[i])-
                        3*Math.abs(wrap(angle-p[2]))+(variant>=4?30*Math.min(.25,novelty):0);
                    if(value>score){score=value;result=new double[]{q[0],q[1],angle};}
                }
            }
            return result;
        }
    }
}



/** Local planar-wall observations from three finite sonar cones.
 * Only stopped range observations and raw odometry enter this estimator.
 * All valid scans remain eligible for mapping, including scans with weak wall
 * support. This class issues no commands and has no stop/cancel conditions.
 */
final class SonarWallFusion {
    static final int LEVEL=1;
    static final class Wall {
        double normal,offset,x,y,variance,quality;
        Wall(double n,double c,double x,double y,double v,double q){normal=n;offset=c;this.x=x;this.y=y;variance=v;quality=q;}
    }
    final ArrayList<Wall> walls=new ArrayList<>();
    double[] raw, estimate;
    double yawVariance=Math.pow(Math.toRadians(.5),2),positionVariance=.0001;
    int fits,updates;
    static double wrap(double x){return Mapping.wrap(x);}
    double[] at(double[] p){
        if(raw==null)return p.clone();
        double a=estimate[2]-raw[2],c=Math.cos(a),s=Math.sin(a),x=p[0]-raw[0],y=p[1]-raw[1];
        return new double[]{estimate[0]+c*x-s*y,estimate[1]+s*x+c*y,wrap(p[2]+a)};
    }
    double[] predict(double[] p){
        if(raw==null){raw=p.clone();estimate=p.clone();return estimate.clone();}
        double da=wrap(p[2]-raw[2]),ds=Math.hypot(p[0]-raw[0],p[1]-raw[1]);
        estimate=at(p);raw=p.clone();
        yawVariance+=Math.pow(Math.toRadians(1.0),2)*Math.abs(da)/(Math.PI/2)+.00003*ds;
        positionVariance+=.0004*ds+.00005*Math.abs(da);
        return estimate.clone();
    }
    static Wall fit(double[] p,Mapping.Beam[] beams){
        if(beams.length!=3)return null; // insufficient equations; scan still mapped
        double[] range=new double[3],bearing=new double[3];double quality=1;
        for(int i=0;i<3;i++){range[i]=beams[i].distance;bearing[i]=beams[i].bearing;quality*=beams[i].quality;}
        double best=Double.POSITIVE_INFINITY,normal=0,perpendicular=0;
        for(int k=-80;k<=80;k++){
            double a=Math.toRadians(k*.25),num=0,den=0;
            for(int j=0;j<3;j++){double sec=1/Math.cos(Math.max(0,Math.abs(wrap(a-bearing[j]))-Mapping.HALF));num+=sec*range[j];den+=sec*sec;}
            double d=num/den,cost=0;
            for(int j=0;j<3;j++){double sec=1/Math.cos(Math.max(0,Math.abs(wrap(a-bearing[j]))-Mapping.HALF));double e=d*sec-range[j];cost+=e*e;}
            if(cost<best){best=cost;normal=a;perpendicular=d;}
        }
        double rms=Math.sqrt(best/3),v=Math.pow(Math.toRadians(1.0),2)+Math.pow(rms/Math.max(.2,perpendicular),2);
        double q=quality/(1+Math.pow(rms/.018,4));
        // A clipped fit has weak orientation evidence, rather than changing
        // any robot task state or suppressing its range update.
        q*=1/(1+Math.pow(Math.abs(normal)/Math.toRadians(18),8));
        double a=wrap(p[2]+normal),sx=p[0]+.06*Math.cos(p[2]),sy=p[1]+.06*Math.sin(p[2]);
        return new Wall(a,perpendicular+Math.cos(a)*sx+Math.sin(a)*sy,sx,sy,v,q);
    }
    void correct(double[] stoppedRaw,Mapping.Beam[] beams){
        Wall current=fit(at(stoppedRaw),beams);if(current==null)return;fits++;
        Wall selected=null;double best=0;
        for(Wall old:walls){
            double d=Math.hypot(current.x-old.x,current.y-old.y),a=wrap(current.normal-old.normal);
            double r=(old.offset-Math.cos(old.normal)*current.x-Math.sin(old.normal)*current.y)
                -(current.offset-Math.cos(current.normal)*current.x-Math.sin(current.normal)*current.y);
            double score=old.quality*current.quality*Math.exp(-.5*(d*d/.36+a*a/.03046+r*r/.0225));
            if(score>best){best=score;selected=old;}
        }
        if(selected!=null){
            double residual=wrap(selected.normal-current.normal);
            double variance=current.variance+selected.variance+Math.pow(Math.toRadians(1.5),2);
            double robust=1/(1+residual*residual/Math.pow(Math.toRadians(12),2));
            double gain=best*robust*yawVariance/(yawVariance+variance);
            estimate[2]=wrap(estimate[2]+gain*residual);yawVariance*=1-gain;
            if(LEVEL>=2){
                current=fit(at(stoppedRaw),beams);
                double nx=Math.cos(selected.normal),ny=Math.sin(selected.normal);
                double measured=current.offset-Math.cos(current.normal)*current.x-Math.sin(current.normal)*current.y;
                double predicted=selected.offset-nx*current.x-ny*current.y;
                double r=predicted-measured;
                double g=best*positionVariance/(positionVariance+.0036)/(1+r*r/.0225);
                estimate[0]+=g*r*nx;estimate[1]+=g*r*ny;positionVariance*=1-.5*g;
            }
            if(gain>1e-3)updates++;
        }
        Wall saved=fit(at(stoppedRaw),beams);
        if(LEVEL>=3&&selected!=null&&best>.15){
            // Combine repeated wall parameters without inventing tangent-position
            // measurements; older references retain most of their weight.
            double w=.1*saved.quality;
            selected.normal=wrap(selected.normal+w*wrap(saved.normal-selected.normal));
            selected.offset+=w*(saved.offset-selected.offset);
            selected.quality=Math.max(selected.quality,saved.quality);
        }else{walls.add(saved);if(walls.size()>64)walls.remove(0);}
    }
}



/** Self-calibration of angular odometry from independently observed repeated
 * planar-wall normals after a full turn. No commanded angle is treated as truth.
 * A raw range signature and cone-wall fit provide the angular observation.
 * No map geometry, noise-profile flag, seed, or ground-truth pose enters here.
 */
final class SonarYawCalibration {
    static final int LEVEL=2;
    static final class Motion {
        double[] raw,pose;double unwrapped;
        Motion(double[] p,double u){raw=p.clone();unwrapped=u;}
    }
    static final class View {
        double u,normal,x,y,d,q;
        View(double u,SonarWallFusion.Wall w,double[] p){this.u=u;normal=w.normal;x=p[0];y=p[1];d=w.offset-Math.cos(w.normal)*w.x-Math.sin(w.normal)*w.y;q=w.quality;}
    }
    static final class Scan {
        int index;Mapping.Beam[] beams;
        Scan(int index,Mapping.Beam[] beams){this.index=index;this.beams=beams.clone();}
    }
    final ArrayList<Motion> motion=new ArrayList<>();
    final ArrayList<View> views=new ArrayList<>();
    final ArrayList<Scan> scans=new ArrayList<>();
    double gain=1,numerator,denominator;
    int updates,pairs;
    static double wrap(double a){return Mapping.wrap(a);}
    int index(){return motion.size()-1;}
    double[] poseAt(int i){return motion.get(i).pose.clone();}
    double turnSince(int i){return gain*(motion.get(index()).unwrapped-motion.get(i).unwrapped);}
    double[] predict(double[] p){
        if(motion.isEmpty()){
            Motion m=new Motion(p,p[2]);m.pose=p.clone();motion.add(m);return m.pose.clone();
        }
        Motion prev=motion.get(index());double da=wrap(p[2]-prev.raw[2]);
        if(Math.hypot(p[0]-prev.raw[0],p[1]-prev.raw[1])<1e-9&&Math.abs(da)<1e-9)return prev.pose.clone();
        Motion m=new Motion(p,prev.unwrapped+da);m.pose=step(prev,m);motion.add(m);return m.pose.clone();
    }
    double[] step(Motion before,Motion after){
        double da=after.unwrapped-before.unwrapped;
        double difference=before.pose[2]-before.raw[2]+.5*(gain-1)*da;
        double c=Math.cos(difference),s=Math.sin(difference),x=after.raw[0]-before.raw[0],y=after.raw[1]-before.raw[1];
        return new double[]{before.pose[0]+c*x-s*y,before.pose[1]+s*x+c*y,wrap(before.pose[2]+gain*da)};
    }
    void rebuildPose(){
        motion.get(0).pose=motion.get(0).raw.clone();
        for(int i=1;i<motion.size();i++)motion.get(i).pose=step(motion.get(i-1),motion.get(i));
    }
    double[] at(double[] raw){
        if(motion.isEmpty())return raw.clone();Motion m=motion.get(index());
        double a=m.pose[2]-m.raw[2],c=Math.cos(a),s=Math.sin(a),x=raw[0]-m.raw[0],y=raw[1]-m.raw[1];
        return new double[]{m.pose[0]+c*x-s*y,m.pose[1]+s*x+c*y,wrap(raw[2]+a)};
    }
    boolean observe(double[] stoppedRaw,Mapping.Beam[] beams,boolean learn){
        SonarWallFusion.Wall w=SonarWallFusion.fit(stoppedRaw,beams);
        if(w==null||motion.isEmpty())return false;
        View v=new View(motion.get(index()).unwrapped,w,stoppedRaw);
        View best=null;double weight=0;
        if(learn)for(View old:views){
            double du=v.u-old.u;
            // Identifiability requires independently seeing a direction after
            // a full sweep. Short-turn pairs do not determine a scale reliably.
            if(Math.abs(du)<Math.toRadians(270)||Math.abs(du)>Math.toRadians(450))continue;
            double xy=Math.hypot(v.x-old.x,v.y-old.y),dr=v.d-old.d,e=wrap(v.normal-old.normal);
            double q=v.q*old.q*Math.exp(-.5*(xy*xy/.0144+dr*dr/.0064+e*e/.06854));
            if(q>weight){weight=q;best=old;}
        }
        boolean changed=false;
        if(best!=null){
            double du=v.u-best.u,e=wrap(v.normal-best.normal);
            if(LEVEL>=3){double innovation=e-(1-gain)*du;weight/=1+innovation*innovation/Math.pow(Math.toRadians(4),2);}
            numerator+=weight*du*e;denominator+=weight*du*du;
            double rawBias=numerator/(denominator+(LEVEL==1?.5:.1));
            // Smooth physical scale prior; never halts or skips a mapping scan.
            double bias=.15*Math.tanh(rawBias/.15),next=1-bias;
            changed=Math.abs(next-gain)>1e-6;gain=next;if(changed){rebuildPose();updates++;}pairs++;
        }
        views.add(v);if(views.size()>256)views.remove(0);
        return changed;
    }
    void accepted(Mapping.Live map,Mapping.Beam[] beams){
        scans.add(new Scan(index(),beams));map.accept(poseAt(index()),beams);
    }
    void rebuildMap(Mapping.Live map){
        if(LEVEL<2)return;
        map.clearForReplay();
        for(Scan s:scans)map.accept(poseAt(s.index),s.beams);
    }
}
