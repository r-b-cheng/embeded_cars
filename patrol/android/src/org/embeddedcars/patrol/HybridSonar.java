package org.embeddedcars.patrol;

import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

/** Opt-in manual + bounded local active mapping. Java 8; no Android API.
 * Board coordinates in metres, headings in radians. K protocol preserves main's
 * stop-only (5 cm) protection. Missing echoes are missing observations, never
 * task cancellation, invented free space, or motor bypass. */
final class HybridSonar {
    static final double RADIUS=.50, SEED=.40, BODY=.225, STEP=.05;
    static final long BUDGET=120000, EXPLORE=90000, SCAN_MS=4000;
    static final int MAX_VIEWS=5, STRATEGY=8;
    final Mapping.Live map;
    private final java.util.function.Function<Frame,double[]> mapPose;
    private double[] frozenMapPose;
    private final double[] originPose;
    final double[] bearingOffsets = new double[3];
    WallCalibration wall;
    Runnable onWallSample;
    boolean calibrating() { return wall != null && !wall.complete(); }
    void requestReference(Frame f,double metres) {
        wall.request(sessionPose(mapPose.apply(f)),metres);
        resetScan();
        status="靠墙校准 · 停稳采样第 "+(wall.count+1)+" 点";
    }
    double[] sessionPose(double[] boardPose) {
        double dx = boardPose[0] - originPose[0], dy = boardPose[1] - originPose[1];
        double c = Math.cos(originPose[2]), s = Math.sin(originPose[2]);
        return new double[]{c*dx + s*dy, -s*dx + c*dy, wrap(boardPose[2] - originPose[2])};
    }
    double[] aligned(double[] boardPose) {
        double[] local = sessionPose(boardPose);
        return wall == null ? local : wall.aligned(local);
    }
    Mapping.Beam[] corrected(Mapping.Beam[] beams) {
        Mapping.Beam[] result=beams.clone();
        for (int i=0;i<result.length;i++) {
            Mapping.Beam b=result[i];
            double offset=bearingOffsets[b.bearing>0?1:b.bearing<0?2:0];
            if (offset!=0) result[i]=new Mapping.Beam(b.bearing+offset,b.distance,b.quality);
        }
        return result;
    }
    final int variant, explorationVariant;
    int startFrames;
    double yawAccum,lastYaw;
    boolean imuPaused;
    long imuStableSince=-1,lastImuStamp=-1,lastRecoveryBoardMs,lastRecoveryAt;
    final Set<String> used=new HashSet<>();
    private double[] scanStation;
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
    HybridSonar(Frame f,int variant) {this(f,variant,HybridSonar::pose);}
    HybridSonar(Frame f,int variant,java.util.function.Function<Frame,double[]> mapPose) {
        this.mapPose=mapPose;
        if(variant<0||variant>8)throw new IllegalArgumentException("strategy");this.variant=variant;this.explorationVariant=variant==6?1:variant==7?3:variant;
        originPose=mapPose.apply(f);
        pose=new double[3];
        map=new Mapping.Live(new double[]{-4,-4},variant==8);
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
        double[] rawPose=pose(f);
        pose=aligned(mapPose.apply(f));
        if (variant==8 && !calibrating()) {
            map.markBody(pose);
            // Allow fresh scans on a return visit, including a return to the same heading.
            if (scanStation==null || dist(scanStation,pose)>=.12) {
                used.clear();
                scanStation=pose.clone();
            }
        }
        if(calibrating() && !wall.waiting())return;
        if(running){yawAccum+=wrap(pose[2]-lastYaw);lastYaw=pose[2];}
        if(!f.parked()||!f.sonarEnabled||f.servoMode!=0) {resetScan();return;}
        if(frozen==null||dist(rawPose,frozen)>.012||Math.abs(wrap(rawPose[2]-frozen[2]))>Math.toRadians(2)){
            resetScan();frozen=rawPose;frozenMapPose=mapPose.apply(f);still=now;stillBoard=f.boardMs;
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
            Mapping.Beam b=variant>=7?robustBeam(Math.toRadians(f.bearing[i]),samples.get(i)):
                Mapping.Beam.fromEchoes(Math.toRadians(f.bearing[i]),samples.get(i));
            if(b.quality>0&&Double.isFinite(b.distance))beams.add(b);
        }
        if(beams.size()<3&&now-still<SCAN_MS)return;
        Mapping.Beam[] scan=beams.toArray(new Mapping.Beam[0]);
        if(calibrating()){
            if (now-still<SCAN_MS && samples.get(wall.side).length<3) return;
            status=wall.record(sessionPose(frozenMapPose),scan);
            if(wall.complete()){
                bearingOffsets[wall.side]=wall.offset;
                for(int i=0;i<wall.count;i++){
                    map.accept(wall.anchors[i],corrected(wall.scans[i]));
                    used.add(viewKey(wall.anchors[i]));
                }
                pose=aligned(mapPose.apply(f));
                scanStation=pose.clone();
            }
            if(onWallSample!=null)onWallSample.run();
            scanReady=true;
            return;
        }
        if(beams.isEmpty()){
            missingScans++;
            if(running)scanReady=true; // advance to next bearing; no no-range abort
            else resetScan(); // manual recording remains enabled
            return;
        }
        double[] mapped=aligned(frozenMapPose);
        if(used.add(viewKey(mapped)))map.accept(mapped,corrected(scan));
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
    private static String viewKey(double[] p){
        return Math.round(p[0]/.08)+":"+Math.round(p[1]/.08)+":"+
            Math.floorMod((int)Math.round(p[2]/Math.toRadians(15)),24);
    }
    boolean containsPosition(double x,double y) {
        double size=Mapping.SIZE*Mapping.CELL;
        double[] local=sessionPose(new double[]{x,y,0});
        return local[0]>=-4 && local[0]<size-4 && local[1]>=-4 && local[1]<size-4;
    }
    void refreshAlignment(Frame f,double[] target) {
        double[] shared=mapPose.apply(f);
        if(wall!=null && wall.complete())wall.reanchor(sessionPose(shared),target);
        pose=aligned(shared);
        resetScan();
        for(int i=0;i<stamps.length;i++)if(f.rays[i]!=null)stamps[i]=f.rays[i].stamp;
        status="已人工校正 · 停稳采样";
    }
    void start(Frame f,long now,int previousId,int requestedPwm) {
        if(!open||running||calibrating())throw new IllegalStateException("mapping session");
        pose=aligned(mapPose.apply(f));home=pose.clone();goal=null;visits.clear();visits.add(home.clone());
        startFrames=map.views();started=now;id=Math.max(previousId,f.taskId);pwm=Math.max(1,Math.min(60,requestedPwm));
        running=true;returned=false;views=1;phase=Phase.SCAN;command="S";
        yawAccum=0;lastYaw=pose[2];imuPaused=false;imuStableSince=lastImuStamp=-1;
        headings=variant==8 ? new Planner(map.snapshot(),home,variant).scanHeadings(home) :
                ordered(new double[]{home[2],home[2]+Math.PI/2,home[2]+Math.PI,home[2]-Math.PI/2});
        headingIndex=0;resetScan();status="局部补图 · 初始扫描";
    }
    void cancel(String why){if(!running)return;running=false;phase=Phase.DONE;command="S";status=why+" · 地图保留";}
    private String pausedHost;
    private long pausedBoard, pausedAt;
    void suspend(String host,Frame last,long received) {
        cancel("连接中断");
        resetScan();
        pausedHost=host;
        pausedBoard=last.boardMs;
        pausedAt=received;
        status="混合地图已保留 · 等待重新连接";
    }
    void reconnect(String host,Frame first,long now) {
        if (!open || pausedHost==null) return;
        boolean continuous=pausedHost.equals(host) && first.extended &&
            Frame.continuesUptime(pausedBoard,first.boardMs,now-pausedAt);
        pausedHost=null;
        if (continuous) status="人工建图 · 已恢复原会话";
        else {end();status="车端定位已改变 · 原图可查看或导出";}
    }
    void end(){cancel("结束任务");open=false;resetScan();}
    void beginReturn(){phase=Phase.RETURN;goal=home;resetScan();status="局部补图 · 返回起点";}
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
        double e=(explorationVariant>=2 && variant!=8 || explorationVariant>=1 && phase==Phase.RESTORE)?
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
        Planner plan=new Planner(map.snapshot(),home,variant==7?7:explorationVariant);
        if(dist(pose,home)>RADIUS+.03){cancel("超出任务范围，请人工接管");return;}
        if((phase==Phase.SCAN||phase==Phase.MOVE)&&now-started>=EXPLORE)beginReturn();
        if(phase==Phase.SCAN){
            if(headingIndex<headings.length){
                if(turn(headings[headingIndex],plan))return;
                if(scanReady){headingIndex++;resetScan();}
                return;
            }
            double[] next=(variant!=8 && views>=MAX_VIEWS)||now-started>EXPLORE-14000?null:plan.best(pose,visits);
            if(next==null){beginReturn();return;}
            goal=next;phase=Phase.MOVE;status="局部补图 · 前往新观测点";return;
        }
        if(phase==Phase.MOVE||phase==Phase.RETURN){
            if(dist(pose,goal)<=(variant>=6&&phase==Phase.RETURN?.015:.025)){
                if(phase==Phase.RETURN){phase=Phase.RESTORE;return;}
                visits.add(pose.clone());views++;phase=Phase.SCAN;headingIndex=0;
                double spread=variant==7?Math.PI/3:Math.PI/4;
                headings=variant==8?plan.scanHeadings(goal):ordered(new double[]{goal[2],goal[2]+spread,goal[2]-spread});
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
        return status+"\n有效关键帧 "+map.views()+" · 自主观测位置 "+views+" · 无有效回波扫描 "+missingScans+
            (home==null?"":String.format(Locale.ROOT,"\n估计距任务起点 %.1f cm / %.1f°",dist(pose,home)*100,Math.abs(Math.toDegrees(wrap(pose[2]-home[2])))));
    }

    /** Small lattice shortest-path planner in the task disk. Unknown space may
     * not be used as a general path; the explicitly confirmed initial disk is
     * a planning prior only and never written into the probability map. */
    static final class Planner {
        static final int M=21, CENTER=10, COUNT=M*M;
        final Mapping.Result grid; final double[] home;final int variant;
        final boolean[] allowed=new boolean[COUNT];
        Planner(Mapping.Result g,double[] home,int variant){
            grid=g;this.home=home;this.variant=variant;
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
            if (variant==8 && Math.hypot(x-home[0],y-home[1])>SEED) {
                int center=cell(x,y);
                if(center<0 || !grid.seen[center] || grid.probability[center]>Mapping.FREE)return false;
            }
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
                if (p>Mapping.FREE && (variant!=8 || (i==a && j==b))) return false;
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
        // Score only visible cells. An uncertain obstacle is worth revisiting,
        // but an echo endpoint occludes the cells behind it.
        private final BitSet scored = new BitSet(Mapping.SIZE*Mapping.SIZE);
        double frontierGain(double x,double y,double heading) {
            scored.clear();
            double value=0, ox=x+.06*Math.cos(heading), oy=y+.06*Math.sin(heading);
            for (int bearing=-35;bearing<=35;bearing+=35) {
                for (int offset=-10;offset<=10;offset+=10) {
                    double ray=heading+Math.toRadians(bearing+offset);
                    double dx=Mapping.CELL*Math.cos(ray), dy=Mapping.CELL*Math.sin(ray);
                    for (int step=2;step<=40;step++) {
                        int i=cell(ox+step*dx,oy+step*dy);
                        if (i<0) break;
                        double p=grid.probability[i];
                        if (!scored.get(i)) {
                            scored.set(i);
                            double weight=0;
                            if (!grid.seen[i]) weight=2;
                            else if (p>=Mapping.OCC && p<.88) weight=6;
                            else if (p>Mapping.FREE && p<Mapping.OCC) weight=1-Math.abs(2*p-1);
                            value+=weight/(1+step*Mapping.CELL);
                        }
                        if (p>=Mapping.OCC) break;
                    }
                }
            }
            return value;
        }

        double[] scanHeadings(double[] station) {
            double best=0,second=station[2];
            for (int k=1;k<12;k++) {
                double offset=wrap(k*Math.PI/6);
                if (Math.abs(offset)<Math.PI/3-1e-6) continue;
                double target=station[2]+offset;
                double score=frontierGain(station[0],station[1],target)-3*Math.abs(offset);
                if (score>best) {best=score;second=target;}
            }
            return best>0?new double[]{station[2],second}:new double[]{station[2]};
        }

        double gain(double x,double y,double heading){
            if (variant==8) return frontierGain(x,y,heading);
            BitSet seen=new BitSet(Mapping.SIZE*Mapping.SIZE);double gain=0;
            if(variant>=5 && variant!=7){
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
                            if(!seen.get(i)){seen.set(i);if(p>Mapping.FREE)gain+=(1-Math.abs(2*p-1))*Math.exp(-d/1.6);}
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
                    if(!seen.get(i)){seen.set(i);if(p>Mapping.FREE)gain+=(1-Math.abs(2*p-1))*Math.exp(-d/1.6)*(variant==7&&p>.52?4:1);}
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
                    ((variant<4 || variant==7)&&((i%M)%2!=0||(i/M)%2!=0)))continue;
                double[] q={x(i),y(i),0};double novelty=Double.POSITIVE_INFINITY;
                for(double[] v:visited)novelty=Math.min(novelty,dist(q,v));
                if(novelty<(variant==8?.14:.085))continue;
                for(int h=0;h<8;h++){
                    double angle=h*Math.PI/4;
                    double information=gain(q[0],q[1],angle);
                    if(variant==8 && information<=0)continue;
                    double value=information-(variant>=4&&variant!=7?20:35)*(out.d[i]+back.d[i])-
                        3*Math.abs(wrap(angle-p[2]))+(variant>=4&&variant!=7?30*Math.min(.25,novelty):0);
                    if(value>score){score=value;result=new double[]{q[0],q[1],angle};}
                }
            }
            return result;
        }
    }
}
