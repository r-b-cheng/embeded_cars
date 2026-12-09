package org.embeddedcars.patrol;

import java.io.*;
import java.nio.file.*;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

/** Whole-route paired benchmark. Only the simulated human operator reads truth.
 * Autonomous commands come from the unmodified production HybridSonar V6.
 * Continuous plant/odometry across handoffs; no teleport or anchor correction.
 * Original experiment.py supplies scene edges, route waypoints and checkpoints.
 */
public final class FixedRouteBench {
    static final double PI=Math.PI, PITCH=Mapping.PITCH, TRACK=Mapping.TRACK;
    static final int[] B={0,35,-35}, ORDER={0,1,0,2};
    static final int[] LEGACY={-35,-23,-12,0,12,23,35};
    static double wrap(double a){return Mapping.wrap(a);}
    static double d(double[] a,double[] b){return Math.hypot(a[0]-b[0],a[1]-b[1]);}
    static double cross(double ax,double ay,double bx,double by){return ax*by-ay*bx;}
    static Random random(int seed,int stage,int index){return new Random(0x5DEECE66DL+1000003L*seed+10007L*stage+257L*index);}
    static final class Scene {
        String name;double w,h;double[][] walls,targets;int[] checkpoints;
        Scene(Path p)throws IOException{
            try(Scanner in=new Scanner(p.toFile(),"UTF-8").useLocale(Locale.ROOT)){
                name=in.next();w=in.nextDouble();h=in.nextDouble();int n=in.nextInt(),m=in.nextInt();
                walls=new double[n][4];targets=new double[m][3];checkpoints=new int[m];
                for(double[] e:walls)for(int j=0;j<4;j++)e[j]=in.nextDouble();
                for(int i=0;i<m;i++){for(int j=0;j<3;j++)targets[i][j]=in.nextDouble();checkpoints[i]=in.nextInt();}
            }
        }
        double clearance(double x,double y){
            double best=Double.POSITIVE_INFINITY;
            for(double[] e:walls){double dx=e[2]-e[0],dy=e[3]-e[1];
                double u=Math.max(0,Math.min(1,((x-e[0])*dx+(y-e[1])*dy)/(dx*dx+dy*dy)));
                best=Math.min(best,Math.hypot(x-e[0]-u*dx,y-e[1]-u*dy));}
            return best;
        }
        double cone(double x,double y,double angle){
            double best=Double.POSITIVE_INFINITY;
            for(double[] e:walls){
                double ax=e[0]-x,ay=e[1]-y,bx=e[2]-x,by=e[3]-y,dx=bx-ax,dy=by-ay;
                double u=Math.max(0,Math.min(1,-(ax*dx+ay*dy)/(dx*dx+dy*dy)));
                double px=ax+u*dx,py=ay+u*dy;
                if(Math.abs(wrap(Math.atan2(ay,ax)-angle))<=PI/12+1e-10)best=Math.min(best,Math.hypot(ax,ay));
                if(Math.abs(wrap(Math.atan2(by,bx)-angle))<=PI/12+1e-10)best=Math.min(best,Math.hypot(bx,by));
                if(Math.abs(wrap(Math.atan2(py,px)-angle))<=PI/12+1e-10)best=Math.min(best,Math.hypot(px,py));
                for(int k:new int[]{-1,1}){
                    double c=Math.cos(angle+k*PI/12),s=Math.sin(angle+k*PI/12),den=cross(c,s,dx,dy);
                    if(Math.abs(den)<1e-10)continue;
                    double t=cross(ax,ay,dx,dy)/den,v=cross(ax,ay,c,s)/den;
                    if(t>=0&&v>=0&&v<=1)best=Math.min(best,t);
                }
            }
            return best;
        }
    }
    static final class Plant {
        final Scene scene;final boolean stress;final double[] slip=new double[2],scale=new double[2],wheel=new double[2];
        final long[] ticks=new long[2];double[] truth,est;
        final ArrayList<double[]> trace=new ArrayList<>(),stops=new ArrayList<>();
        final Frame.Ray[] rays=new Frame.Ray[3];
        Random motion,echo;long now=1000;int scan=0,contacts=0,activeId=-1;
        double progress,taskTarget,yawTotal,travel,manualLength,extraLength,rejoinLength;
        long manualTime,extraTime,rejoinTime;
        char kind='S';boolean done,hit;int phase=0,checkpoint=0;
        Plant(Scene scene,int seed,boolean stress){
            this.scene=scene;this.stress=stress;truth=scene.targets[0].clone();est=truth.clone();
            Random r=random(seed,0,0);
            for(int i=0;i<2;i++)slip[i]=(i==0?.009:.016)+r.nextGaussian()*.003+(stress?(i==0?.012:.018):0);
            for(int i=0;i<2;i++)scale[i]=1+r.nextGaussian()*.006+(stress?(i==0?.008:-.008):0);
            for(int i=0;i<3;i++){rays[i]=new Frame.Ray();rays[i].mm=-1;}
            motion=random(seed,1,0);echo=random(seed,2,0);record();
        }
        void randomize(int seed,int stage,int index){motion=random(seed,stage,index);echo=random(seed,stage+1,index);}
        void record(){trace.add(new double[]{now/1000.,truth[0],truth[1],truth[2],est[0],est[1],est[2],phase,checkpoint});}
        void countTime(long t){now+=t;if(phase==0)manualTime+=t;else if(phase==1)extraTime+=t;else rejoinTime+=t;}
        // Same analytical model terms as experiment.py, using Java RNG. Collision is
        // independent ground truth, not a fabricated range or an algorithm change.
        double[] advance(double s,double a){
            double delta=0,ang=0;
            int n=Math.max(1,(int)Math.ceil(Math.max(Math.abs(s)/.035,Math.abs(a)/.13)));
            for(int j=0;j<n&&!hit;j++){
                double sa=s/n,aa=a/n;
                if(Math.abs(sa)+Math.abs(aa)<1e-12)continue;
                double actualA=aa+motion.nextGaussian()*Math.toRadians(stress?.18:.09);
                double actualS=sa!=0?sa*(1+motion.nextGaussian()*.006):motion.nextGaussian()*(stress?.003:.0018);
                double[] q=Mapping.move(truth,actualS,actualA);
                if(aa!=0){
                    double lateral=motion.nextGaussian()*(stress?.0018:.0008);
                    q[0]-=lateral*Math.sin(truth[2]);q[1]+=lateral*Math.cos(truth[2]);
                }
                if(scene.clearance(q[0],q[1])<.15){hit=true;contacts++;break;}
                double length=d(q,truth);travel+=length;
                if(phase==0)manualLength+=length;else if(phase==1)extraLength+=length;else rejoinLength+=length;
                truth=q;
                double[] ws={actualS-actualA*TRACK/2,actualS+actualA*TRACK/2};
                double[] inc=new double[2];
                for(int i=0;i<2;i++){
                    wheel[i]+=ws[i]/(1-slip[i])*scale[i];long t=(long)Math.rint(wheel[i]/PITCH);
                    inc[i]=(t-ticks[i])*PITCH;ticks[i]=t;
                }
                double gyro=actualA+Math.toRadians(stress?.25:.10)*Math.signum(aa)*Math.abs(aa)/.13+
                    motion.nextGaussian()*Math.toRadians(stress?.09:.045);
                double ds=(inc[0]+inc[1])/2;est=Mapping.move(est,ds,gyro);
                yawTotal+=gyro;delta+=ds;ang+=gyro;
                record();
            }
            return new double[]{delta,ang};
        }
        void operatorMove(double s,double a){
            countTime((long)Math.ceil(1000*Math.max(Math.abs(s)/.15,Math.abs(a)/(PI/2))));
            advance(s,a);
        }
        // Follow prescribed geometric stops. Only this simulated human controller
        // has the nominal pose and physical truth. No writes to the estimator.
        boolean operatorTo(double[] target){
            for(int k=0;k<5&&!hit;k++){
                double length=d(truth,target);
                if(length>.018){
                    double heading=Math.atan2(target[1]-truth[1],target[0]-truth[0]);
                    double a=wrap(heading-truth[2]);
                    if(Math.abs(a)>Math.toRadians(.65))operatorMove(0,a);
                    if(hit)break;
                    operatorMove(Math.min(length,.22),0);
                }
                if(hit)break;
                double a=wrap(target[2]-truth[2]);
                if(Math.abs(a)>Math.toRadians(.65))operatorMove(0,a);
                if(d(truth,target)<=.025&&Math.abs(wrap(truth[2]-target[2]))<=Math.toRadians(1.5))return true;
            }
            return !hit&&d(truth,target)<=.035&&Math.abs(wrap(truth[2]-target[2]))<=Math.toRadians(3);
        }
        double raw(double bearing){
            double distance=scene.cone(truth[0]+.06*Math.cos(truth[2]),truth[1]+.06*Math.sin(truth[2]),truth[2]+bearing);
            if(distance>2||echo.nextDouble()<(stress?.12:.05))return Double.NaN;
            double v=distance+echo.nextGaussian()*(stress?.018:.010);
            if(stress&&echo.nextDouble()<.05)v+=.15+.35*echo.nextDouble();
            return v>=.03&&v<=2?v:Double.NaN;
        }
        Frame frame(String command){
            countTime(100);String[] c=command.split(" ");char action=c[0].charAt(0);boolean moving=false;
            if(action=='A'||action=='D'){
                int id=Integer.parseInt(c[1]);
                if(id!=activeId){activeId=id;kind=action;done=false;progress=0;taskTarget=Integer.parseInt(c[2])*(action=='A'?PI/180:.001);}
                if(!done&&!hit){
                    double left=taskTarget-progress;
                    double amount=Math.copySign(Math.min(Math.abs(left),kind=='A'?Math.toRadians(9):.015),left);
                    double[] delta=advance(kind=='D'?amount:0,kind=='A'?amount:0);
                    progress+=kind=='D'?delta[0]:delta[1];
                    double tol=kind=='A'?Math.toRadians(.65):.003;
                    done=taskTarget>=0?progress>=taskTarget-tol:progress<=taskTarget+tol;moving=!done;
                }
            }else if(action=='S'){kind='S';done=false;}
            if(now/100%2==0){
                int k=ORDER[scan++%4];Frame.Ray r=new Frame.Ray();
                r.stamp=now;r.x=(int)Math.round(est[0]*1000);r.y=(int)Math.round(est[1]*1000);
                r.angle=(int)Math.round(Math.toDegrees(est[2]))+B[k];
                double z=raw(Math.toRadians(B[k]));r.mm=Double.isFinite(z)?(int)Math.round(z*1000):-1;rays[k]=r;
            }
            Frame f=new Frame();f.x=(int)Math.round(est[0]*1000);f.y=(int)Math.round(est[1]*1000);
            f.angle=(int)Math.round(Math.toDegrees(est[2]));f.boardMs=now;f.imuMs=now;
            f.full=f.peripherals=f.extended=f.imuReady=f.sonarEnabled=f.sonarStopOnly=true;
            f.applied=Character.toString(action);f.state=hit?2:action=='S'?0:done?6:1;
            f.pwmL=f.pwmR=moving?55:0;f.taskId=Math.max(0,activeId);
            for(int i=0;i<3;i++){f.rays[i]=rays[i];f.bearing[i]=B[i];}
            return f;
        }
        void scanLive(HybridSonar h){
            h.resetScan();for(int i=0;i<48&&!hit;i++)h.observe(frame("S"),now);
        }
        void scanLegacy(HybridSonar h){
            Mapping.Beam[] beams=new Mapping.Beam[7];
            for(int i=0;i<7;i++){
                double b=Math.toRadians(LEGACY[i]);double[] r={raw(b),raw(b),raw(b)};
                beams[i]=Mapping.Beam.fromEchoes(b,r);
            }
            h.map.accept(est.clone(),beams);
            // Prevent repeated autonomous integration at a manual keyframe.
            h.used.add(Math.round(est[0]/.08)+":"+Math.round(est[1]/.08)+":"+
                Math.floorMod((int)Math.round(est[2]/Math.toRadians(15)),24));
            countTime(4800);h.resetScan();
        }
        void stopRecord(int i,double[] target){
            stops.add(new double[]{i,target[0],target[1],target[2],truth[0],truth[1],truth[2],est[0],est[1],est[2]});
        }
    }
    static final class Trial {
        final int[] extraAt=new int[4];
        int manualStops,started,estimatedReturns,trueReturns,eligible,assists,extraFrames;
        boolean complete=true;
        double maxRouteError=0,maxRadius=0;
    }
    static void writeMap(Path file,Mapping.Result r)throws IOException{
        try(DataOutputStream out=new DataOutputStream(new BufferedOutputStream(Files.newOutputStream(file)))){
            out.writeDouble(r.origin[0]);out.writeDouble(r.origin[1]);
            for(int i=0;i<r.probability.length;i++){out.writeFloat((float)r.probability[i]);out.writeBoolean(r.seen[i]);}
        }
    }
    static void writeTrace(Path path,List<double[]> rows,String header)throws IOException{
        try(PrintWriter w=new PrintWriter(Files.newBufferedWriter(path))){
            w.println(header);
            for(double[] row:rows){for(int j=0;j<row.length;j++){if(j>0)w.print(',');w.printf(Locale.ROOT,"%.7f",row[j]);}w.println();}
        }
    }
    static void local(Plant p,HybridSonar h,Trial t,int seed,int point,int op,String group,int match,PrintWriter tasks){
        double clearance=p.scene.clearance(p.truth[0],p.truth[1]);
        double[] home=p.truth.clone(),estimated=p.est.clone();double oldLength=p.extraLength,oldTime=p.extraTime;
        int initial=h.map.views();int startTrace=p.trace.size();String status="SKIP_CLEARANCE";
        boolean estReturn=false;boolean started=false;
        // Simulated human checks exactly the existing App's 40 cm clearance prerequisite.
        if(clearance>=HybridSonar.SEED&&(group.equals("active")||match>0)){
            t.eligible++;t.started++;started=true;p.phase=1;p.checkpoint=point;
            p.randomize(seed,100+point*4,0);
            if(group.equals("active")){
                Frame f=p.frame("S");h.observe(f,p.now);h.start(f,p.now,Math.max(0,p.activeId),55);
                for(int i=0;i<1230&&h.running;i++){f=p.frame(h.command);h.observe(f,p.now);h.tick(f,p.now);}
                if(h.running){h.cancel("bench deadline");status="BENCH_DEADLINE";}else status=h.status;
                p.frame("S");estReturn=h.returned;
            }else{
                // Matched extra accepted keyframes, at most 24 azimuths, no
                // commanded translation; restore the unwrapped initial yaw.
                double zero=p.yawTotal;
                for(int k=1;k<=23&&!p.hit&&h.map.views()-initial<match;k++){
                    double target=zero+Math.toRadians(k*15);
                    p.operatorMove(0,target-p.yawTotal);p.scanLive(h);
                }
                if(!p.hit)p.operatorMove(0,zero-p.yawTotal);
                status=h.map.views()-initial==match?"MATCHED":"SCAN_COUNT_SHORTFALL";
                estReturn=d(p.est,estimated)<=.03&&Math.abs(wrap(p.est[2]-estimated[2]))<=Math.toRadians(3);
            }
        }else if(clearance>=HybridSonar.SEED)status="NO_MATCH_BUDGET";
        double returnMm=d(p.truth,home)*1000,returnDeg=Math.abs(Math.toDegrees(wrap(p.truth[2]-home[2])));
        double maxRadius=0;for(int i=startTrace;i<p.trace.size();i++){double[] r=p.trace.get(i);maxRadius=Math.max(maxRadius,Math.hypot(r[1]-home[0],r[2]-home[1]));}
        int extra=h.map.views()-initial;t.extraAt[point]=extra;t.extraFrames+=extra;
        boolean trueReturn=started&&!p.hit&&returnMm<=30&&returnDeg<=3;
        if(started&&estReturn)t.estimatedReturns++;if(trueReturn)t.trueReturns++;
        t.maxRadius=Math.max(t.maxRadius,maxRadius);
        if(started&&!trueReturn)t.assists++;
        // Physical rejoin by the human at the same marked waypoint if needed;
        // odometry is preserved. No additional observations during rejoin.
        p.phase=2;double preRejoin=p.rejoinLength;long preRejoinTime=p.rejoinTime;
        boolean rejoined=!p.hit&&p.operatorTo(p.scene.targets[op]);
        if(!rejoined)t.complete=false;
        p.phase=0;p.checkpoint=0;
        tasks.printf(Locale.ROOT,"%s,%d,%s,%s,%s,%d,%d,%.6f,%b,%d,%d,%b,%b,%.4f,%.4f,%.4f,%.5f,%.3f,%.5f,%.3f,%b,%s%n",
            p.scene.name,seed,p.stress?"stress":"nominal",protocol,group,point,op,clearance,started,match,extra,estReturn,trueReturn,
            returnMm,returnDeg,maxRadius,p.extraLength-oldLength,(p.extraTime-oldTime)/1000.,p.rejoinLength-preRejoin,
            (p.rejoinTime-preRejoinTime)/1000.,rejoined,status.replace(',',';').replace('\n',' '));
    }
    static String protocol;
    static Trial run(Scene scene,int seed,boolean stress,String group,int[] match,Path out,PrintWriter results,PrintWriter tasks)throws Exception{
        Plant p=new Plant(scene,seed,stress);HybridSonar h=new HybridSonar(p.frame("S"));Trial t=new Trial();
        for(int i=0;i<scene.targets.length;i++){
            p.phase=0;p.randomize(seed,10,i);
            if(!p.operatorTo(scene.targets[i])){t.complete=false;break;}
            p.stopRecord(i,scene.targets[i]);t.manualStops++;
            t.maxRouteError=Math.max(t.maxRouteError,d(p.truth,scene.targets[i]));
            p.echo=random(seed,20,i);
            if(protocol.equals("legacy7"))p.scanLegacy(h);else p.scanLive(h);
            int point=scene.checkpoints[i];
            if(point>0&&!group.equals("manual")){
                local(p,h,t,seed,point,i,group,match==null?-1:match[point],tasks);
                if(p.hit||!t.complete){t.complete=false;break;}
            }
            if(p.hit){t.complete=false;break;}
        }
        t.complete=t.complete&&t.manualStops==scene.targets.length&&!p.hit;
        String tag=scene.name+"-"+seed+"-"+(stress?"stress":"nominal")+"-"+protocol+"-"+group;
        Mapping.Result r=h.map.snapshot();
        writeMap(out.resolve(tag+".bin"),r);
        writeTrace(out.resolve(tag+"-stops.csv"),p.stops,"index,target_x,target_y,target_yaw,true_x,true_y,true_yaw,est_x,est_y,est_yaw");
        if(seed==100)writeTrace(out.resolve(tag+"-trace.csv"),p.trace,"t,true_x,true_y,true_yaw,est_x,est_y,est_yaw,phase,checkpoint");
        results.printf(Locale.ROOT,"%s,%d,%s,%s,%s,%b,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f%n",
            scene.name,seed,stress?"stress":"nominal",protocol,group,t.complete,t.manualStops,scene.targets.length,p.contacts,
            h.map.views(),t.extraFrames,t.started,t.estimatedReturns,t.trueReturns,t.assists,
            t.maxRouteError,t.maxRadius,p.manualLength,p.extraLength,p.rejoinLength,p.manualTime/1000.,(p.extraTime+p.rejoinTime)/1000.);
        return t;
    }
    public static void main(String[] args)throws Exception{
        Scene scene=new Scene(Paths.get(args[0]));Path out=Paths.get(args[1]);Files.createDirectories(out);
        int first=Integer.parseInt(args[2]),count=Integer.parseInt(args[3]);protocol=args[4];
        if(!protocol.equals("live3")&&!protocol.equals("legacy7"))throw new IllegalArgumentException("protocol");
        try(PrintWriter results=new PrintWriter(Files.newBufferedWriter(out.resolve("runs.csv")));
            PrintWriter tasks=new PrintWriter(Files.newBufferedWriter(out.resolve("tasks.csv")))){
            results.println("scene,seed,profile,protocol,group,completed,manual_stops,planned_stops,contacts,frames,extra_frames,tasks_started,estimated_returns,true_returns,assists,max_route_error_m,max_radius_m,manual_length_m,extra_length_m,rejoin_length_m,manual_seconds,extra_seconds");
            tasks.println("scene,seed,profile,protocol,group,checkpoint,op,clearance_m,started,matched_target,extra_frames,estimated_return,true_return,return_mm,return_deg,max_radius_m,extra_length_m,extra_seconds,rejoin_length_m,rejoin_seconds,rejoined,status");
            for(boolean stress:new boolean[]{false,true})for(int seed=first;seed<first+count;seed++){
                run(scene,seed,stress,"manual",null,out,results,tasks);
                Trial active=run(scene,seed,stress,"active",null,out,results,tasks);
                run(scene,seed,stress,"stationary",active.extraAt,out,results,tasks);
                results.flush();tasks.flush();
                System.out.println(scene.name+" "+protocol+" "+seed+" "+(stress?"stress":"nominal")+" complete");
            }
        }
    }
}
