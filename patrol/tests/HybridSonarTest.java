package org.embeddedcars.patrol;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

/** Deterministic closed-loop kinematic experiment using the actual Java controller.
 * Real firmware and phone timing are evaluated separately, not implied by this model. */
public final class HybridSonarTest {
    static final int[] BEARINGS={0,35,-35};
    static final int[] ORDER={0,1,0,2};
    static final double[][] ROOM={{-1.2,-1.1,1.4,-1.1},{1.4,-1.1,1.4,1.2},{1.4,1.2,-1.2,1.2},{-1.2,1.2,-1.2,-1.1}};
    static final String[] NAMES={"room","corner","corridor","staggered","oblique"};
    static double[][] scene(int i){
        if(i==0)return ROOM;
        if(i==1)return new double[][]{{-.65,-.65,1.6,-.65},{-.65,-.65,-.65,1.6},{1.6,-.65,1.6,1.6},{1.6,1.6,-.65,1.6}};
        if(i==2)return new double[][]{{-1.8,-.55,1.8,-.55},{-1.8,.55,1.8,.55},{-1.8,-.55,-1.8,.55},{1.8,-.55,1.8,.55}};
        double[][] extra=i==3?new double[][]{{.75,-1.1,.75,.18},{1.05,.05,1.05,1.2}}:
            new double[][]{{.62,.38,1.15,.75},{1.15,.75,1.32,.52},{1.32,.52,.79,.15},{.79,.15,.62,.38}};
        double[][] result=Arrays.copyOf(ROOM,ROOM.length+extra.length);
        System.arraycopy(extra,0,result,ROOM.length,extra.length);return result;
    }
    static double wallDistance(double x,double y,double[][] walls){
        double best=Double.POSITIVE_INFINITY;
        for(double[] e:walls){double dx=e[2]-e[0],dy=e[3]-e[1];
            double u=Math.max(0,Math.min(1,((x-e[0])*dx+(y-e[1])*dy)/(dx*dx+dy*dy)));
            best=Math.min(best,Math.hypot(x-e[0]-u*dx,y-e[1]-u*dy));}
        return best;
    }
    static double range(double x,double y,double angle,double[][] walls){
        double best=Double.POSITIVE_INFINITY;
        for(int off=-15;off<=15;off++){
            double a=angle+Math.toRadians(off),ux=Math.cos(a),uy=Math.sin(a);
            for(double[] e:walls){double ax=e[0]-x,ay=e[1]-y,dx=e[2]-e[0],dy=e[3]-e[1];
                double den=ux*dy-uy*dx;if(Math.abs(den)<1e-9)continue;
                double t=(ax*dy-ay*dx)/den,v=(ax*uy-ay*ux)/den;
                if(t>0&&v>=0&&v<=1)best=Math.min(best,t);}
        }
        return best;
    }
    static final class Plant {
        final double[][] walls;final Random rng;final boolean stress,noEcho;
        final Frame.Ray[] rays=new Frame.Ray[3];
        final ArrayList<double[]> trace=new ArrayList<>();
        static final double START_X=-.25;
        double x=START_X,y=0,a=0,ox=START_X,oy=0,oa=0,maxRadius=0,left;
        int activeId=-1,contacts,scan;char kind='S';long now=100;boolean done=false;
        Plant(double[][] walls,int seed,boolean stress,boolean noEcho){
            this.walls=walls;this.rng=new Random(seed);this.stress=stress;this.noEcho=noEcho;
            for(int i=0;i<3;i++){rays[i]=new Frame.Ray();rays[i].mm=-1;}
        }
        Frame frame(String command){
            now+=100;String[] c=command.split(" ");char action=c[0].charAt(0);
            boolean moving=false;
            if(action=='A'||action=='D'){
                int id=Integer.parseInt(c[1]);if(id!=activeId){activeId=id;kind=action;done=false;
                    left=Integer.parseInt(c[2])*(action=='A'?Math.PI/180:.001);}
                if(!done){
                    double amount=Math.copySign(Math.min(Math.abs(left),kind=='A'?Math.toRadians(9):.015),left);
                    if(kind=='A'){
                        a=Mapping.wrap(a+amount*(stress?1.012:1.002));oa=Mapping.wrap(oa+amount);
                        double slip=(stress?.0007:.0001)*rng.nextGaussian();x+=slip*Math.cos(a);y+=slip*Math.sin(a);
                    }else{
                        double trueDistance=amount*(stress?.97:1.002);
                        x+=trueDistance*Math.cos(a);y+=trueDistance*Math.sin(a);
                        ox+=amount*Math.cos(oa);oy+=amount*Math.sin(oa);
                    }
                    left-=amount;done=Math.abs(left)<1e-8;moving=!done;
                    if(wallDistance(x,y,walls)<.17)contacts++;
                    maxRadius=Math.max(maxRadius,Math.hypot(x,y));
                    trace.add(new double[]{x,y,ox,oy});
                }
            }else if(action=='S'){kind='S';done=false;}
            if(now%200==0){
                int k=ORDER[scan++%4];Frame.Ray r=new Frame.Ray();
                r.stamp=now;r.x=(int)Math.round(ox*1000);r.y=(int)Math.round(oy*1000);
                r.angle=(int)Math.round(Math.toDegrees(oa))+BEARINGS[k];
                double d=range(x+.06*Math.cos(a),y+.06*Math.sin(a),a+Math.toRadians(BEARINGS[k]),walls);
                if(noEcho||rng.nextDouble()<(stress?.25:.05)||!Double.isFinite(d)||d>2)r.mm=-1;
                else r.mm=(int)Math.round(1000*(d+rng.nextGaussian()*(stress?.025:.008)));
                rays[k]=r;
            }
            Frame f=new Frame();f.x=(int)Math.round(ox*1000);f.y=(int)Math.round(oy*1000);
            f.angle=(int)Math.round(Math.toDegrees(oa));f.boardMs=now;f.imuMs=now;
            f.full=f.peripherals=f.extended=f.imuReady=f.sonarEnabled=f.sonarStopOnly=true;
            f.applied=Character.toString(action);f.state=action=='S'?0:done?6:1;
            f.pwmL=f.pwmR=moving?55:0;f.taskId=Math.max(0,activeId);
            for(int i=0;i<3;i++){f.rays[i]=rays[i];f.bearing[i]=BEARINGS[i];}
            return f;
        }
        void manualStop(double xx,HybridSonar h){
            x=ox=xx;y=oy=0;a=oa=0;
            h.resetScan();
            for(int i=0;i<48;i++)h.observe(frame("S"),now);
        }
    }
    static double[] metrics(Mapping.Result r,double[][] walls){
        int n=Mapping.SIZE,certain=0,truth=0,pred=0,matchedPred=0,matchedTruth=0,falseFree=0;
        boolean[] trueWall=new boolean[n*n],occ=new boolean[n*n];
        for(int j=0;j<n;j++)for(int i=0;i<n;i++){
            int k=j*n+i;double x=Plant.START_X+r.origin[0]+(i+.5)*Mapping.CELL,y=r.origin[1]+(j+.5)*Mapping.CELL;
            if(Math.hypot(x,y)>1.8)continue;
            trueWall[k]=wallDistance(x,y,walls)<=.045;occ[k]=r.probability[k]>=Mapping.OCC;
            if(trueWall[k]){truth++;if(r.probability[k]<=Mapping.FREE)falseFree++;}
            if(occ[k])pred++;
            if(occ[k]||r.probability[k]<=Mapping.FREE)certain++;
        }
        for(int j=0;j<n;j++)for(int i=0;i<n;i++){
            int k=j*n+i;if(!occ[k]&&!trueWall[k])continue;
            boolean p=false,t=false;
            for(int dy=-2;dy<=2;dy++)for(int dx=-2;dx<=2;dx++){
                if(dx*dx+dy*dy>4||i+dx<0||i+dx>=n||j+dy<0||j+dy>=n)continue;
                int q=(j+dy)*n+i+dx;if(trueWall[q])p=true;if(occ[q])t=true;
            }
            if(occ[k]&&p)matchedPred++;if(trueWall[k]&&t)matchedTruth++;
        }
        double precision=pred==0?0:matchedPred/(double)pred,recall=truth==0?0:matchedTruth/(double)truth;
        return new double[]{precision+recall==0?0:2*precision*recall/(precision+recall),certain,falseFree,precision,recall};
    }
    static void grid(Path dir,String name,Mapping.Result r)throws IOException{
        try(PrintWriter w=new PrintWriter(Files.newBufferedWriter(dir.resolve(name),StandardCharsets.UTF_8))){
            w.printf(Locale.ROOT,"%.6f,%.6f%n",Plant.START_X+r.origin[0],r.origin[1]);
            for(int j=0;j<Mapping.SIZE;j++){
                for(int i=0;i<Mapping.SIZE;i++){if(i>0)w.print(',');w.printf(Locale.ROOT,"%.5f",r.probability[j*Mapping.SIZE+i]);}
                w.println();
            }
        }
    }
    static void check(boolean ok,String msg){if(!ok)throw new AssertionError(msg);}
    static void trial(Path dir,PrintWriter csv,int scene,int seed,boolean stress,boolean noEcho)throws Exception{
        double[][] walls=scene(scene);Plant p=new Plant(walls,seed,stress,noEcho);
        Frame f=p.frame("S");HybridSonar h=new HybridSonar(f);
        p.manualStop(-.25,h);p.manualStop(0,h);f=p.frame("S");h.observe(f,p.now);
        Mapping.Result before=h.map.snapshot();long start=p.now;
        h.start(f,p.now,0,55);
        for(int tick=0;tick<1230&&h.running;tick++){
            f=p.frame(h.command);h.observe(f,p.now);h.tick(f,p.now);
        }
        f=p.frame("S");Mapping.Result after=h.map.snapshot();
        check(!h.running,"task failed to terminate");check(f.parked(),"not parked");
        check(!noEcho||after.track.length==0,"no echo painted map");
        check(!noEcho||h.missingScans>=4,"no echo caused premature termination");
        double[] m0=metrics(before,walls),m1=metrics(after,walls);
        Mapping.Result stationary=HybridAblation.stationary(new Plant(walls,seed,stress,noEcho),after.track.length-before.track.length);
        double[] ms=metrics(stationary,walls);
        double err=Math.hypot(p.x,p.y)*1000,yaw=Math.abs(Math.toDegrees(Mapping.wrap(p.a)));
        csv.printf(Locale.ROOT,"%s,%d,%s,%d,%.6f,%.6f,%d,%d,%d,%d,%.3f,%.3f,%.3f,%d,%d,%d,%b,%.1f,%.6f,%d,%d%n",
            NAMES[scene],seed,noEcho?"noecho":stress?"stress":"nominal",h.views,m0[0],m1[0],(int)m0[1],(int)m1[1],
            (int)m0[2],(int)m1[2],p.maxRadius*1000,err,yaw,p.contacts,before.track.length,after.track.length,h.returned,(p.now-start)/1000.,ms[0],(int)ms[1],stationary.track.length);
        if(seed==300&&!stress&&!noEcho){
            grid(dir,NAMES[scene]+"-manual.csv",before);grid(dir,NAMES[scene]+"-hybrid.csv",after);
            try(PrintWriter w=new PrintWriter(Files.newBufferedWriter(dir.resolve(NAMES[scene]+"-trace.csv")))){
                w.println("true_x,true_y,est_x,est_y");for(double[] t:p.trace)w.printf(Locale.ROOT,"%.6f,%.6f,%.6f,%.6f%n",t[0],t[1],t[2],t[3]);
            }
        }
    }
    static void wallReferenceRegression(){
        for(int side=1;side<=2;side++){
            int sign=side==1?1:-1;
            Frame f=new Frame();
            f.full=f.imuReady=f.sonarEnabled=true;
            f.applied="S";
            f.x=1700; f.y=-200; f.angle=90;
            HybridSonar h=new HybridSonar(f);
            h.wall=new WallCalibration(side);
            for(int j=0;j<3;j++){
                f.x=1700-30*j; f.y=-200+300*j; f.angle=90+3*j;
                double measured=.30+.02*j;
                h.requestReference(f,measured);
                for(int t=0;t<55;t++){
                    f.boardMs+=100; f.imuMs=f.boardMs;
                    for(int i=0;i<3;i++){
                        f.bearing[i]=BEARINGS[i];
                        Frame.Ray r=f.rays[i]=new Frame.Ray();
                        r.stamp=f.boardMs; r.x=f.x; r.y=f.y; r.angle=f.angle+f.bearing[i];
                        r.mm=i==side?(int)Math.round(1000*measured/Math.sin(Math.toRadians(39))):850;
                    }
                    h.observe(f,f.boardMs);
                }
                check(h.wall.count==j+1,"one reference per request");
            }
            check(h.wall.complete() && h.map.views()==3,"three calibrated stops replayed");
            check(Math.abs(Math.toDegrees(h.bearingOffsets[side])-sign*4)<.1,"side angle fit");
            check(Math.abs(h.map.snapshot().track[2][1]+sign*.04)<1e-6,"perpendicular tape anchor");
            check(Math.abs(h.pose[2])<1e-6 && Math.abs(h.pose[0]-.6)<1e-6,"aligned heading and along-wall position");
            h.start(f,f.boardMs,0,60);
            check(Math.hypot(h.home[0]-h.pose[0],h.home[1]-h.pose[1])<1e-6,"return and map share coordinates");
            check(Math.abs(h.home[1]+sign*.04)<1e-6,"return uses wall anchor");
            h.cancel("test");
            Mapping.Result old=h.map.snapshot();
            h.refreshAlignment(f,new double[]{.75,.12,Math.PI/2});
            check(h.map.views()==3 && h.map.snapshot().track[0][0]==old.track[0][0],"existing wall map retained");
            h.start(f,f.boardMs,0,60);
            check(Math.abs(h.home[2]-Math.PI/2)<1e-6 && Math.abs(h.home[1]-.12)<1e-6,
                "manual alignment is also the new mission frame");
        }
        WallCalibration w=new WallCalibration(1);
        double[] p={0,0,0}, q={.3,0,0};
        Mapping.Beam[] good={new Mapping.Beam(Math.toRadians(35),.5,1)};
        w.request(p,.3); w.record(p,good);
        boolean rejected=false;
        try{w.request(p,.3);}catch(IllegalArgumentException e){rejected=true;}
        check(rejected,"cannot repeat same reference point");
        w.request(q,.3);w.record(q,new Mapping.Beam[0]);
        check(w.count==1&&!w.waiting(),"missing side echo rejects reference");
        w.request(q,.3);w.record(q,new Mapping.Beam[]{new Mapping.Beam(Math.toRadians(35),.6,1)});
        check(w.count==1,"inconsistent side echo rejects reference");
        System.out.println("Wall calibration passed: left/right fit, map replay, navigation frame and invalid references");
    }
    static void feedbackRegression(){
        Plant p=new Plant(scene(0),900,false,false);
        Frame f=p.frame("S");HybridSonar h=new HybridSonar(f);h.start(f,p.now,0,55);
        for(int i=0;i<25;i++){f=p.frame("S");f.state=3;h.observe(f,p.now);h.tick(f,p.now);}
        check(h.running,"no range must not terminate");
        for(int i=0;i<20;i++){f=p.frame("S");f.imuReady=false;h.observe(f,p.now);h.tick(f,p.now);}
        check(h.running&&h.imuPaused,"IMU pause must preserve task");
        for(int i=0;i<12;i++){f=p.frame("S");h.observe(f,p.now);h.tick(f,p.now);}
        check(h.running&&!h.imuPaused,"IMU recovery must resume");
        h.cancel("test user stop");check(!h.running&&"S".equals(h.command),"user stop");
        System.out.println("Feedback regression: no-range continuation, IMU pause/resume, user stop PASS");
    }
    static void stableLiveMap() {
        Mapping.Live m=new Mapping.Live(new double[]{-4,-4},true);
        for(double x:new double[]{-.4,-.2,0})
            m.accept(new double[]{x,0,0},new Mapping.Beam(0,1-x,1));
        HybridSonar.Planner plan=new HybridSonar.Planner(m.snapshot(),new double[3],8);
        int wall=plan.cell(1.075,.025);
        double confirmed=m.snapshot().probability[wall];
        check(confirmed>=Mapping.OCC,"three wall views");
        for(int i=0;i<20;i++)
            m.accept(new double[]{.2,0,0},new Mapping.Beam(0,1.6,1));
        check(m.snapshot().probability[wall]==confirmed,"one conflicting viewpoint must not erase wall");
        for(double x:new double[]{.4,0,-.2,-.4,.2,.4})
            m.accept(new double[]{x,0,0},new Mapping.Beam(0,1.85-x,1));
        check(m.snapshot().probability[wall]<Mapping.FREE,"independent clear observations can reopen a wall");
        for(double x:new double[]{0,.2,.4,0,.2,.4,0,.2,.4})
            m.accept(new double[]{x,0,0},new Mapping.Beam(0,1-x,1));
        check(m.snapshot().probability[wall]>=Mapping.OCC,"wall occupied before physical traversal");
        m.markBody(new double[]{1.075,.025,0});
        check(m.snapshot().probability[wall]<.03,"occupied footprint is free");
        Mapping.Live blank=new Mapping.Live(new double[]{-4,-4},true);
        HybridSonar.Planner unknown=new HybridSonar.Planner(blank.snapshot(),new double[3],8);
        check(!unknown.safe(.45,0),"travel beyond seed requires an observed free centre");
        Mapping.Result scene=blank.snapshot();
        Arrays.fill(scene.seen,true); Arrays.fill(scene.probability,.1);
        int ahead=unknown.cell(.275,.025);
        scene.probability[ahead]=.72;
        HybridSonar.Planner inspect=new HybridSonar.Planner(scene,new double[3],8);
        check(inspect.frontierGain(0,0,0)>inspect.frontierGain(0,0,Math.PI),"inspect uncertain obstacle");
        check(!inspect.safe(.20,0),"obstacle clearance enforced");
        scene.seen[ahead]=false; scene.probability[ahead]=.5;
        check(inspect.frontierGain(0,0,0)>inspect.frontierGain(0,0,Math.PI),"prefer visible unknown cells");
    }
    public static void main(String[] args)throws Exception{
        // The UI supplies the live main-map pose; raw sonar timestamps/bearings
        // still use the MCU frame, including after a rotation/translation.
        Plant plant=new Plant(scene(0),351,false,false);
        Frame stopped=plant.frame("S");
        HybridSonar shared=new HybridSonar(stopped,HybridSonar.STRATEGY,
            f->new double[]{.5-f.y/1000.,.7+f.x/1000.,Math.toRadians(f.headingDegrees()+90)});
        for(int i=0;i<65;i++){stopped=plant.frame("S"); shared.observe(stopped,plant.now);}
        check(shared.map.views()==1,"stationary echoes accepted after changing frames");
        double[] projected=shared.map.snapshot().track[0];
        check(Math.abs(projected[0])<.01 && Math.abs(projected[2])<.01,
            "hybrid keyframe uses corrected main-map frame");
        int views=shared.map.views();
        stopped.extended=true;
        shared.start(stopped,20000,1,55);
        shared.suspend("car",stopped,20000);
        check(!shared.running && shared.open,"disconnect parks autonomous mapping and retains map");
        stopped.boardMs+=2000;
        shared.reconnect("car",stopped,22000);
        shared.start(stopped,22000,1,55);
        check(shared.running && shared.map.views()==views,"continue autonomous mapping on same manual map");
        shared.suspend("car",stopped,22000);
        shared.reconnect("other",stopped,22100);
        check(!shared.open && !shared.running && shared.map.views()==views,"changed board preserves read-only map");
        stableLiveMap();
        wallReferenceRegression();
        feedbackRegression();
        Path dir=Paths.get(args.length==0?"hybrid-results":args[0]);Files.createDirectories(dir);
        try(PrintWriter csv=new PrintWriter(Files.newBufferedWriter(dir.resolve("metrics.csv")))){
            csv.println("scene,seed,profile,views,manual_f1,hybrid_f1,manual_certain,hybrid_certain,manual_false_free,hybrid_false_free,max_radius_mm,return_mm,return_deg,contacts,manual_frames,hybrid_frames,estimated_returned,seconds,stationary_f1,stationary_certain,stationary_frames");
            for(int scene=0;scene<5;scene++)for(int seed=300;seed<305;seed++){
                trial(dir,csv,scene,seed,false,false);trial(dir,csv,scene,seed,true,false);
            }
            trial(dir,csv,0,300,false,true);
        }
        System.out.println("51 bounded Java missions terminated; metrics in "+dir.resolve("metrics.csv"));
    }
}
