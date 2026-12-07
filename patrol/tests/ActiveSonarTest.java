package org.embeddedcars.patrol;
import java.util.ArrayList;
import java.util.Random;

/** Deterministic host regression of the same Java code used on Android.
 * This is a kinematic/sector geometry harness, not an emulator of firmware or hardware.
 */
public final class ActiveSonarTest {
    static void check(boolean value,String message){if(!value)throw new AssertionError(message);}
    static void add(ActiveSonar.LocalMap m,double x,double y,double heading,double d){
        ArrayList<ActiveSonar.Reading> b=new ArrayList<>();
        b.add(new ActiveSonar.Reading(x,y,heading,d));m.integrate(b,x,y,heading);
    }
    static void carving(){
        ActiveSonar.LocalMap m=new ActiveSonar.LocalMap();
        add(m,0,0,0,600);
        int ghost=ActiveSonar.LocalMap.id(600,0),trueWall=ActiveSonar.LocalMap.id(600,150);
        check(m.possibleHit.get(ghost)&&m.possibleHit.get(trueWall),"initial arc includes both hypotheses");
        float prior=m.evidence[ghost];int before=m.independentViews;
        add(m,0,0,0,600);
        check(m.evidence[ghost]==prior&&m.independentViews==before,"duplicate view must not accumulate");
        add(m,0,-150,Math.toDegrees(Math.atan2(150,600)),1300);
        check(m.possibleHit.get(ghost),"one free observation cannot carve an arc");
        add(m,0,-300,Math.toDegrees(Math.atan2(300,600)),1300);
        check(!m.possibleHit.get(ghost)&&m.evidence[ghost]<0,"two independent free observations carve the ghost");
        check(m.possibleHit.get(trueWall),"actual off-axis candidate remains");
        check(m.evidence[ActiveSonar.LocalMap.id(1600,0)]==0,"behind echo remains unknown");
        add(m,100,100,180,-1);
        check(m.evidence[ActiveSonar.LocalMap.id(1600,0)]==0,"no echo cannot clear space");
    }
    static void boundaries(){
        ActiveSonar.LocalMap m=new ActiveSonar.LocalMap();
        check(m.safeDisk(0,0),"operator seed disk");
        check(m.safePath(0,0,100,0),"short path inside operator seed");
        check(!m.safePath(0,0,400,0),"unknown swept area must block");
        check(!m.safeDisk(500,0),"bounded planning");
        add(m,0,0,0,200);
        check(!m.safeDisk(0,0),"possible hit blocks turn even when evidence weak");
    }
    static Frame frame(){
        Frame f=new Frame();
        f.state=0;f.full=f.extended=f.peripherals=f.imuReady=f.sonarEnabled=true;
        f.applied="S";f.servoMode=0;f.scanEpoch=1;
        for(int i=0;i<3;i++){f.rays[i]=new Frame.Ray();f.rays[i].mm=-1;}
        f.bearing[0]=0;f.bearing[1]=35;f.bearing[2]=-35;return f;
    }
    static void faults(){
        Frame f=frame();
        check(ActiveSonar.ready(f),"ready");
        f.sonarStopOnly=true;check(!ActiveSonar.ready(f),"stop-only mode disallowed");f.sonarStopOnly=false;
        ActiveSonar m=new ActiveSonar(f,0,0);
        f.state=2;m.tick(f,100);check(!m.running&&"S".equals(m.command)&&!m.returned,"near obstacle aborts");
        f=frame();m=new ActiveSonar(f,0,0);f.x=501;m.tick(f,100);
        check(!m.running&&"S".equals(m.command),"out of bounds aborts");
        f=frame();m=new ActiveSonar(f,0,0);f.scanEpoch++;m.tick(f,100);
        check(!m.running,"peripheral change aborts");
        f=frame();m=new ActiveSonar(f,0,0);m.tick(f,ActiveSonar.DEADLINE);
        check(!m.running&&!m.returned,"deadline cannot claim return");
        f=frame();m=new ActiveSonar(f,0,0);m.abort("disconnect");
        check(!m.running&&"S".equals(m.command),"disconnect aborts");
    }
    // Segment sector intersection: endpoints, perpendicular projection, both boundary rays.
    static double sector(double x,double y,double angle,double width,double[][] walls){
        double best=Double.POSITIVE_INFINITY,a=Math.toRadians(angle),h=Math.toRadians(width/2);
        for(double[] w:walls){
            double ax=w[0]-x,ay=w[1]-y,bx=w[2]-x,by=w[3]-y,dx=bx-ax,dy=by-ay;
            double t=Math.max(0,Math.min(1,-(ax*dx+ay*dy)/(dx*dx+dy*dy)));
            double[][] ps={{ax,ay},{bx,by},{ax+t*dx,ay+t*dy}};
            for(double[] p:ps)if(Math.abs(Math.IEEEremainder(Math.atan2(p[1],p[0])-a,2*Math.PI))<=h+1e-9)
                best=Math.min(best,Math.hypot(p[0],p[1]));
            for(double edge:new double[]{a-h,a+h}){
                double ux=Math.cos(edge),uy=Math.sin(edge),den=ux*dy-uy*dx;
                if(Math.abs(den)<1e-10)continue;
                double ray=(ax*dy-ay*dx)/den,u=(ax*uy-ay*ux)/den;
                if(ray>=0&&u>=0&&u<=1)best=Math.min(best,ray);
            }
        }
        return best;
    }
    static double distance(double x,double y,double[] w){
        double dx=w[2]-w[0],dy=w[3]-w[1];
        double t=Math.max(0,Math.min(1,((x-w[0])*dx+(y-w[1])*dy)/(dx*dx+dy*dy)));
        return Math.hypot(x-w[0]-t*dx,y-w[1]-t*dy);
    }
    static final double[][] ROOM={{-1800,-1800,1800,-1800},{1800,-1800,1800,1800},
        {1800,1800,-1800,1800},{-1800,1800,-1800,-1800}};
    static double[][] walls(int scene){
        ArrayList<double[]> w=new ArrayList<>();
        for(double[] s:ROOM)w.add(s);
        if(scene==1){w.add(new double[]{600,140,600,1100});w.add(new double[]{1400,-1000,1400,140});}
        if(scene==2){w.add(new double[]{700,-1800,700,800});w.add(new double[]{-800,-500,100, -900});}
        if(scene==3){w.add(new double[]{650,-450,1000,600});w.add(new double[]{-900,800,600,800});}
        return w.toArray(new double[0][]);
    }
    static void centerRay(float[] evidence,ActiveSonar.Reading r){
        double a=Math.toRadians(r.a),ux=Math.cos(a),uy=Math.sin(a);
        int last=-1,hit=ActiveSonar.LocalMap.id(r.x+r.d*ux,r.y+r.d*uy);
        for(int d=50;d<r.d-60;d+=25){
            int id=ActiveSonar.LocalMap.id(r.x+d*ux,r.y+d*uy);
            if(id>=0&&id!=last&&id!=hit)evidence[id]=Math.max(-4,evidence[id]-.85f);
            last=id;
        }
        if(hit>=0)evidence[hit]=Math.min(4,evidence[hit]+1.8f);
    }
    // Surface F1, with 100 mm match tolerance; all wall samples within 2.5 m.
    static double surfaceF1(float[] ev,double[][] walls){
        ArrayList<double[]> predicted=new ArrayList<>(),truth=new ArrayList<>();
        for(int i=0;i<ev.length;i++)if(ev[i]>=ActiveSonar.OCC){
            double x=ActiveSonar.LocalMap.x(i),y=ActiveSonar.LocalMap.y(i);
            if(Math.hypot(x,y)<=2500)predicted.add(new double[]{x,y});
        }
        for(double[] w:walls){
            int n=Math.max(1,(int)Math.ceil(Math.hypot(w[2]-w[0],w[3]-w[1])/50));
            for(int i=0;i<=n;i++){
                double x=w[0]+(w[2]-w[0])*i/n,y=w[1]+(w[3]-w[1])*i/n;
                if(Math.hypot(x,y)<=2500)truth.add(new double[]{x,y});
            }
        }
        if(predicted.isEmpty()||truth.isEmpty())return 0;
        int tp=0,covered=0;
        for(double[] p:predicted){
            for(double[] w:walls)if(distance(p[0],p[1],w)<=100){tp++;break;}
        }
        for(double[] t:truth)for(double[] p:predicted)
            if(Math.hypot(t[0]-p[0],t[1]-p[1])<=100){covered++;break;}
        double precision=tp/(double)predicted.size(),recall=covered/(double)truth.size();
        return precision+recall==0?0:2*precision*recall/(precision+recall);
    }
    static double sumRay,sumUncarved,sumCarved;static int metricCases;
    static int mission(int scene,double width,int seed){
        Frame f=frame();f.angle=(seed%3)*60-60;f.x=0;f.y=0;
        ActiveSonar m=new ActiveSonar(f,0,0);Random rng=new Random(seed);
        double[][] w=walls(scene);
        float[] ray=new float[ActiveSonar.N*ActiveSonar.N];
        ActiveSonar.LocalMap uncarved=new ActiveSonar.LocalMap(false);
        String active="S";long due=0;int collisions=0;
        double maxRadius=0;
        for(long now=0;now<=ActiveSonar.DEADLINE+1000&&m.running;now+=100){
            String command=m.command;
            if(!command.equals(active)){
                active=command;
                if(command.equals("S")){f.state=0;f.applied="S";f.pwmL=f.pwmR=0;}
                else {
                    String[] t=command.split(" ");int amount=Integer.parseInt(t[2]);
                    check(t.length==5&&t[4].equals("0"),"no bypass in issued motion");
                    check(t[0].equals("A")||t[0].equals("D"),"only discrete protected motions");
                    check(amount>0||t[0].equals("A"),"no blind reverse");
                    f.taskId=Integer.parseInt(t[1]);f.state=1;f.applied=t[0];
                    due=now+250+Math.abs(amount)*(t[0].equals("A")?28:8);
                }
            }
            if(!command.equals("S")&&f.state==1&&now>=due){
                String[] t=command.split(" ");int amount=Integer.parseInt(t[2]);
                if(t[0].equals("A"))f.angle=(int)Math.round(ActiveSonar.wrap(f.angle+amount));
                else {
                    double a=Math.toRadians(f.angle);
                    double nx=f.x+amount*Math.cos(a),ny=f.y+amount*Math.sin(a);
                    for(int i=0;i<=10;i++)for(double[] s:w)
                        if(distance(f.x+(nx-f.x)*i/10,f.y+(ny-f.y)*i/10,s)<200)collisions++;
                    f.x=(int)Math.round(nx);f.y=(int)Math.round(ny);
                }
                f.state=6;f.pwmL=f.pwmR=0;
            }
            f.boardMs=now;
            if(now%300==0)for(int i=0;i<3;i++){
                Frame.Ray r=f.rays[i];r.x=f.x;r.y=f.y;r.angle=f.angle+f.bearing[i];r.stamp=now;
                double a=Math.toRadians(f.angle),sx=f.x+ActiveSonar.MOUNT_FORWARD*Math.cos(a),
                    sy=f.y+ActiveSonar.MOUNT_FORWARD*Math.sin(a);
                double range=sector(sx,sy,r.angle,width,w);
                r.mm=range>=20&&range<=4000&&rng.nextDouble()>.05?(int)Math.round(range+rng.nextGaussian()*10):-1;
            }
            int prior=m.map.independentViews;
            m.tick(f,now);
            if(m.map.independentViews>prior){
                ArrayList<ActiveSonar.Reading> batch=new ArrayList<>();
                for(ActiveSonar.Reading r:m.samples)if(r!=null){batch.add(r);centerRay(ray,r);}
                uncarved.integrate(batch,m.px,m.py,f.angle);
            }
            maxRadius=Math.max(maxRadius,Math.hypot(f.x,f.y));
        }
        check(collisions==0,"simulated swept collision");
        check(maxRadius<=ActiveSonar.LIMIT,"simulated radius exceeded");
        check(!m.running,"mission must terminate");
        check(m.returned,"nominal simulator should return: "+m.status);
        check(Math.hypot(f.x,f.y)<=30&&Math.abs(ActiveSonar.wrap(f.angle-m.originHeading))<=3,"pose tolerance");
        check(m.map.independentViews>=3,"valid views");
        System.out.printf(java.util.Locale.ROOT,"scene=%d beam=%.0f seed=%d views=%d scan=%d radius=%.1f return=%.1f update=%.2fms plan=%.2fms%n",
            scene,width,seed,m.views,m.map.independentViews,maxRadius,Math.hypot(f.x,f.y),m.maxUpdateNs/1e6,m.maxPlanNs/1e6);
        double a=surfaceF1(ray,w),b=surfaceF1(uncarved.evidence,w),c=surfaceF1(m.map.evidence,w);
        sumRay+=a;sumUncarved+=b;sumCarved+=c;metricCases++;
        System.out.printf(java.util.Locale.ROOT,"same-observation F1 ray=%.4f sector=%.4f carved=%.4f%n",a,b,c);
        return m.views;
    }
    public static void main(String[] args){
        carving();boundaries();faults();
        int translated=0;
        for(int scene=0;scene<4;scene++)for(double width:new double[]{15,30})for(int seed=1;seed<=3;seed++)
            if(mission(scene,width,seed)>1)translated++;
        check(translated>0,"active mapper never selected a different position");
        System.out.println("ActiveSonar tests passed; 24 kinematic missions; translated="+translated);
        System.out.printf(java.util.Locale.ROOT,"Mean matched-wall F1 (n=%d) ray=%.4f sector=%.4f carved=%.4f%n",metricCases,sumRay/metricCases,sumUncarved/metricCases,sumCarved/metricCases);
    }
}
