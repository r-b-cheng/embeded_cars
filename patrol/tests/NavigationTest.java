package org.embeddedcars.patrol;

import java.io.*;
import java.util.*;

public final class NavigationTest {
    static Frame frame(int x, int y, int heading, long t, int front, int left, int right) {
        Frame f = new Frame();
        f.x = x;
        f.y = y;
        f.angle = heading;
        int[] mm = {front, left, right}, angle = {0, 35, -35};
        for (int i = 0; i < 3; i++) {
            Frame.Ray r = new Frame.Ray();
            r.mm = mm[i];
            r.stamp = t;
            r.x = x;
            r.y = y;
            r.angle = heading + angle[i];
            f.rays[i] = r;
        }
        return f;
    }
    static void mapping() {
        Grid g = new Grid();
        Frame f = frame(0, 0, 0, 1, 1000, -1, -1);
        g.accept(f);
        assert g.evidence[Grid.cell(1000, 0)] == 3;
        assert g.evidence[Grid.cell(600, 0)] < 0;
        g.accept(f);
        assert g.evidence[Grid.cell(1000, 0)] == 3;
        g.accept(frame(0, 0, 0, 2, -1, -1, -1));
        assert g.evidence[Grid.cell(0, 800)] == 0;
        Frame staggered = frame(0, 0, 0, 2, 800, -1, -1);
        staggered.rays[0].stamp = 3;
        int before = g.evidence[Grid.cell(800, 0)];
        g.accept(staggered);
        assert g.evidence[Grid.cell(800, 0)] == before : "one endpoint cannot flip a white cell";
        g.accept(staggered);
        assert g.evidence[Grid.cell(800, 0)] == before : "one endpoint cannot flip a white cell";
        g = new Grid();
        g.accept(frame(0, 0, 0, 2, -1, -1, -1));
        // A black raster alone is insufficient to establish a sub-cell landmark.
        for(int i=-4;i<=4;i++)g.evidence[Grid.cell(1000,i*200)]=8;
        g.accept(frame(200,0,0,3,850,-1,-1));
        assert g.x==200;

        Grid wall=new Grid();
        wall.accept(frame(0,0,0,1,-1,-1,-1));
        for(int i=-3;i<=3;i++)wall.accept(frame(0,120*i,0,10+i,1000,-1,-1));
        wall.accept(frame(200,0,0,20,850,-1,-1));
        assert wall.x<200 && wall.x>=180 && Math.abs(wall.y)<1;
        assert wall.fix.equals("超声墙面校正");

        Grid crossing=new Grid();
        crossing.accept(frame(0,0,0,1,-1,-1,-1));
        for(int i=-3;i<=3;i++)crossing.accept(frame(0,120*i,0,10+i,1000,-1,-1));
        int predicted=Grid.cell(400,0);
        crossing.evidence[predicted]=8;
        crossing.accept(frame(355,0,0,20,700,-1,-1));
        assert Grid.cell(crossing.x,crossing.y)==Grid.cell(300,0);
        assert crossing.visited[Grid.cell(300,0)] && !crossing.visited[predicted];
        assert crossing.evidence[predicted]>=2;

        // A second independent landmark can constrain the orthogonal direction.
        Grid corner=new Grid();
        corner.accept(frame(0,0,0,1,-1,-1,-1));
        for(int i=-3;i<=4;i++)corner.accept(frame(0,120*i,0,10+i,1000,-1,-1));
        for(int i=7;i<=15;i++)corner.accept(frame(120*i,0,90,30+i,1000,-1,-1));
        corner.accept(frame(200,200,0,60,850,1482,-1));
        assert corner.fix.equals("超声双向校正") && corner.x<200 && corner.y<200;

        // A through-wall echo at the same pose cannot clear the wall or paint its endpoint.
        Grid blocked=new Grid();
        blocked.accept(frame(0,0,0,1,-1,-1,-1));
        for(int i=-3;i<=3;i++)blocked.accept(frame(0,120*i,0,10+i,600,-1,-1));
        int obstacle=Grid.cell(600,0), far=Grid.cell(1400,0);
        int wallEvidence=blocked.evidence[obstacle];
        for(int i=0;i<16;i++)blocked.accept(frame(0,0,0,20+i,1400,-1,-1));
        assert blocked.evidence[obstacle]==wallEvidence && blocked.evidence[far]==0;
        assert blocked.evidence[Grid.cell(800,0)]==0;
        // Corroborated through-rays reopen only the crossing location.
        blocked.accept(frame(90,0,0,40,1310,-1,-1));
        blocked.accept(frame(180,0,0,41,1220,-1,-1));
        assert blocked.evidence[far]>0 && blocked.evidence[Grid.cell(800,0)]<0;

        // A gap between two finite wall sections remains traversable by a sonar ray.
        Grid door=new Grid();door.accept(frame(0,0,0,1,-1,-1,-1));
        for(int i=-8;i<=8;i++)if(Math.abs(i)>=3)door.accept(frame(0,120*i,0,20+i,600,-1,-1));
        door.accept(frame(0,0,0,40,1400,-1,-1));
        assert door.evidence[far]>0 && door.evidence[obstacle]<0;
        // A far return needs a new viewpoint, even when dwell produces many samples.
        Grid distant=new Grid();distant.accept(frame(0,0,0,1,2400,-1,-1));
        distant.accept(frame(0,0,0,2,2400,-1,-1));
        assert distant.evidence[Grid.cell(2400,0)]==0;
        assert distant.evidence[Grid.cell(400,0)]<0 && distant.evidence[Grid.cell(1400,0)]==0;
        Grid uncertain=new Grid();
        uncertain.evidence[Grid.cell(400,0)]=3;
        uncertain.accept(frame(0,0,0,1,2400,-1,-1));
        assert uncertain.evidence[Grid.cell(400,0)]==3 && uncertain.evidence[Grid.cell(600,0)]==0;
        distant.accept(frame(120,0,0,3,2280,-1,-1));
        assert distant.evidence[Grid.cell(2400,0)]>0;
    }
    static Frame drivingFrame(int i,int leftPwm,int rightPwm,int lp,int rp,double degrees) {
        Frame f=frame(i*21,0,(int)Math.round(degrees),i*150+100,-1,-1,-1);
        f.full=f.imuReady=true;f.boardMs=f.imuMs=i*150+100;
        f.state=1;f.pwmL=leftPwm;f.pwmR=rightPwm;
        f.pulses=lp;f.rightPulses=rp;f.travel=Math.round(lp*10.42);f.rightTravel=Math.round(rp*10.42);
        f.hasPreciseHeading=true;f.preciseHeading=degrees;
        return f;
    }
    static void headingCorrections() {
        HeadingCorrection filter=new HeadingCorrection();
        double total=0;
        for(int i=0;i<=36;i++) total+=filter.wheels(drivingFrame(i,60,60,i*2,i*2,i));
        assert total<0 && Math.abs(36+total)<36 : "consistent wheel/IMU disagreement";
        filter.reset();total=0;
        for(int i=0;i<40;i++) total+=filter.wheels(drivingFrame(i,60,60,i*4,i,i*2));
        assert total==0 : "large slip disagreement";
        filter.reset();total=0;
        for(int i=0;i<32;i++){
            double turn=Math.toDegrees((2*i*10.42)/135.0);
            total+=filter.wheels(drivingFrame(i,-55,55,i,i,turn));
        }
        assert total==0 : "in-place turns need signed wheel increments";

        SonarWalls.Hit start=new SonarWalls.Hit(0,-500,Math.PI/2,500);
        SonarWalls.Hit end=new SonarWalls.Hit(460,-500,Math.PI/2,500);
        SonarWalls.Segment ref=new SonarWalls.Segment(start,end);
        filter.reset();total=0;
        for(int i=0;i<5;i++){
            SonarWalls.Hit hit=new SonarWalls.Hit(i*100,-500,Math.PI/2,500+i*12);
            total+=filter.wall(1,150*i+1,hit,ref);
        }
        assert total< -1 && total>=-2 : "observable wall tangent";
        filter.reset();total=0;
        for(int i=0;i<5;i++)
            total+=filter.wall(1,150*i+1,new SonarWalls.Hit(0,-500,Math.PI/2,500+i*10),ref);
        assert total==0 : "same viewpoint cannot estimate wall yaw";
        // Exercise real landmark creation/classification as well as the angle fit.
        Grid revisit=new Grid();
        revisit.accept(frame(0,0,0,1,-1,-1,-1));
        long tick=100;
        for(int pass=0;pass<2;pass++){
            double drift=Math.toRadians(pass*7);
            for(int i=0;i<=12;i++){
                double xx=i*80, yy=-500;
                int ox=(int)Math.round(xx*Math.cos(drift)-yy*Math.sin(drift));
                int oy=(int)Math.round(xx*Math.sin(drift)+yy*Math.cos(drift));
                Frame co=frame(ox,oy,90+7*pass,tick,500,-1,-1);
                co.full=co.sonarEnabled=co.imuReady=true;
                co.boardMs=co.imuMs=tick;co.applied="S";
                co.bearing[1]=35;co.bearing[2]=-35;
                revisit.accept(co);
                tick+=300;
            }
        }
        assert revisit.wallYawUpdates>0 && revisit.rotation<0 : "a revisited finite wall corrects heading";

        Grid g=new Grid();
        Frame initial=frame(100,50,40,1,-1,-1,-1);
        g.accept(initial);
        Frame f=frame(450,120,13,5000,900,-1,-1);
        f.full=f.imuReady=true;f.applied="S";f.imuMs=f.boardMs=5000;
        g.accept(f);
        assert Math.abs(g.heading+27)<.01;
        double oldX=g.x,oldY=g.y;byte[] evidence=g.evidence.clone();
        g.align(f,0,oldX,oldY);
        assert Math.hypot(oldX-g.x,oldY-g.y)<.001 && g.heading==0;
        assert Arrays.equals(evidence,g.evidence) && !g.usableEcho(f,f.rays[0]);
        g.accept(f);assert Math.abs(g.heading)<.001;
        g.align(f,90,300,400);g.accept(f);
        assert Math.abs(g.x-300)<.001 && Math.abs(g.y-400)<.001 && Math.abs(g.heading-90)<.001;
        String[] pt=g.waypoint(Grid.cell(600,400)).split(" ");
        Frame at=frame(Integer.parseInt(pt[1]),Integer.parseInt(pt[2]),13,6000,-1,-1,-1);
        double[] mapped=g.mapPose(at);
        assert Math.hypot(mapped[0]-.6,mapped[1]-.4)<.002 : "inverse transform for board waypoints";
    }

    private static void teachBoundary(Grid g,int heading,int start) {
        for(int i=0;i<=18;i++) {
            int t=start+150*i;
            Frame f=frame(0,-900+i*100,heading,t,1000,-1,-1);
            f.full=f.sonarEnabled=true; f.state=1; f.boardMs=t;
            g.accept(f);
        }
    }

    private static void revisitStop(Grid g,int rawX,int heading,int start,int sideRange) {
        long[] stamps={start,start,start};
        for(int i=0;i<18;i++) {
            int t=start+150*i;
            stamps[i%3]=t;
            Frame f=frame(rawX,0,heading,t,1000,sideRange,-1);
            f.full=f.sonarEnabled=true; f.applied="S"; f.boardMs=t;
            for(int j=0;j<3;j++) f.rays[j].stamp=stamps[j];
            f.bearing[1]=35; f.bearing[2]=-35;
            g.accept(f);
        }
    }

    static void revisitOppositeBoundaries() {
        Grid g=new Grid();
        g.accept(parkedFront(100,-1));
        teachBoundary(g,0,1000);
        teachBoundary(g,180,5000);
        revisitStop(g,100,0,10000,1221);
        assert Math.abs(g.x)<5 && Math.abs(g.y)<1 : "align right boundary without along-wall shift";
        assert g.evidence[g.cellAt(1100,0)]<2 : "no duplicate right boundary";
        g=g.configured(MapRules.DEFAULT.withCellCm(5));
        Frame moving=frame(0,200,180,15000,-1,-1,-1);
        moving.full=moving.sonarEnabled=true; moving.state=1; moving.boardMs=15000;
        g.accept(moving);
        revisitStop(g,-75,180,16000,1221);
        assert Math.abs(g.x)<5 && Math.abs(g.y)<1 : "retain left boundary reference across grid resize";
        assert g.evidence[g.cellAt(-1175,0)]<2;
        assert g.evidence[g.cellAt(-1000,0)]>=2 && g.evidence[g.cellAt(1000,0)]>=2;
        Grid sparse=new Grid(); sparse.accept(parkedFront(100,-1)); teachBoundary(sparse,0,1000);
        revisitStop(sparse,120,0,10000,-1);
        assert Math.abs(sparse.x-120)<1 : "one echo cannot relocate the car";
        Grid beyond=new Grid(); beyond.accept(parkedFront(100,-1)); teachBoundary(beyond,0,1000);
        revisitStop(beyond,260,0,10000,1221);
        assert Math.abs(beyond.x-260)<1 : "do not snap to a distant wall";
    }

    static void parkedNearStopScan() {
        Grid grid = new Grid();
        Frame f = frame(0, 0, 0, 1000, 1000, 800, -1);
        f.full = f.peripherals = f.sonarEnabled = f.sonarStopOnly = true;
        f.applied = "S";
        f.boardMs = 1000;
        grid.accept(f, true, false);
        assert grid.cellMm == 100;
        assert grid.evidence[Grid.cell(600, 0)] < 0 && !grid.visited[Grid.cell(600, 0)];
        assert grid.evidence[Grid.cell(1000, 0)] >= 2;
        assert grid.evidence[Grid.cell(400, 200)] < 0;
        assert grid.evidence[Grid.cell(700, 500)] >= 2;
        assert grid.evidence[Grid.cell(600, -400)] == 0;
        f.rays[0].mm = 600;
        f.boardMs = 4000;
        f.rays[0].stamp++;
        grid.accept(f, true, false);
        assert grid.evidence[Grid.cell(600, 0)] < 0 : "stale echo changed the free corridor";
    }

    static void stableWallAndTraversedCell() {
        Grid g=new Grid();
        int wall=Grid.cell(1000,0);
        g.evidence[wall]=8;
        for (int i=0;i<30;i++) g.ray(0,0,0,1800);
        assert g.evidence[wall]==8;
        g.ray(250,0,0,1550);
        assert g.evidence[wall]==7;
        g.accept(frame(0,0,0,10,-1,-1,-1));
        g.accept(frame(1000,0,0,20,-1,-1,-1),false);
        assert g.visited[wall] && g.evidence[wall]==-1;
        for (int i=0;i<30;i++) g.ray(0,0,0,1000);
        assert g.evidence[wall]==-1;
        g.accept(frame(1400,0,0,30,-1,-1,-1),false);
        g.ray(0,0,0,1000);
        assert g.evidence[wall]<0;
        g.ray(200,0,0,800);
        assert g.evidence[wall]>=2 : "two locations can revise a traversal-only cell";
    }

    static Frame parkedFront(long stamp,int range) {
        Frame f=frame(0,0,0,stamp,range,-1,-1);
        f.full=f.peripherals=f.sonarEnabled=f.sonarStopOnly=true;
        f.applied="S"; f.boardMs=stamp;
        return f;
    }

    static void stationaryCorridor() throws IOException {
        Grid g=new Grid();
        int single=Grid.cell(200,0), oldMapBlock=Grid.cell(400,0), confirmed=Grid.cell(600,0);
        g.ray(200,300,-Math.PI/2,300);
        g.ray(600,300,-Math.PI/2,300);
        g.ray(600,500,-Math.PI/2,500);
        g.evidence[oldMapBlock]=9; // Original saved maps have no witness trailer.
        int s=g.evidence[single], c=g.evidence[confirmed];
        Frame repeat=parkedFront(1000,730);
        for(int i=0;i<10;i++)g.accept(repeat);
        assert g.evidence[single]==s && g.evidence[oldMapBlock]==9;
        g.accept(parkedFront(1200,730));
        g.accept(parkedFront(1400,-1)); // Missing, inconsistent and stale scans break a run.
        g.accept(parkedFront(1600,1000));
        g.accept(parkedFront(1800,730));
        Frame stale=parkedFront(2000,730); stale.boardMs+=1900; g.accept(stale);
        g.accept(parkedFront(4000,730));
        g.accept(parkedFront(4200,725));
        assert g.evidence[oldMapBlock]==9;
        for(int i=0;i<8;i++)g.accept(parkedFront(4400+200*i,730));
        assert g.evidence[single]<0 && g.evidence[oldMapBlock]<0;
        assert g.evidence[confirmed]==c && c>=2;
        assert g.evidence[Grid.cell(730,0)]>=2;

        ByteArrayOutputStream bytes=new ByteArrayOutputStream();
        Grid.writeWitnesses(new DataOutputStream(bytes),g.obstacleViews);
        Grid loaded=new Grid();
        System.arraycopy(g.evidence,0,loaded.evidence,0,g.evidence.length);
        loaded.readWitnesses(new DataInputStream(new ByteArrayInputStream(bytes.toByteArray())));
        Grid restarted=loaded.restarted();
        for(int i=0;i<12;i++)restarted.accept(parkedFront(9000+200*i,730));
        assert restarted.evidence[confirmed]==c;
        new Grid().readWitnesses(new DataInputStream(new ByteArrayInputStream(new byte[0])));

        Grid near=new Grid(), mid=new Grid(), far=new Grid();
        near.ray(0,0,0,800); mid.ray(0,0,0,1200); far.ray(0,0,0,1800);
        assert near.evidence[Grid.cell(800,0)]>mid.evidence[Grid.cell(1200,0)];
        assert mid.evidence[Grid.cell(1200,0)]>far.evidence[Grid.cell(1800,0)];
        assert near.evidence[Grid.cell(400,0)]<mid.evidence[Grid.cell(400,0)];
        int white=Grid.cell(400,0);
        for(int i=0;i<20;i++)near.accept(parkedFront(1000+200*i,400));
        assert near.evidence[white]<0;
        near.ray(150,0,0,250); near.ray(150,0,0,250);
        assert near.evidence[white]>=2;
    }

    static void singleStationNearCells() {
        for (int mm:new int[]{199,250,251}) {
            Grid grid=new Grid();
            int target=Grid.cell(mm,0);
            grid.evidence[target]=-8;
            Frame first=parkedFront(1000,mm);
            for(int i=0;i<12;i++) grid.accept(first);
            grid.accept(parkedFront(1400,mm));
            assert grid.evidence[target]==-8 : "two pings and repeated telemetry cannot flip white";
            for(int i=0;i<10;i++) grid.accept(parkedFront(1800+i*400,mm));
            if (mm<=250) assert grid.evidence[target]>=2 : "one close station marks obstacle";
            else assert grid.evidence[target]==-8 : "farther hit still needs corroboration";
        }

        for (int distance:new int[]{199,250,251}) {
            Grid grid=new Grid();
            grid.accept(parkedFront(1000,-1)); // Anchor before moving to the test station.
            grid.ray(200,300,-Math.PI/2,300);
            grid.ray(200,500,-Math.PI/2,500);
            int confirmed=Grid.cell(200,0);
            int old=grid.evidence[confirmed];
            assert old>=2;
            for(int i=0;i<12;i++) {
                Frame f=parkedFront(1400+i*400,730);
                f.x=200-distance;
                for(Frame.Ray ray:f.rays)ray.x=f.x;
                grid.accept(f);
                if(i<2) assert grid.evidence[confirmed]==old;
            }
            if(distance<=250) assert grid.evidence[confirmed]<0 : "same station clears a close corroborated cell";
            else assert grid.evidence[confirmed]==old : "far corroborated cell is protected";
        }

        Grid field=new Grid();
        int front=Grid.cell(200,0);
        field.evidence[front]=-8;
        for (int i=0;i<12;i++) {
            Frame f=parkedFront(1000+500*i,199);
            f.rays[1].mm=347; f.rays[2].mm=227;
            field.accept(f);
        }
        assert field.evidence[front]>=2 : "oblique side rays must not erase a stable near front hit";
        for (int i=0;i<12;i++) field.accept(parkedFront(7000+500*i,730));
        assert field.evidence[front]<0 : "live hit protection expires when the obstacle moves";

        // A confirmed finite wall at 20 cm uses the same gate as the occupancy grid.
        Grid wall=new Grid(); wall.accept(parkedFront(1000,-1));
        for(int y=-360;y<=360;y+=120)wall.accept(frame(0,y,0,2000+y,200,-1,-1));
        int id=Grid.cell(200,0);
        assert wall.evidence[id]>=2;
        for(int i=0;i<12;i++)wall.accept(parkedFront(3000+400*i,730));
        assert wall.evidence[id]<0 : "close stationary scans reopen the landmark tile";
    }

    static void fineGridMigrationAndJitter() throws IOException {
        Grid old=Grid.referenceGrid();
        int wall=old.cellAt(-400,600), boundary=old.cellAt(20000,-20000);
        old.evidence[wall]=8;
        old.evidence[boundary]=-6;
        old.obstacleViews.put(wall,new Grid.Witness(100,200));
        ByteArrayOutputStream bytes=new ByteArrayOutputStream();
        DataOutputStream out=new DataOutputStream(bytes);
        out.writeInt(201); out.writeDouble(247); out.writeDouble(-318); out.writeDouble(37);
        out.write(old.evidence);
        Grid.writeWitnesses(out,old.obstacleViews);
        byte[] legacy=bytes.toByteArray();
        Grid fine=Grid.readSaved(new DataInputStream(new ByteArrayInputStream(legacy)),false);
        assert fine.cellMm==100 && fine.x==247 && fine.y==-318 && fine.heading==37;
        for(int dx:new int[]{-50,50}) for(int dy:new int[]{-50,50}) {
            int child=fine.cellAt(-400+dx,600+dy);
            assert fine.evidence[child]==8 && fine.obstacleViews.get(child).x==100;
            assert fine.worldX(child)==-400+dx && fine.worldY(child)==600+dy;
            assert fine.evidence[fine.cellAt(20000+dx,-20000+dy)]==-6;
        }
        assert fine.evidence[fine.cellAt(-400,700)]==0;
        bytes.reset();
        Grid.writeSaved(out,fine.x,fine.y,fine.heading,fine.evidence,fine.obstacleViews,fine.centerX,fine.centerY,fine.cellMm);
        Grid restored=Grid.readSaved(new DataInputStream(new ByteArrayInputStream(bytes.toByteArray())),false);
        assert Arrays.equals(fine.evidence,restored.evidence) && restored.centerX==-50 && restored.centerY==-50;
        assert restored.obstacleViews.size()==4 && restored.restarted().cellAt(20000,-20000)==fine.cellAt(20000,-20000);
        Grid vision=Grid.readSaved(new DataInputStream(new ByteArrayInputStream(legacy)),true);
        assert vision.size==201 && vision.cellMm==200 && Arrays.equals(old.evidence,vision.evidence);
        for(int x:new int[]{-20000,0,20000}) assert fine.cellAt(x,x)>=0;

        Grid exact=new Grid();
        exact.accept(parkedFront(1000,149));
        exact.accept(parkedFront(1500,151));
        assert exact.evidence[exact.cellAt(151,0)]>0 : "default endpoint follows measured tile";
        EnumMap<MapRules.Option,Integer> options=new EnumMap<>(MapRules.Option.class);
        options.put(MapRules.Option.EDGE,10);
        MapRules edgeFilter=new MapRules(options);
        Grid g=new Grid().configured(edgeFilter);
        fine.configured(edgeFilter);
        int first=g.cellAt(149,0), adjacent=g.cellAt(151,0);
        assert first!=adjacent;
        g.evidence[first]=g.evidence[adjacent]=-8;
        for(int i=0;i<16;i++) {
            g.accept(parkedFront(1000+i*400,i%2==0 ? 149 : 151));
            assert g.evidence[adjacent]<0 : "jitter over a tile boundary must not paint a second wall";
            if(i>=6) assert g.evidence[first]>=2 : "edge jitter must not reset close-range confirmation";
        }
        for(int i=0;i<10;i++) g.accept(parkedFront(8000+i*400,175));
        assert g.evidence[adjacent]>=2 && g.evidence[first]<0 : "a real displacement must move the endpoint";
        for(int i=0;i<16;i++)fine.accept(parkedFront(1000+i*400,i%2==0 ? 199 : 201));
        assert fine.evidence[fine.cellAt(199,0)]>=2 && fine.evidence[fine.cellAt(201,0)]<2;
    }

    static void configurablePatrolMap() throws IOException {
        EnumMap<MapRules.Option,Integer> opts=new EnumMap<>(MapRules.Option.class);
        opts.put(MapRules.Option.CELL,5);
        opts.put(MapRules.Option.SINGLE,320);
        opts.put(MapRules.Option.COUNT,2);
        opts.put(MapRules.Option.SPREAD,12);
        opts.put(MapRules.Option.EDGE,0);
        opts.put(MapRules.Option.BLOCK,4);
        opts.put(MapRules.Option.FREE,3);
        opts.put(MapRules.Option.NEAR,350);
        opts.put(MapRules.Option.MID,800);
        opts.put(MapRules.Option.HIT_NEAR,5);
        opts.put(MapRules.Option.HIT_MID,3);
        opts.put(MapRules.Option.HIT_FAR,2);
        opts.put(MapRules.Option.PASS_NEAR,4);
        opts.put(MapRules.Option.PASS_MID,2);
        opts.put(MapRules.Option.PASS_FAR,1);
        opts.put(MapRules.Option.FREE_CAP,6);
        MapRules rules=new MapRules(opts);
        Grid five=Grid.patrol(rules);
        assert five.cellMm==50 && five.size*five.cellMm>=40200;
        int target=five.cellAt(300,0), aisle=five.cellAt(150,0);
        five.evidence[target]=-5;
        five.accept(parkedFront(500,300));
        assert five.evidence[target]==-5 && five.evidence[aisle]==-4 && five.free(aisle);
        five.accept(parkedFront(900,300));
        assert five.evidence[target]==0 && five.evidence[aisle]==-6;
        five.accept(parkedFront(1300,300));
        assert five.occupied(target) && !five.passable(target);
        assert rules.hitWeight(351)==3 && rules.passWeight(351)==2;
        assert rules.hitWeight(801)==2 && rules.passWeight(801)==1;
        five.evidence[aisle]=-2;
        assert !five.free(aisle);
        five.x=125;five.y=-170;five.heading=37;five.dx=100;five.rotation=.25;
        opts.put(MapRules.Option.CELL,20);
        Grid coarse=five.configured(new MapRules(opts));
        assert coarse.cellMm==200 && coarse.hasAnchor() && coarse.dx==100 && coarse.rotation==.25;
        assert coarse.x==125 && coarse.y==-170 && coarse.heading==37;
        assert coarse.occupied(coarse.cellAt(300,0)) && coarse.size*coarse.cellMm>=40200;
        Grid fine=coarse.configured(rules);
        assert fine.occupied(fine.cellAt(300,0)) && fine.rules==rules;
        for(Grid g:new Grid[]{five,coarse,fine,new Grid()}) {
            ByteArrayOutputStream bytes=new ByteArrayOutputStream();
            Grid.writeSaved(new DataOutputStream(bytes),g.x,g.y,g.heading,g.evidence,g.obstacleViews,g.centerX,g.centerY,g.cellMm);
            Grid saved=Grid.readSaved(new DataInputStream(new ByteArrayInputStream(bytes.toByteArray())),false);
            assert saved.size==g.size && saved.cellMm==g.cellMm && saved.centerX==g.centerX && saved.centerY==g.centerY;
            assert Arrays.equals(g.evidence,saved.evidence);
        }
        ByteArrayOutputStream bytes=new ByteArrayOutputStream();
        DataOutputStream out=new DataOutputStream(bytes);
        out.writeInt(403);out.writeInt(-50);out.writeInt(-50); // 0.54 header, followed by the unchanged payload.
        out.writeDouble(250);out.writeDouble(-150);out.writeDouble(90);
        byte[] cells=new byte[403*403];cells[201*403+201]=8;out.write(cells);
        Grid upgraded=Grid.readSaved(new DataInputStream(new ByteArrayInputStream(bytes.toByteArray())),false);
        assert upgraded.x==250 && upgraded.evidence[upgraded.cellAt(-50,-50)]==8;
        Grid originalSize=upgraded.configured(new MapRules(opts));
        assert originalSize.worldX(originalSize.cellAt(0,0))==0 && originalSize.occupied(originalSize.cellAt(0,0));
        opts.put(MapRules.Option.MID,100);
        try { new MapRules(opts); throw new AssertionError("invalid range"); }
        catch(IllegalArgumentException expected) { /* rejected before changing the grid */ }
    }

    static void closeWallAtStop() {
        Grid grid=new Grid();
        Frame f=frame(0,0,0,3000,49,-1,-1);
        f.full=f.sonarEnabled=f.sonarStopOnly=true;
        f.state=2; f.applied="S"; f.boardMs=3000;
        grid.accept(f,true,false);
        int here=Grid.cell(0,0);
        assert grid.nearReturns[0]!=null && grid.nearReturns[0].x==49;
        assert grid.evidence[here]<0 && grid.evidence[Grid.cell(200,0)]==0;
        f.rays[1].mm=1000;
        f.rays[1].stamp=++f.boardMs;
        grid.accept(f,true,false);
        assert grid.evidence[Grid.cell(400,200)]<0 && !grid.visited[Grid.cell(400,200)];
        f.boardMs+=2000;
        grid.accept(f,true,false);
        assert grid.nearReturns[0]==null;
    }
    static void paths() {
        Grid g = new Grid();
        int origin = Grid.cell(0, 0), goal = Grid.cell(2000, 0);
        assert g.plan(origin, goal, false, false).isEmpty();
        for (int x = -400; x <= 2400; x += Grid.CELL)
            for (int y = -1000; y <= 1000; y += Grid.CELL) g.evidence[Grid.cell(x, y)] = -5;
        g.evidence[Grid.cell(1000, 0)] = 8;
        List<Integer> route = g.plan(origin, goal, false, false);
        assert !route.isEmpty() && route.get(route.size() - 1) == goal;
        assert route.stream().anyMatch(p -> Math.abs(g.worldY(p)) >= 300);
        for (int id : route) assert g.clear(id);
        int frontier = g.plan(origin, -1, true, false).get(0);
        assert g.clear(frontier);
        Pilot p = new Pilot();
        Frame f = frame(0, 0, 0, 1, 1500, 1000, 1000);
        p.goals.add(goal);
        p.start(Pilot.Mode.ROUTE, g, 1);
        assert p.step(g, f, 10) == 'F';
        f.rays[0].mm = 490;
        assert p.step(g, f, 100) == 'F';
        f.rays[0].mm = 410;
        assert p.step(g, f, 200) == 'S';
        assert p.step(g, f, 300) != 'F'; // previous approach excluded
        f.rays[1].mm = -1;
        f.rays[0].mm = -1;
        p.step(g, f, 500);
        p.step(g, f, 4100);
        assert p.mode == Pilot.Mode.IDLE;

        Pilot narrow = new Pilot();
        Frame wall = frame(0, 0, 0, 5, 410, 210, 210);
        narrow.goals.add(goal);
        narrow.start(Pilot.Mode.ROUTE, g, 500);
        narrow.path.add(Grid.cell(200, 0));
        g.evidence[Grid.cell(400, 0)] = -5;
        assert narrow.step(g, wall, 510) == 'S';
        assert narrow.step(g, wall, 520) == 'S';
    }

    static void exploreEchoRecovery() {
        Grid g = new Grid();
        Pilot p = new Pilot();
        Frame missing = frame(0, 0, 0, 1, -1, -1, 625);
        Frame clear = frame(0, 0, 0, 12, 1500, 1000, 1000);
        p.start(Pilot.Mode.EXPLORE, g, 1);
        assert p.step(g, missing, 10) == 'S';
        assert p.step(g, missing, 3600) == 'S' && p.waitingForScan();
        assert p.step(g, missing, 80000) == 'S' && p.mode == Pilot.Mode.EXPLORE;
        assert p.step(g, clear, 80100) == 'S';
        clear.rays[0].stamp++;
        assert p.step(g, clear, 80200) == 'S';
        assert p.step(g, missing, 80300) == 'S'; // Interrupted confirmation starts over.
        assert p.step(g, clear, 80400) == 'S';
        clear.rays[0].stamp++;
        clear.rays[1].stamp++;
        assert p.step(g, clear, 80500) == 'S'; // Third beam is still the old observation.
        clear.rays[2].stamp++;
        assert p.step(g, clear, 80600) != 'S' && !p.waitingForScan();
        assert p.step(g, missing, 80800) == 'S';
        assert p.step(g, missing, 84400) == 'S' && p.waitingForScan();
        assert p.step(g, missing, 200800) == 'S' && p.mode == Pilot.Mode.EXPLORE;

        p.start(Pilot.Mode.EXPLORE, g, 210000);
        assert p.step(g, missing, 210010) == 'S';
        assert p.step(g, missing, 213600) == 'S' && p.waitingForScan();
        p.stop("手动停车");
        assert p.step(g, clear, 214000) == 'S' && p.mode == Pilot.Mode.IDLE;
    }

    static void exploreImuRecovery() {
        Grid g = new Grid();
        Pilot p = new Pilot();
        Frame f = frame(0, 0, 0, 1, 1220, -1, 1250);
        f.full = f.extended = f.peripherals = f.sonarStopOnly = f.sonarEnabled = true;
        f.applied = "S";
        f.bearing[1] = 35;
        f.bearing[2] = -35;
        p.start(Pilot.Mode.EXPLORE, g, 1);
        g.accept(f, true, true);
        f.state = 7;
        f.fault = 1;
        f.boardMs = 1000;
        assert p.step(g, f, 1000) == 'S' && p.waitingForImu() && p.mode == Pilot.Mode.EXPLORE;
        f.state = f.fault = 0;
        f.imuReady = true;
        for (int t = 1100; t <= 4400; t += 100) {
            f.boardMs = t;
            // A stuck timestamp, a rolling wheel and a fresh dropout each interrupt confirmation.
            f.imuMs = t < 2400 ? 1100 : t;
            f.leftRpm10 = t == 2800 ? 120 : 0;
            f.imuReady = t != 3300;
            for (Frame.Ray r : f.rays) r.stamp = t;
            char action = p.step(g, f, t);
            if (t < 4400) assert action == 'S' && p.waitingForImu();
            else assert action == 'F' && !p.waitingForImu() && p.mode == Pilot.Mode.EXPLORE;
        }
        for (int state : new int[]{2,4,5,7,8}) {
            p.start(Pilot.Mode.EXPLORE, g, 4500);
            f.state = 7;
            f.fault = 1;
            assert p.step(g, f, 4510) == 'S' && p.waitingForImu();
            f.state = state;
            f.fault = state == 7 ? 2 : 0;
            assert p.step(g, f, 4520) == 'S' && !p.waitingForImu() && p.mode == Pilot.Mode.IDLE;
        }
        p.start(Pilot.Mode.EXPLORE, g, 4600);
        f.state = 7;
        f.fault = 1;
        assert p.step(g, f, 4610) == 'S' && p.waitingForImu();
        p.stop("用户停车");
        f.state = f.fault = 0;
        assert p.step(g, f, 8000) == 'S' && !p.waitingForImu();
    }

    static void nearStopExploration() {
        Pilot p = new Pilot();
        Grid g = new Grid();
        Frame f = frame(0, 0, 0, 1, 1220, -1, 1230);
        f.sonarStopOnly = f.sonarEnabled = f.imuReady = true;
        p.start(Pilot.Mode.EXPLORE, g, 10);
        g.accept(f, true, true);
        assert p.step(g, f, 100) == 'F'; // Missing left echo with a usable forward corridor.
        f.rays[0].mm = -1;
        assert p.step(g, f, 300) == 'F'; // Brief dropout inside recently observed free space.
        f.rays[2].mm = -1;
        f.rays[1].mm = 1400;
        assert p.step(g, f, 1000) == 'L'; // Only the left echo is valid.
        assert p.wireCommand(g, 'L').equals("L");
        f.rays[1].mm = -1;
        f.rays[2].mm = 1400;
        assert p.step(g, f, 1200) == 'R';
        f.rays[2].mm = -1;
        assert p.step(g, f, 180000) == 'R' && p.mode == Pilot.Mode.EXPLORE;
        f.rays[0].mm = 1220;
        assert p.step(g, f, 181000) == 'F';
        f.state = 2;
        assert p.step(g, f, 181100) == 'S' && p.mode == Pilot.Mode.IDLE;
        f.state = 0;
        for (int sector = 0; sector < 3; sector++) {
            p.start(Pilot.Mode.EXPLORE, g, 181200);
            for (Frame.Ray ray : f.rays) ray.mm = -1;
            f.rays[sector].mm = sector == 0 ? 50 : 210; // Side clearance ≈ 45 mm.
            assert p.step(g, f, 181300) == 'S' && p.mode == Pilot.Mode.IDLE;
        }
        for (int fault : new int[]{4, 5, 7, 8}) {
            p.start(Pilot.Mode.EXPLORE, g, 182000);
            f.state = fault;
            assert p.step(g, f, 182010) == 'S' && p.mode == Pilot.Mode.IDLE;
        }
    }

    static void shortObservedFrontier() {
        Grid g = new Grid();
        Frame f = frame(0, 0, 0, 1, 665, -1, 658);
        Pilot p = new Pilot();
        p.start(Pilot.Mode.EXPLORE, g, 1);
        assert p.step(g, f, 10) == 'S'; // Unknown ground.
        g.accept(f);
        assert g.plan(Grid.cell(0,0), -1, true, false).equals(Collections.singletonList(Grid.cell(100,0)));
        assert p.step(g, f, 20) == 'F';
        assert p.wireCommand(g, 'F').equals("G 100 0");
        p.path.clear();
        g.evidence[Grid.cell(200, 200)] = 5;
        assert p.step(g, f, 30) == 'S'; // Obstacle adjacent to the proposed cell.
    }

    static void straightEchoRecovery() {
        Grid grid = new Grid();
        Pilot p = new Pilot();
        p.start(Pilot.Mode.EXPLORE, grid, 1);
        p.path.add(Grid.cell(400, 0));
        Frame f = frame(0, 0, 0, 101, -1, -1, 900);
        assert p.step(grid, f, 100) == 'S';
        assert p.step(grid, f, 4000) == 'S' && p.waitingForScan();
        f.rays[0].mm = 1500;
        assert p.step(grid, f, 5000) == 'S';
        f.rays[0].stamp++;
        assert p.step(grid, f, 5100) == 'S'; // The same right-side ping is not a second scan.
        f.rays[2].stamp++;
        assert p.step(grid, f, 5200) == 'F' && !p.waitingForScan();
        f.rays[2].mm = 100;
        assert p.step(grid, f, 5300) == 'S'; // The remaining side is too close.

        f.rays[2].mm = 900;
        f.extended = true;
        f.boardMs = 0xffffffffL - 2;
        f.rays[0].stamp = f.rays[2].stamp = 5; // Ping finished 8 ms after the last tick, across wrap.
        assert p.step(grid, f, 5400) == 'F';
        f.rays[0].stamp = 30;
        assert p.step(grid, f, 5500) == 'S';
        f.boardMs = 1000;
        f.rays[0].stamp = 549;
        f.rays[2].stamp = 999;
        assert p.step(grid, f, 5600) == 'S'; // Stale front ping.
    }

    static void narrowCorridor() {
        Grid g = new Grid();
        for (int x = 0; x <= 800; x += Grid.CELL) {
            g.evidence[Grid.cell(x, 0)] = -4;
            g.evidence[Grid.cell(x, 200)] = g.evidence[Grid.cell(x, -200)] = 8;
        }
        assert !g.clearTurn(200);
        assert g.plan(Grid.cell(0, 0), Grid.cell(800, 0), false, false).isEmpty();
        Pilot p = new Pilot();
        p.goals.add(Grid.cell(800, 0));
        p.start(Pilot.Mode.ROUTE, g, 1);
        Frame f = frame(0, 0, 0, 5, 1500, 260, 260);
        assert p.step(g, f, 10) == 'F'; // Estimated chassis gaps both around 7.5 cm.
        assert p.wireCommand(g, 'F').equals("G 800 0");
        f.rays[1].mm = -1;
        assert p.step(g, f, 100) == 'F'; // One observed wall is enough for straight motion.
        f.rays[2].mm = 210;
        assert p.step(g, f, 200) == 'S';

        Grid corner = new Grid();
        Pilot turn = new Pilot();
        turn.goals.add(Grid.cell(400, 400));
        turn.start(Pilot.Mode.SURVEY, corner, 1);
        turn.path.add(Grid.cell(200, 0));
        turn.path.add(Grid.cell(400, 0));
        turn.path.add(Grid.cell(400, 200));
        turn.path.add(Grid.cell(400, 400));
        f = frame(0, 0, 0, 5, 1500, 900, 900);
        assert turn.step(corner, f, 10) == 'F';
        assert turn.wireCommand(corner, 'F').equals("G 400 0");
        corner.x = 150;
        assert turn.step(corner, f, 15) == 'F';
        corner.x = 370;
        assert turn.step(corner, f, 20) == 'L';
        corner.evidence[Grid.cell(400, -200)] = 8;
        assert turn.step(corner, f, 30) == 'S'; // Obstacle in the body sweep, outside the front beam.
    }

    static void peripheralFrames() {
        String[] legacy = new String[64];
        Arrays.fill(legacy, "0");
        legacy[0] = "T";
        legacy[1] = "42";
        legacy[46] = "S";
        String line = String.join(" ", legacy);
        assert !Frame.parse(line, 42).peripherals && Frame.parse(line, 42).parked();
        legacy[44] = "30";
        assert !Frame.parse(String.join(" ", legacy), 42).parked();
        legacy[44] = "0";
        legacy[46] = "D";
        assert !Frame.parse(String.join(" ", legacy), 42).parked();
        Frame fixed = Frame.parse(line + " 2 1 20", 42);
        assert fixed.peripherals && fixed.sonarEnabled && fixed.servoMode == 2 && fixed.scanEpoch == 20;
        Frame off = Frame.parse(line + " 4 0 21", 42);
        assert !off.sonarEnabled && off.servoMode == 4 && off.scanEpoch == 21;
        Frame diagnostic = Frame.parse(line + " 0 1 22 196609 2 3", 42);
        assert diagnostic.diagnostics && diagnostic.peripherals && diagnostic.imuDiag == 196609 &&
            diagnostic.imuReconfigs == 2 && diagnostic.imuBusResets == 3;
        try {
            Frame.parse(line + " 4 1 21", 42);
            throw new AssertionError("Off mode accepted with sonar enabled");
        } catch (IllegalArgumentException expected) {}
        legacy[46] = "S";
        legacy[5] = "-12450";
        legacy[52] = "-25";
        String reply = String.join(" ", legacy) + " 1 1 23 0 0 0";
        Frame angle = Frame.parse(reply, 42, "P M -25");
        assert angle.angle == -12 && angle.fixedSonarAt(-25) && !angle.rawSonar;
        assert !angle.fixedSonarAt(25);

        String k=String.join(" ",legacy)+" 0 2 10 0 0 0 0 0 0 0";
        assert Frame.parse(k,42,"K R 60 0").proximityMask==-1;
        assert Frame.parse(k+" 4",42,"K R 60 2").proximityMask==4;
        assert Frame.parse(k+" 0",42,"K Q 3").proximityMask==0;
        assert !Frame.warningReply("K C 0 2");
        try { Frame.parse(k+" 8",42,"K R 60 2");throw new AssertionError("invalid direction mask"); }
        catch(IllegalArgumentException expected) {}
        legacy[7] = "1627";
        reply = String.join(" ", legacy) + " 1 1 23 0 0 0 9487 0 0 65";
        Frame raw = Frame.parse(reply, 42, "P O");
        assert raw.parked() && raw.diagnostics && raw.rawSonar && raw.sonarFlags == 65;
        assert raw.angle == -12 && raw.rays[0].mm == 1627 && raw.servo == -25;
    }

    /* Same app pilot and parser, driven by accelerated native simulation. */
    static void serve(String mission) throws Exception {
        BufferedReader in = new BufferedReader(new InputStreamReader(System.in));
        Grid grid = new Grid();
        Pilot pilot = new Pilot();
        String s;
        int tick = 0;
        boolean started = false;
        while ((s = in.readLine()) != null) {
            Frame f = Frame.parse(s, 42);
            grid.accept(f);
            if (!started && tick >= 7) {
                if (!mission.equals("explore"))
                    pilot.goals.add(Grid.cell(mission.equals("route") ? 800 : 1600, 0));
                pilot.start(
                    mission.equals("explore") ? Pilot.Mode.EXPLORE : Pilot.Mode.SURVEY, grid, tick * 100L);
                started = true;
            }
            char cmd = pilot.step(grid, f, tick * 100L);
            System.out.println(
                pilot.wireCommand(grid, cmd) + "|" + Math.round(grid.x) + "|" + pilot.status);
            System.out.flush();
            tick++;
        }
    }
    static void visualMapping() {
        VisionGrid survey = new VisionGrid();
        VisionGrid.Basis facing = new VisionGrid.Basis(2, .1f, 3, 2, 2);
        int origin = Grid.referenceCell(0, 0), ahead = Grid.referenceCell(200, 0), left = Grid.referenceCell(200, 200);
        assert facing.cell(1.8f, 2.8f) == left;
        for (int i = 0; i < 2; ++i) {
            survey.observe(facing, 2, .10f, 3, 255);
            survey.observe(facing, 2, .10f, 2.8f, 255);
            survey.observe(facing, 1.8f, .10f, 2.8f, 255);
            survey.observe(facing, 2.4f, .80f, 2.8f, 255);
            assert survey.snapshot()[left] == 0;
            survey.finishFrame();
        }
        byte[] cells = survey.snapshot();
        assert cells[origin] < 0 && cells[ahead] < 0 && cells[left] < 0;
        assert cells[Grid.referenceCell(200, -400)] == 0;
        survey.observe(facing, 1.8f, .22f, 2.8f, 255);
        survey.observe(facing, 1.8f, .22f, 2.8f, 255);
        survey.finishFrame();
        assert survey.snapshot()[left] == 0;
        survey.observe(facing, 1.8f, .22f, 2.8f, 255);
        survey.finishFrame(.15f, 0);
        assert survey.snapshot()[left] >= 2;

        VisionGrid speck = new VisionGrid();
        speck.observe(facing, 2, .15f, 3, 255);
        speck.finishFrame(0, 0);
        for (int i = 0; i < 3; i++) {
            for (int pixel = -1; pixel <= 1; ++pixel)
                speck.observe(facing, 2 + pixel * .02f, .10f, 3, 255);
            speck.finishFrame(i * .15f, 0);
            assert speck.snapshot()[origin] == (i == 2 ? -8 : 0);
        }

        VisionGrid weak = new VisionGrid();
        for (int frame = 0; frame < 6; ++frame) {
            weak.observe(facing, 2, .10f, 3, 100);
            weak.observe(facing, 2, .10f, 3, 100);
            weak.finishFrame();
        }
        assert weak.snapshot()[origin] == 0;
        for (int frame = 0; frame < 4; ++frame) {
            for (int pixel = -1; pixel <= 1; ++pixel)
                weak.observe(facing, 2 + pixel * .02f, .10f, 3, 100);
            weak.finishFrame();
            assert frame == 3 ? weak.snapshot()[origin] < 0 : weak.snapshot()[origin] == 0;
        }

        VisionGrid preview = new VisionGrid();
        for (int frame = 0; frame < 2; ++frame) {
            for (int pixel = 0; pixel < 4; ++pixel) {
                preview.observePreview(facing, 2 + pixel * .01f, .1f, 3);
                preview.observePreview(facing, 2 + pixel * .01f, .1f, 2.8f);
            }
            preview.finishFrame();
        }
        byte[] tentative = preview.snapshot();
        assert tentative[origin] == Grid.VISUAL_PREVIEW && tentative[ahead] == Grid.VISUAL_PREVIEW;
        assert !Grid.visualStartReady(tentative, origin,Grid.REFERENCE_N);
        Grid draft = Grid.referenceGrid();
        draft.visionReference = true;
        System.arraycopy(tentative, 0, draft.evidence, 0, tentative.length);
        assert !draft.passable(ahead) && draft.plan(origin, ahead, false, false).isEmpty();
        Pilot draftPilot = new Pilot();
        draftPilot.goals.add(ahead);
        draftPilot.start(Pilot.Mode.ROUTE, draft, 5);
        assert draftPilot.mode == Pilot.Mode.IDLE;

        Grid g = Grid.referenceGrid();
        g.visionReference = true;
        System.arraycopy(survey.snapshot(), 0, g.evidence, 0, g.evidence.length);
        g.accept(frame(1000, 500, 90, 1, 200, 1600, 1600));
        assert g.evidence[ahead] < 0 && g.evidence[left] >= 2;
        assert Math.hypot(g.x, g.y) < 1e-6;
        assert g.waypoint(ahead).equals("G 1000 700");
        assert g.plan(origin, ahead, false, false, false).equals(Collections.singletonList(ahead));
        assert !g.clearTurn(200);
        assert !g.passable(Grid.referenceCell(400, 0));

        Pilot p = new Pilot();
        p.goals.add(Grid.referenceCell(800, 0));
        p.start(Pilot.Mode.ROUTE, g, 10);
        assert p.step(g, frame(1000, 500, 90, 2, 2000, 2000, 2000), 20) == 'S';
        assert p.mode == Pilot.Mode.IDLE;
    }

    static void supplementVisualMap() {
        int origin = Grid.referenceCell(0, 0), ahead = Grid.referenceCell(200, 0);
        int left = Grid.referenceCell(0, 200), far = Grid.referenceCell(800, 0), blocked = Grid.referenceCell(0, -200);
        byte[] old = new byte[Grid.REFERENCE_N * Grid.REFERENCE_N];
        old[origin] = 8;
        old[ahead] = -8;
        old[far] = Grid.VISUAL_PREVIEW;
        old[blocked] = 8;
        VisionGrid supplement = new VisionGrid(old);
        VisionGrid.Basis basis = new VisionGrid.Basis(0, 0, 0, 1, 0);
        assert Arrays.equals(old, supplement.snapshot());
        for (int view = 0; view < 4; view++) {
            for (int point = 0; point < 4; point++) {
                supplement.observe(basis, point * .02f, 0, 0, 100);
                supplement.observePreview(basis, point * .02f, 0, 0);
                supplement.observe(basis, point * .02f, 0, .2f, 255);
            }
            supplement.observe(basis, 0, .18f, .2f, 255);
            supplement.finishFrame(view * .12f, 0);
        }
        assert supplement.snapshot()[origin] == 8;
        assert supplement.snapshot()[blocked] >= 2;
        assert supplement.snapshot()[ahead] == -8 && supplement.snapshot()[far] == Grid.VISUAL_PREVIEW;

        float[] viewpoints = {0, 0, .12f, .04f, .24f};
        for (int i = 0; i < viewpoints.length; ++i) {
            for (int point = 0; point < 3; point++)
                supplement.observe(basis, point * .02f, 0, 0, 255);
            supplement.observe(basis, 0, 0, -.2f, 255);
            supplement.finishFrame(viewpoints[i], 0);
            assert (supplement.snapshot()[origin] < 0) == (i == viewpoints.length - 1);
        }
        byte[] updated = supplement.snapshot();
        assert updated[left] < 0 && updated[ahead] == -8 && updated[far] == Grid.VISUAL_PREVIEW;
        assert updated[blocked] >= 2 && Grid.visualStartReady(updated, origin,Grid.REFERENCE_N);
        assert old[origin] == 8;
        supplement.observe(basis, .20f, .18f, 0, 255);
        supplement.finishFrame(.36f, 0);
        assert supplement.snapshot()[ahead] == 0;
        supplement.observe(basis, 0, .18f, 0, 255);
        supplement.finishFrame(.48f, 0);
        assert supplement.snapshot()[origin] >= 2;
    }

    static void validateDepthAgainstGround() {
        VisionGrid.Basis shortHeading = new VisionGrid.Basis(0, 0, 0, .25f, 0);
        assert shortHeading.cell(.2f, 0) == Grid.referenceCell(200, 0);
        assert !VisionGrid.depthAgreesWithFloor(12, 8, 32392, 0);
        assert !VisionGrid.depthAgreesWithFloor(12, 0, 1, 4883);
        assert VisionGrid.depthAgreesWithFloor(12, 300, 30, 0);
        assert VisionGrid.depthAgreesWithFloor(0, 0, 100, 0);
        VisionGrid.Basis basis = new VisionGrid.Basis(0, 0, 0, 1, 0);
        int origin = Grid.referenceCell(0, 0), ahead = Grid.referenceCell(200, 0);
        VisionGrid survey = new VisionGrid();
        for (int i = 0; i < 4; i++) {
            survey.observePlane(basis, 0, 0, true, 0, 0);
            survey.observePlane(basis, .2f, 0, false, .15f * i, 0);
        }
        assert survey.snapshot()[origin] == Grid.VISUAL_PREVIEW;
        assert survey.snapshot()[ahead] == Grid.VISUAL_PREVIEW;
        for (int i = 0; i < 3; ++i) survey.observePlane(basis, .2f, 0, true, .15f * i, 0);
        assert survey.snapshot()[ahead] < 0;
        assert survey.confirmationViews(origin) == 1;
        assert !Grid.visualStartReady(survey.snapshot(), origin,Grid.REFERENCE_N);
        survey.observePlane(basis, 0, 0, true, .15f, 0);
        assert survey.snapshot()[origin] == Grid.VISUAL_PREVIEW;
        survey.observePlane(basis, 0, 0, true, .3f, 0);
        assert survey.snapshot()[origin] < 0;
        assert Grid.visualStartReady(survey.snapshot(), origin,Grid.REFERENCE_N);
        survey.observe(basis, 0, .2f, 0, 255);
        survey.finishFrame(.30f, 0);
        assert survey.snapshot()[origin] == 0;
        survey.observe(basis, 0, .2f, 0, 255);
        survey.finishFrame(.45f, 0);
        assert survey.snapshot()[origin] >= 2;
    }

    static void alignDepthToGround() {
        DepthAlignment alignment = new DepthAlignment();
        int[] ground = {550, 640, 735, 840, 960, 1060};
        int[][] expected = {ground, ground, ground, ground};
        int[][] raw = {
            {830, 760, 1120, 720, 670, 790},
            {610, 790, 690, 750, 1170, 1050},
            {625, 727, 835, 955, 1091, 1205},
            {902, 640, 1000, 802, 1100, 759},
        };
        alignment.observe(0, 0, expected, raw, ground.length);
        alignment.observe(.02f, 0, expected, raw, ground.length);
        alignment.observe(.09f, 0, expected, raw, ground.length);
        assert alignment.result() == null;
        alignment.observe(.18f, 0, expected, raw, ground.length);
        DepthAlignment.Result fit = alignment.result();
        assert fit != null && fit.layout == 2 && Math.abs(fit.scale - .88) < .01;
        assert fit.matches == 18 && fit.errorMm <= 1;
        assert DepthAlignment.matches(840, 955, fit.scale);
        assert !DepthAlignment.matches(840, 740, fit.scale);
        assert DepthAlignment.imageRow(4, 90, fit.layout) == 85;
        assert DepthAlignment.imageColumn(3, 160, fit.layout) == 3;

        DepthAlignment incoherent = new DepthAlignment();
        int[][] noise = {raw[0], raw[1], raw[0], raw[3]};
        for (int i = 0; i < 5; ++i) incoherent.observe(i * .10f, 0, expected, noise, ground.length);
        assert incoherent.result() == null;
        assert DepthAlignment.localFloorMatch(840, 855, 190, 1, .75f, 8, false);
        assert !DepthAlignment.localFloorMatch(840, 855, 105, 1, .75f, 8, false);
        assert DepthAlignment.localFloorMatch(840, 955, 105, .88, .75f, 8, true);
        assert !DepthAlignment.localFloorMatch(840, 891, 190, 1, .95f, 8, false);
        assert !DepthAlignment.localFloorMatch(840, 855, 190, 1, .75f, 40, false);
        assert !DepthAlignment.localFloorMatch(840, 0, 190, 1, .75f, 8, false);

        VisionGrid local = new VisionGrid();
        VisionGrid.Basis basis = new VisionGrid.Basis(0, 0, 0, 1, 0);
        int origin = Grid.referenceCell(0, 0);
        for (int view = 0; view < 3; ++view) {
            boolean confirmed = DepthAlignment.localFloorMatch(840, 855, 190, 1, .75f, 8, false);
            local.observePlane(basis, 0, 0, confirmed, view * .14f, 0);
            assert (local.snapshot()[origin] < 0) == (view == 2);
        }
    }

    static void boardRouteRecovery() {
        Frame f = parkedFront(1000, 1000);
        f.full = f.imuReady = f.sonarEnabled = f.sonarStopOnly = true;
        f.applied = "S";
        f.routeId = 4; f.routeCount = 2; f.routeIndex = 1;
        f.routeStatus = Frame.ROUTE_ACTIVE;
        BoardRouteRecovery r = new BoardRouteRecovery();
        List<Integer> cells = List.of(123, 456);
        f.routeIndex = 0;
        r.track(f, cells, 55, 1000);
        r.observe(f, 1000, false);
        assert r.remaining().equals(cells);
        f.routeIndex = 1;
        r.observe(f, 1000, false);
        assert r.remaining().equals(List.of(456));
        f.routeStatus = Frame.ROUTE_DONE;
        f.routeIndex = 2;
        r.observe(f, 1000, false);
        assert r.remaining().isEmpty();

        f.routeIndex = 1;
        for (boolean blocked : new boolean[]{false, true}) {
            f.boardMs = f.imuMs = 1000;
            f.state = f.fault = 0;
            f.routeStatus = Frame.ROUTE_ACTIVE;
            r.track(f, cells, 55, 1000);
            f.routeStatus = blocked ? Frame.ROUTE_BLOCKED : Frame.ROUTE_ABORTED;
            f.state = blocked ? 2 : 7;
            f.fault = blocked ? 0 : 1;
            assert r.observe(f, 1000, false) == BoardRouteRecovery.Action.WAIT;
            f.state = f.fault = 0;
            f.imuReady = !blocked;
            for (int t = 1100; t <= 2500; t += 100) {
                f.boardMs = t;  // repeated IMU stamp and/or a latched close stop
                assert r.observe(f, t, false) == BoardRouteRecovery.Action.WAIT;
            }
            f.imuReady = true;
            for (int t = 2600; t <= 3600; t += 100) {
                f.boardMs = f.imuMs = t;
                assert r.observe(f, t, true) == (t < 3600 ? BoardRouteRecovery.Action.WAIT :
                    BoardRouteRecovery.Action.RESUME);
            }
            assert r.remaining().equals(List.of(456)) && r.pwm == 55;
            f.state = 5;
            assert r.observe(f, 3601, true) == BoardRouteRecovery.Action.CANCEL;
            assert r.remaining().isEmpty();
        }
        for (int fault : new int[]{2, 3, 4, 6}) {
            r.track(f, cells, 60, 3601);
            f.routeStatus = Frame.ROUTE_ABORTED; f.state = 7; f.fault = fault;
            assert r.observe(f, 3601, true) == BoardRouteRecovery.Action.NONE && !r.waiting;
        }
        f.fault = 1;
        r.track(f, cells, 60, 3601);
        assert r.observe(f, 3601, false) == BoardRouteRecovery.Action.WAIT;
        f.routeId++;
        assert r.observe(f, 3700, true) == BoardRouteRecovery.Action.CANCEL;
        r.track(f, cells, 60, 3700);
        assert r.observe(f, 3700, false) == BoardRouteRecovery.Action.WAIT;
        r.clear(); // An operator cancellation invalidates late telemetry.
        assert r.observe(f, 3800, true) == BoardRouteRecovery.Action.NONE;
    }

    static void obstacleRetreat() {
        Grid g = new Grid();
        for (int row=-4; row<=12; row++)
            for (int col=-5; col<=5; col++) g.evidence[g.cellAt(row*100,col*100)] = -8;
        g.lockSurvey();
        byte[] original = g.evidence.clone();
        g.x = 240;
        int goal = g.cellAt(800,0), hit = g.cellAt(276,0);
        List<Integer> goals = List.of(goal);
        Frame f = parkedFront(2000,36);
        f.x = 240; f.imuReady = true; f.imuMs = f.boardMs;
        BoardRouteRecovery recovery = new BoardRouteRecovery();
        f.routeId = 8; f.routeCount = 3; f.routeIndex = 1; f.routeStatus = Frame.ROUTE_ACTIVE;
        recovery.track(f, List.of(123,456,goal), List.of(123,goal), 55, 2000);
        recovery.observe(f, 2000, false);
        assert recovery.remainingGoals().equals(goals);
        Frame sonar = parkedFront(2000,36);
        sonar.rawSonar = sonar.imuReady = true;
        sonar.x = sonar.rays[0].x = 240; sonar.imuMs = sonar.boardMs; sonar.sonarFlags = 8;
        for (boolean turned : new boolean[]{true,false}) {
            RouteRetreat retreat = new RouteRetreat();
            for (int x=0; x<240; x+=20) {
                Frame approach = parkedFront(800+x*5,1000);
                approach.x = x; approach.angle = turned && x<180 ? 40 : 0;
                approach.routeIndex = 1; approach.pwmL = approach.pwmR = 55; approach.applied = "G";
                approach.imuReady = true; approach.imuMs = approach.boardMs;
                retreat.remember(approach);
            }
            f.x = 240; f.state = f.taskId = 0; f.applied = "S"; f.routeIndex = 1;
            retreat.blocked(f, 2000);
            ArrayList<Integer> avoided = new ArrayList<>();
            assert !retreat.prepare(g, f, sonar, 3000, 55, List.of(hit), avoided); // Destination occupied.
            sonar.rays[0].stamp = 1400;
            assert !retreat.prepare(g, f, sonar, 3000, 55, goals, avoided);
            sonar.rays[0].stamp = 2000;
            assert !retreat.prepare(g, f, sonar, 3000, 55, goals, new ArrayList<>(List.of(hit)));
            assert retreat.prepare(g, f, sonar, 3000, 55, goals, avoided) == !turned;
            if (turned) { assert avoided.isEmpty(); continue; }
            assert avoided.equals(List.of(hit)) && "D 1 -120 45 1".equals(retreat.command);
            Frame ack = parkedFront(3200,200);
            ack.imuReady = true; ack.imuMs = ack.boardMs; ack.x = 180;
            ack.taskId = 1; ack.applied = "D"; ack.state = 1; ack.target = -120;
            assert retreat.acknowledge(ack,3200);
            ack.y = 50; assert !retreat.acknowledge(ack,3300);
            ack.y = 0; ack.x = 120; ack.state = 6;
            assert retreat.acknowledge(ack,3400) && "S".equals(retreat.command);
            ack.state = 0; ack.applied = "S";
            assert retreat.acknowledge(ack,3500) && retreat.command == null;
            ArrayList<Integer> detour = RouteRetreat.plan(g,120,0,goals,avoided);
            assert detour.size()>1 && detour.get(detour.size()-1)==goal;
            assert Arrays.equals(original,g.evidence);
        }
    }

    static void lockedSurvey() throws IOException {
        EnumMap<MapRules.Option,Integer> settings = new EnumMap<>(MapRules.Option.class);
        settings.put(MapRules.Option.FREE, 3);
        settings.put(MapRules.Option.BLOCK, 4);
        for (int cm : new int[]{5, 10, 20}) {
            Grid live = Grid.patrol(new MapRules(settings).withCellCm(cm));
            live.accept(frame(0, 0, 0, 1, -1, -1, -1));
            for (int row = -2; row <= 8; row++)
                for (int col = -2; col <= 2; col++)
                    live.evidence[live.cellAt(row * live.cellMm, col * live.cellMm)] = -3;
            int uncertain = live.cellAt(0, 800), wall = live.cellAt(0, 1200);
            live.evidence[uncertain] = -2;
            live.evidence[wall] = 4;
            byte[] snapshot = live.snapshotCells();
            assert snapshot[uncertain] == 0 && snapshot[wall] > 0;
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            Grid.writeSaved(new DataOutputStream(bytes), live.x, live.y, live.heading, snapshot,
                Collections.emptyMap(), live.centerX, live.centerY, live.cellMm);
            Grid reopened = Grid.readSaved(new DataInputStream(new ByteArrayInputStream(bytes.toByteArray())), false);
            assert reopened.cellMm == live.cellMm && reopened.size == live.size;
            System.arraycopy(snapshot, 0, live.evidence, 0, snapshot.length);
            for (Grid g : new Grid[]{live, reopened}) {
                g.lockSurvey();
                g.accept(frame(0, 0, 0, 2, 400, 400, 400));
                Frame moved = frame(100, 0, 15, 3, 300, 300, 300);
                g.accept(moved);
                g.confirmedObstacle(moved.rays[0]);
                g.ray(0, 0, 0, 400);
                assert g.x == 100 && g.heading == 15;
                assert Arrays.equals(snapshot, g.evidence) && g.restarted().lockedSurvey;
                assert g.configured(MapRules.DEFAULT) == g;
                int goal = g.cellAt(300, 0);
                assert Pilot.boardPath(g, new ArrayList<>(List.of(goal))).equals(List.of(goal));
            }
        }
    }

    static void boardRouteGeometry() {
        for (int cm : new int[]{5, 10, 20}) {
            Grid g = Grid.patrol(MapRules.DEFAULT.withCellCm(cm));
            int cell = g.cellMm;
            // Known room with a long wall and open space to one side.
            for (int x = -2; x <= 24; x++)
                for (int y = 0; y <= 12; y++)
                    g.evidence[g.cellAt(x*cell, y*cell)] = y == 0 ? (byte)8 : (byte)-8;
            int lane = cm == 5 ? 2 : 1;
            g.y = lane*cell;
            int goal = g.cellAt(20*cell, g.y);
            assert g.clearBoardLeg(g.x, g.y, goal);
            ArrayList<Integer> route = Pilot.boardPath(g, new ArrayList<>(List.of(goal)));
            assert route.size() >= 3 && route.get(route.size()-1) == goal;
            assert route.stream().anyMatch(id -> g.worldY(id) > g.y);
            double x = g.x, y = g.y;
            for (int id : route) {
                assert g.clearBoardLeg(x, y, id);
                x = g.worldX(id);
                y = g.worldY(id);
            }
        }
        Grid g = new Grid();
        for (int x = -5; x <= 12; x++)
            for (int y = -6; y <= 16; y++)
                g.evidence[g.cellAt(x*100, y*100)] = -8;
        int via = g.cellAt(500, 0), end = g.cellAt(500, 1400);
        g.evidence[g.cellAt(500, 600)] = 8;
        assert !g.clearBoardLeg(500, 0, end);
        ArrayList<Integer> route = Pilot.boardPath(g, new ArrayList<>(List.of(via, end)));
        assert route.get(0) == via && route.get(route.size()-1) == end;
        assert route.size() <= 5;
        boolean diagonal = false;
        double x = g.x, y = g.y;
        for (int id : route) {
            assert g.clearBoardLeg(x, y, id);
            diagonal |= g.worldX(id) != x && g.worldY(id) != y;
            x = g.worldX(id);
            y = g.worldY(id);
        }
        assert diagonal;
        Grid pinch = new Grid();
        int corner = pinch.cellAt(100, 100);
        pinch.evidence[pinch.cellAt(0, 0)] = pinch.evidence[corner] = -8;
        assert Pilot.boardPath(pinch, new ArrayList<>(List.of(corner))).isEmpty();
        assert Pilot.boardPath(g, new ArrayList<>(List.of(via, g.cellAt(-900, 0)))).isEmpty();
    }

    static void manualMapping() {
        boolean[] blocked = new boolean[8 * 4];
        blocked[2 * 4] = true;
        blocked[4 * 4 + 3] = true;
        Grid g = new Grid(300, 8, 4, 1, 2, 0, 75, blocked);
        int start = g.tile(1, 2), forward = g.tile(3, 2), leftBottle = g.tile(3, 1), rightBottle = g.tile(5, 4);
        assert g.cellAt(0, 0) == start && g.worldY(start) == 75;
        assert g.cellAt(0, -76) == g.tile(1, 3);
        assert g.worldX(g.tile(8, 4)) == 2100 && g.worldY(g.tile(8, 4)) == -525;
        assert g.rowOf(rightBottle) == 5 && g.columnOf(rightBottle) == 4;
        assert !g.passable(leftBottle) && !g.passable(rightBottle);
        assert !g.passable(g.tile(0, 2)) && !g.passable(g.tile(8, 5));
        assert Pilot.manualPath(g, leftBottle).isEmpty() && Pilot.manualPath(g, rightBottle).isEmpty();
        assert Pilot.manualPath(g, g.tile(1, 1)).isEmpty(); // No immediate turn at the back edge.
        assert Pilot.manualPath(g, forward).equals(Arrays.asList(g.tile(2, 2), forward));
        assert Pilot.boardPath(g, new ArrayList<>(List.of(forward))).equals(List.of(forward));
        assert Pilot.boardPath(g, new ArrayList<>(List.of(leftBottle))).isEmpty();
        // A single 10 cm white cell across leaves exactly 5 cm on each side.
        Grid narrow = new Grid();
        for (int i = 0; i <= 4; i++) narrow.evidence[narrow.cellAt(i*100, 0)] = -8;
        narrow.heading = 90;
        int end = narrow.cellAt(400, 0);
        assert Pilot.boardPath(narrow, new ArrayList<>(List.of(end))).equals(List.of(end));
        narrow.y = 1;
        assert Pilot.boardPath(narrow, new ArrayList<>(List.of(end))).isEmpty();
        narrow.y = 0;
        narrow.evidence[narrow.cellAt(200, 0)] = 8;
        assert Pilot.boardPath(narrow, new ArrayList<>(List.of(end))).isEmpty();
        for (int i = 0; i <= 4; i++) narrow.evidence[narrow.cellAt(i*100, 100)] = -8;
        List<Integer> detour = Pilot.boardPath(narrow, new ArrayList<>(List.of(end)));
        assert detour.size() > 1 && detour.get(detour.size()-1) == end;
        int via = narrow.cellAt(0, 100);
        assert Pilot.boardPath(narrow, new ArrayList<>(List.of(via, end))).get(0) == via;
        assert Pilot.boardPath(narrow, new ArrayList<>(List.of(narrow.cellAt(0, 0)))).size() == 1;
        List<Integer> around = Pilot.manualPath(g, g.tile(7, 4));
        assert !around.isEmpty() && around.get(around.size() - 1) == g.tile(7, 4);
        assert around.stream().allMatch(g::passable);
        Frame initial = frame(1300, 500, 90, 1, 2200, 1100, 1100);
        g.accept(initial);
        assert g.cellAt(g.x, g.y) == start && Math.abs(g.heading) < 1e-9;
        assert g.waypoint(forward).equals("G 1225 1100");
        Pilot p = new Pilot();
        p.goals.add(forward);
        p.start(Pilot.Mode.ROUTE, g, 2);
        assert p.step(g, initial, 3) == 'F' && p.wireCommand(g, 'F').equals("G 1225 800");
        initial.rays[0].mm = 200;
        assert p.step(g, initial, 4) == 'S';
        assert g.evidence[leftBottle] == 8 && g.evidence[rightBottle] == 8;
        Grid restarted = g.restarted();
        assert restarted.cellAt(0, 0) == start && restarted.temporaryBlock == -1;
        assert restarted.evidence[leftBottle] == 8 && restarted.evidence[rightBottle] == 8;
    }

    public static void main(String[] args) throws Exception {
        if (args.length > 0) {
            serve(args[0]);
            return;
        }
        headingCorrections();
        mapping();
        revisitOppositeBoundaries();
        parkedNearStopScan();
        closeWallAtStop();
        stationaryCorridor();
        singleStationNearCells();
        fineGridMigrationAndJitter();
        configurablePatrolMap();
        stableWallAndTraversedCell();
        assert Frame.continuesUptime(13500, 15560, 2000);
        assert Frame.continuesUptime(0xffffff00L, 244, 500);
        assert !Frame.continuesUptime(13500, 560, 2000);
        assert !Frame.continuesUptime(-1, 560, 2000);
        paths();
        manualMapping();
        boardRouteGeometry();
        lockedSurvey();
        boardRouteRecovery();
        obstacleRetreat();
        narrowCorridor();
        exploreEchoRecovery();
        straightEchoRecovery();
        shortObservedFrontier();
        nearStopExploration();
        exploreImuRecovery();
        visualMapping();
        supplementVisualMap();
        validateDepthAgainstGround();
        alignDepthToGround();
        peripheralFrames();
        System.out.println("Android mapping, landmark correction and replanning passed");
    }
}
