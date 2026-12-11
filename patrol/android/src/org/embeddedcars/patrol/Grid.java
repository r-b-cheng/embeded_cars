package org.embeddedcars.patrol;

import static org.embeddedcars.patrol.MapRules.Option.*;

import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;

/** World x = initial forward, y = initial left, all distances in mm. */
final class Grid {
    static final int N = 403, CELL = 100;
    static final int REFERENCE_N = 201, REFERENCE_CELL = 200;
    final int size, mid;
    static final byte VISUAL_PREVIEW = 1;
    final byte[] evidence;
    private final byte[] contrarySign;
    private final float[] contraryX, contraryY;
    final boolean[] visited;
    MapRules rules = MapRules.DEFAULT;
    // A sparse record of endpoint witnesses. Only independent vehicle positions corroborate a block.
    static final class Witness {
        final int x, y;
        Witness(int x,int y) { this.x=x; this.y=y; }
    }
    private static final Witness CORROBORATED = new Witness(0,0);
    final HashMap<Integer,Witness> obstacleViews = new HashMap<>();
    private final SonarWalls.Hit[] seriesStart = new SonarWalls.Hit[3];
    private final int[] seriesLength = new int[3];
    private final int[] endpointCells = {-1,-1,-1};
    private final int[] liveCloseCells = {-1,-1,-1};
    final SonarWalls.Hit[] nearReturns = new SonarWalls.Hit[3];
    private int previousCarCell = -1;
    final long[] seen = {-1, -1, -1};
    private final long[] acceptedStamp = {-1,-1,-1};
    private boolean alignedAtStop;
    private long stopSince=-1;
    private final long[] matched = {-1, -1, -1};
    double x, y, heading, dx, dy, rotation;
    String fix = "轮速推算";
    private double keyX, keyY;
    private boolean anchored;
    private final HeadingCorrection yawFilter = new HeadingCorrection();
    int wheelYawUpdates, wallYawUpdates, manualAlignments;
    private long discardRaysThrough = -1;
    private long previousFrameMs = -1;
    private final SonarWalls walls = new SonarWalls(this);
    boolean visionReference, lockedSurvey;
    final int cellMm, centerX, centerY;
    final int manualRows, manualColumns, startRow, startColumn;
    private final boolean[] manualBlocks;

    Grid() {
        this(N, CELL, 0, 0, 0, 0, 0, 0, null);
    }

    Grid(int cellMm, int rows, int columns, int startRow, int startColumn,
            int forwardOffset, int rightOffset, boolean[] blocks) {
        this(REFERENCE_N,cellMm,rows,columns,startRow,startColumn,forwardOffset,rightOffset,blocks);
    }

    static Grid referenceGrid() {
        return new Grid(REFERENCE_CELL,0,0,0,0,0,0,null);
    }

    private Grid(int size,int cellMm,int rows,int columns,int startRow,int startColumn,
                 int forwardOffset,int rightOffset,boolean[] blocks) {
        this.size=size;
        mid=size/2;
        evidence=new byte[size*size];
        contrarySign=new byte[evidence.length];
        contraryX=new float[evidence.length];
        contraryY=new float[evidence.length];
        visited=new boolean[evidence.length];
        this.cellMm = cellMm;
        manualRows = rows;
        manualColumns = columns;
        this.startRow = startRow;
        this.startColumn = startColumn;
        centerX = -forwardOffset;
        centerY = rightOffset;
        manualBlocks = blocks;
        if (manual()) {
            for (int row = 1; row <= rows; row++)
                for (int col = 1; col <= columns; col++)
                    evidence[tile(row, col)] = blocks[(row - 1) * columns + col - 1] ? (byte)8 : (byte)-8;
            fix = "手动地图 · 里程定位";
        }
    }

    boolean occupied(int id) { return evidence[id]>=(fixed() ? 2 : rules.get(BLOCK)); }
    boolean free(int id) { return evidence[id]<=(fixed() ? -1 : -rules.get(FREE)); }

    boolean manual() { return manualBlocks != null; }
    boolean fixed() { return manual() || visionReference || lockedSurvey; }
    boolean hasAnchor() { return anchored; }

    byte[] snapshotCells() {
        byte[] cells = new byte[evidence.length];
        for (int i = 0; i < cells.length; i++) {
            if (occupied(i)) cells[i] = 8;
            else if (free(i)) cells[i] = -8;
        }
        return cells;
    }

    void lockSurvey() {
        lockedSurvey = true;
        fix = "已锁定地图 · 里程定位";
        Arrays.fill(nearReturns, null);
    }

    Grid restarted() {
        Grid next = new Grid(size,cellMm, manualRows, manualColumns, startRow, startColumn,
            -centerX, centerY, manualBlocks);
        next.rules=rules;
        if (!manual()) {
            System.arraycopy(evidence, 0, next.evidence, 0, evidence.length);
            next.obstacleViews.putAll(obstacleViews);
            next.visionReference = visionReference;
            if (lockedSurvey) next.lockSurvey();
            if (visionReference) next.fix = "视觉地图 · 里程定位";
        }
        return next;
    }

    // Optional trailer on patrol maps. Earlier maps have no per-cell witness history.
    static void writeWitnesses(DataOutputStream out, Map<Integer,Witness> views) throws IOException {
        out.writeByte(1);
        out.writeInt(views.size());
        for (Map.Entry<Integer,Witness> entry : views.entrySet()) {
            out.writeInt(entry.getKey());
            Witness w=entry.getValue();
            out.writeBoolean(w==CORROBORATED);
            if (w!=CORROBORATED) { out.writeInt(w.x); out.writeInt(w.y); }
        }
    }
    void readWitnesses(DataInputStream in) throws IOException {
        int version=in.read();
        if (version<0) return;
        if (version!=1) throw new IOException("Unknown sonar witness format");
        int count=in.readInt();
        if (count<0 || count>evidence.length) throw new IOException("Invalid obstacle count");
        for (int n=0;n<count;n++) {
            int id=in.readInt();
            if (id<0 || id>=evidence.length) throw new IOException("Invalid obstacle cell");
            obstacleViews.put(id,in.readBoolean() ? CORROBORATED : new Witness(in.readInt(),in.readInt()));
        }
    }

    // 20 cm maps are centred on multiples of 200 mm. Shifting the new lattice
    // half a fine tile places four 10 cm tile centres exactly inside each old tile.
    private Grid refinePatrol() {
        Grid fine=new Grid(N,CELL,0,0,0,0,50,-50,null);
        fine.x=x; fine.y=y; fine.heading=heading;
        for(int id=0;id<evidence.length;id++) {
            Witness witness=obstacleViews.get(id);
            if(evidence[id]==0 && witness==null) continue;
            int first=fine.cellAt(worldX(id)-50,worldY(id)-50);
            for(int a=0;a<2;a++) for(int b=0;b<2;b++) {
                int child=first+a*fine.size+b;
                fine.evidence[child]=evidence[id];
                if(witness!=null) fine.obstacleViews.put(child,witness);
            }
        }
        return fine;
    }

    static Grid patrol(MapRules rules) {
        int mm=rules.cellMm();
        int width=mm==50 ? N*2 : mm==100 ? N : REFERENCE_N;
        Grid grid=new Grid(width,mm,0,0,0,0,0,0,null);
        grid.rules=rules;
        return grid;
    }

    Grid configured(MapRules next) {
        if (fixed()) return this;
        Grid grid=this;
        while (grid.cellMm!=next.cellMm()) grid=grid.resizeStep(grid.cellMm>next.cellMm());
        grid.rules=next;
        for(int i=0;i<grid.evidence.length;i++) grid.evidence[i]=grid.limitScore(grid.evidence[i]);
        // Past map scores remain valid. Pending votes were collected under the old policy.
        Arrays.fill(grid.contrarySign,(byte)0);
        Arrays.fill(grid.seriesLength,0);
        Arrays.fill(grid.liveCloseCells,-1);
        Arrays.fill(grid.endpointCells,-1);
        Arrays.fill(grid.nearReturns,null);
        return grid;
    }

    private Grid resizeStep(boolean finer) {
        // The 0.54 migration placed a padding row and column before the first old tile.
        int start=(!finer && size==N && centerX==-50 && centerY==-50) ? -1 : 0;
        int width=finer ? size*2 : (size-start+1)/2;
        int mm=finer ? cellMm/2 : cellMm*2;
        int shift=(mm-cellMm)/2+start*cellMm;
        int cx=worldX(0)+shift+(width/2)*mm;
        int cy=worldY(0)+shift+(width/2)*mm;
        Grid result=new Grid(width,mm,0,0,0,0,-cx,cy,null);
        result.x=x; result.y=y; result.heading=heading; result.rotation=rotation;
        result.dx=dx; result.dy=dy; result.keyX=keyX; result.keyY=keyY;
        result.anchored=anchored; result.fix=fix;
        System.arraycopy(seen,0,result.seen,0,seen.length);
        System.arraycopy(matched,0,result.matched,0,matched.length);
        if (previousCarCell>=0) result.previousCarCell=result.cellAt(x,y);
        if (temporaryBlock>=0) result.temporaryBlock=result.cellAt(worldX(temporaryBlock),worldY(temporaryBlock));
        for(int id=0;id<result.evidence.length;id++) {
            int row=id/width,col=id%width;
            if (finer) {
                int parent=(row/2)*size+col/2;
                result.evidence[id]=evidence[parent];
                Witness w=obstacleViews.get(parent);
                if(w!=null) result.obstacleViews.put(id,w);
            } else {
                // Preserve obstacles, and only keep a coarse tile free if every child is free.
                int best=Byte.MIN_VALUE;
                Witness w=null;
                for(int a=start+row*2;a<start+row*2+2;a++) for(int b=start+col*2;b<start+col*2+2;b++) {
                    if(a<0 || b<0 || a>=size || b>=size) { best=Math.max(best,0); continue; }
                    int child=a*size+b;
                    best=Math.max(best,evidence[child]);
                    Witness candidate=obstacleViews.get(child);
                    if(candidate!=null && (w==null || candidate==CORROBORATED)) w=candidate;
                }
                result.evidence[id]=(byte)best;
                if(w!=null) result.obstacleViews.put(id,w);
            }
        }
        for(int id=0;id<visited.length;id++) if(visited[id])
            result.visited[result.cellAt(worldX(id),worldY(id))]=true;
        walls.copyReferencesTo(result.walls);
        return result;
    }

    private static final int PATROL_FILE=-55;

    static void writeSaved(DataOutputStream out,double x,double y,double heading,byte[] cells,
                           Map<Integer,Witness> views,int cx,int cy,int mm) throws IOException {
        int width=(int)Math.sqrt(cells.length);
        if(cells.length!=width*width) throw new IOException("Map grid size mismatch");
        if(views==null) {
            if(width!=REFERENCE_N || mm!=REFERENCE_CELL) throw new IOException("Invalid reference map");
            out.writeInt(REFERENCE_N);
        } else {
            validatePatrolSize(width,mm,cx,cy);
            out.writeInt(PATROL_FILE);
            out.writeInt(width); out.writeInt(mm); out.writeInt(cx); out.writeInt(cy);
        }
        out.writeDouble(x); out.writeDouble(y); out.writeDouble(heading);
        out.write(cells);
        if (views!=null) writeWitnesses(out,views);
    }

    private static void validatePatrolSize(int width,int mm,int cx,int cy) throws IOException {
        if ((mm!=50 && mm!=100 && mm!=200) || width<1 ||
            (long)width*mm<40200 || (long)width*mm>40400 ||
            Math.abs((long)cx)>400 || Math.abs((long)cy)>400)
            throw new IOException("Invalid patrol grid geometry");
    }

    static Grid readSaved(DataInputStream in,boolean vision) throws IOException {
        int format=in.readInt();
        Grid grid;
        if(format==REFERENCE_N) grid=referenceGrid();
        else if(!vision && (format==N || format==PATROL_FILE)) {
            int width=format==N ? N : in.readInt();
            int mm=format==N ? CELL : in.readInt();
            int cx=in.readInt(),cy=in.readInt();
            validatePatrolSize(width,mm,cx,cy);
            grid=new Grid(width,mm,0,0,0,0,-cx,cy,null);
        } else throw new IOException("Map grid size mismatch");
        grid.x=in.readDouble(); grid.y=in.readDouble(); grid.heading=in.readDouble();
        in.readFully(grid.evidence);
        grid.readWitnesses(in);
        return format==REFERENCE_N && !vision ? grid.refinePatrol() : grid;
    }

    int tile(int row,int col) { return (mid+row-startRow)*size+mid+startColumn-col; }
    int rowOf(int id) { return id/size-mid+startRow; }
    int columnOf(int id) { return mid+startColumn-id%size; }

    static int cell(double x,double y) { return index(N,x/CELL,y/CELL); }
    static int referenceCell(double x,double y) { return index(REFERENCE_N,x/REFERENCE_CELL,y/REFERENCE_CELL); }
    private static int index(int size,double x,double y) {
        int a=size/2+(int)Math.round(x), b=size/2+(int)Math.round(y);
        return a<0 || b<0 || a>=size || b>=size ? -1 : a*size+b;
    }
    int cellAt(double x,double y) { return index(size,(x-centerX)/cellMm,(y-centerY)/cellMm); }
    int worldX(int id) { return centerX+(id/size-mid)*cellMm; }
    int worldY(int id) { return centerY+(id%size-mid)*cellMm; }
    static double wrap(double d) {
        return Math.IEEEremainder(d, 360);
    }

    double tx(double a, double b) {
        return dx + a * Math.cos(rotation) - b * Math.sin(rotation);
    }
    double ty(double a, double b) {
        return dy + a * Math.sin(rotation) + b * Math.cos(rotation);
    }

    String waypoint(int cell) {
        double a = worldX(cell) - dx, b = worldY(cell) - dy;
        return "G " + Math.round(a * Math.cos(rotation) + b * Math.sin(rotation)) + " "
            + Math.round(-a * Math.sin(rotation) + b * Math.cos(rotation));
    }

    double[] mapPose(Frame f) {
        return new double[]{tx(f.x,f.y)/1000,ty(f.x,f.y)/1000,
            Math.toRadians(wrap(f.headingDegrees()+Math.toDegrees(rotation)))};
    }
    private void rotateAt(Frame f,double degrees) {
        double currentX=tx(f.x,f.y),currentY=ty(f.x,f.y);
        rotation=Math.IEEEremainder(rotation+Math.toRadians(degrees),2*Math.PI);
        dx+=currentX-tx(f.x,f.y);
        dy+=currentY-ty(f.x,f.y);
        heading=wrap(f.headingDegrees()+Math.toDegrees(rotation));
    }
    boolean containsWorld(double px,double py) {
        if(!Double.isFinite(px)||!Double.isFinite(py) ||
            Math.abs(px-centerX)>=(mid+.5)*cellMm || Math.abs(py-centerY)>=(mid+.5)*cellMm)return false;
        if(!manual())return true;
        int id=cellAt(px,py), row=rowOf(id), col=columnOf(id);
        return row>=1 && row<=manualRows && col>=1 && col<=manualColumns;
    }
    void align(Frame f,double degrees,double mapX,double mapY) {
        if (!anchored || !f.parked() || !f.imuFresh() || !Double.isFinite(degrees) ||
            !containsWorld(mapX,mapY))
            throw new IllegalArgumentException("需要有效地图坐标、停车和新鲜的 IMU 数据");
        rotateAt(f,wrap(degrees-heading));
        dx+=mapX-tx(f.x,f.y); dy+=mapY-ty(f.x,f.y);
        x=mapX;y=mapY;keyX=x;keyY=y;
        discardRaysThrough=f.boardMs;
        yawFilter.reset(); walls.discardPending();
        fix="已人工校正";manualAlignments++;
    }
    boolean usableEcho(Frame f,Frame.Ray r) {
        return discardRaysThrough<0 || (int)(r.stamp-discardRaysThrough)>0;
    }

    void accept(Frame f) { accept(f, true); }
    // The 5 cm local mapper owns sonar evidence during a bounded task.
    void accept(Frame f, boolean mapping) { accept(f, mapping, false); }

    void accept(Frame f, boolean mapping, boolean mapNearStop) {
        accept(f,mapping,mapNearStop,true);
    }

    void accept(Frame f, boolean mapping, boolean mapNearStop, boolean correctHeading) {
        if (!anchored) {
            rotation = Math.toRadians(-f.headingDegrees());
            dx = -tx(f.x, f.y);
            dy = -ty(f.x, f.y);
            anchored = true;
        }
        if (previousFrameMs>=0 && ((f.boardMs-previousFrameMs)&0xffffffffL)>1500) yawFilter.reset();
        previousFrameMs=f.boardMs;
        if(discardRaysThrough>=0 && ((f.boardMs-discardRaysThrough)&0xffffffffL)>2000)discardRaysThrough=-1;
        if(correctHeading && f.full && f.imuFresh()){
            double change=yawFilter.wheels(f);
            if(change!=0){rotateAt(f,change);wheelYawUpdates++;}
            // Reject fast turns, stale samples and oblique returns. Learn references
            // below from admitted echoes only, after querying the old map.
            if(!fixed() && f.sonarEnabled && f.servoMode==0 && Math.abs(f.imu[5])<15*131){
                for(int i=0;i<3;i++){
                    Frame.Ray r=f.rays[i];
                    if(r==null || !usableEcho(f,r) || (int)(f.boardMs-r.stamp)<-10 || (int)(f.boardMs-r.stamp)>1000 ||
                        r.mm<180 || r.mm>2000 || Math.abs(wrap(r.angle-f.bearing[i]-f.headingDegrees()))>6){
                        if(r!=null)yawFilter.wall(i,r.stamp,null,null);
                        continue;
                    }
                    SonarWalls.Hit hit=new SonarWalls.Hit(tx(r.x,r.y),ty(r.x,r.y),Math.toRadians(r.angle)+rotation,r.mm);
                    double angle=yawFilter.wall(i,r.stamp,hit,walls.landmark(hit));
                    if(angle!=0){rotateAt(f,angle);wallYawUpdates++;yawFilter.reset();break;}
                }
            } else yawFilter.resetWalls();
        }else yawFilter.reset();
        heading = wrap(f.headingDegrees() + Math.toDegrees(rotation));
        x = tx(f.x, f.y);
        y = ty(f.x, f.y);
        boolean stopped=f.parked() || (f.state==2 && f.pwmL==0 && f.pwmR==0);
        boolean stationaryScan=mapping && !fixed() && f.full && stopped &&
            f.sonarEnabled && f.servoMode==0 && f.centerSpeed==0 && f.leftRpm10==0 && f.rightRpm10==0;
        if (stationaryScan && stopSince<0) stopSince=f.boardMs;
        if (!stationaryScan) {
            stopSince=-1;
            alignedAtStop=false;
            Arrays.fill(seriesLength,0);
            Arrays.fill(liveCloseCells,-1);
            Arrays.fill(endpointCells,-1);
        }
        if (!mapping) {
            Arrays.fill(acceptedStamp,-1);
            Arrays.fill(nearReturns, null);
            markCarCell();
            for (int i=0;i<3;i++) { seen[i]=f.rays[i].stamp; matched[i]=f.rays[i].stamp; }
            return;
        }
        // Near-stop telemetry also carries normal timestamped automatic scans, including at an obstacle stop.
        boolean scanning = f.sonarEnabled && f.servoMode == 0;
        if (fixed() || (f.sonarStopOnly && !mapNearStop && !scanning)) {
            Arrays.fill(acceptedStamp,-1);
            Arrays.fill(nearReturns, null);
            markCarCell();
            if (visionReference) fix = "视觉地图 · 里程定位";
            else if (!manual() && !lockedSurvey) fix = "轮速推算";
            return;
        }
        boolean complete = true;
        for (int i = 0; i < 3; i++)
            if (f.rays[i].stamp == matched[i])
                complete = false;
        SonarWalls.Hit[] hits = new SonarWalls.Hit[3];
        boolean[] stablePass = new boolean[3];
        int[] prefixLength = new int[3];
        for(int i=0;i<hits.length;i++){
            Frame.Ray r=f.rays[i];
            if (r.mm<20 || r.mm>4000 ||
                (f.full && Integer.compareUnsigned((int)(f.boardMs-r.stamp+10),1510)>0)) {
                nearReturns[i]=null;
                seriesLength[i]=0;
                liveCloseCells[i]=-1;
                endpointCells[i]=-1;
                continue;
            }
            if(r.stamp==seen[i])continue;
            long interval=(r.stamp-seen[i]) & 0xffffffffL;
            seen[i]=r.stamp;
            acceptedStamp[i]=-1;
            nearReturns[i]=null;
            liveCloseCells[i]=-1;
            if (!usableEcho(f,r)) continue;
            SonarWalls.Hit h=new SonarWalls.Hit(tx(r.x,r.y),ty(r.x,r.y),Math.toRadians(r.angle)+rotation,r.mm);
            int previous=endpointCells[i];
            int endpoint=endpointFor(h,stationaryScan && interval<=1500 ? previous : -1);
            if (stationaryScan) stablePass[i]=repeatScan(i,h,interval,previous!=endpoint);
            SonarWalls.Treatment treatment=walls.classify(h,stablePass[i]);
            if (treatment==SonarWalls.Treatment.HIT) {
                acceptedStamp[i]=r.stamp;
                hits[i]=h;
                endpointCells[i]=endpoint;
                if (stablePass[i] && h.range<=rules.get(SINGLE)) liveCloseCells[i]=endpoint;
            } else if(treatment==SonarWalls.Treatment.FREE_PREFIX) {
                prefixLength[i]=Math.min(r.mm-200,1000);
            } else if (stablePass[i]) {
                // A disputed distant wall cannot invalidate the verified close prefix.
                prefixLength[i]=rules.get(SINGLE);
            }
        }
        double beforeX=dx, beforeY=dy;
        boolean moved=complete && Math.hypot(x-keyX,y-keyY)>=180;
        boolean checkStop=stationaryScan && !alignedAtStop &&
            (hits[0]!=null || hits[1]!=null || hits[2]!=null || stablePass[0] || stablePass[1] || stablePass[2]);
        int pending=0;
        if (moved || checkStop) {
            // A complete servo sweep arrives in several telemetry packets. The last
            // packet alone often contains only one new hit.
            SonarWalls.Hit[] sweep=new SonarWalls.Hit[3];
            for(int i=0;i<sweep.length;i++) {
                Frame.Ray ray=f.rays[i];
                if ((ray.stamp!=acceptedStamp[i] && !(checkStop && seriesLength[i]>0)) || ray.mm<20 || ray.mm>4000 ||
                    (f.full && Integer.compareUnsigned((int)(f.boardMs-ray.stamp+10),1510)>0)) continue;
                sweep[i]=new SonarWalls.Hit(tx(ray.x,ray.y),ty(ray.x,ray.y),
                    Math.toRadians(ray.angle)+rotation,ray.mm);
            }
            if (checkStop) pending=alignRevisit(f,sweep);
            if (moved && !alignedAtStop && pending==0) {
                for(int i=0;i<sweep.length;i++) if(f.rays[i].stamp!=acceptedStamp[i]) sweep[i]=null;
                correct(sweep);
            }
            x=tx(f.x,f.y); y=ty(f.x,f.y);
            if (moved || alignedAtStop) { keyX=x; keyY=y; }
        }
        if(complete)for(int i=0;i<3;i++)matched[i]=f.rays[i].stamp;
        for(int i=0;i<hits.length;i++){
            Frame.Ray r=f.rays[i];
            double a=Math.toRadians(r.angle)+rotation;
            if (prefixLength[i]>0)
                clearRay(tx(r.x,r.y),ty(r.x,r.y),Math.cos(a),Math.sin(a),prefixLength[i],-1,true,
                    stablePass[i],-rules.passWeight(r.mm));
            if(hits[i]==null)continue;
            SonarWalls.Hit h=hits[i];
            if(dx!=beforeX || dy!=beforeY)
                h=new SonarWalls.Hit(tx(r.x,r.y),ty(r.x,r.y),a,r.mm);
            if ((pending & (1<<i))!=0) continue;
            int endpoint=endpointFor(h,endpointCells[i]);
            endpointCells[i]=endpoint;
            if (liveCloseCells[i]>=0) liveCloseCells[i]=endpoint;
            ray(h.ox,h.oy,a,r.mm,stablePass[i],endpoint);
            if (r.mm<=rules.get(SINGLE) && cellAt(h.x,h.y)==cellAt(x,y))
                nearReturns[i]=h;
            walls.observe(h);
        }
        markCarCell();
    }

    private int endpointFor(SonarWalls.Hit hit,int previous) {
        if (rules.get(EDGE)==0) return cellAt(hit.x,hit.y);
        double limit=cellMm/2.0+rules.get(EDGE);
        if (previous>=0 && Math.abs(hit.x-worldX(previous))<=limit &&
            Math.abs(hit.y-worldY(previous))<=limit) return previous;
        return cellAt(hit.x,hit.y);
    }

    private boolean repeatScan(int sector,SonarWalls.Hit hit,long interval,boolean changedTile) {
        SonarWalls.Hit start=seriesStart[sector];
        if (seriesLength[sector]==0 || interval>1500 || Math.hypot(hit.ox-start.ox,hit.oy-start.oy)>20 ||
            Math.abs(hit.range-start.range)>rules.get(SPREAD) || hit.c*start.c+hit.s*start.s<Math.cos(Math.toRadians(3)) ||
            (hit.range<=rules.get(SINGLE))!=(start.range<=rules.get(SINGLE)) ||
            (hit.range<=rules.get(SINGLE) && changedTile)) {
            seriesStart[sector]=hit;
            seriesLength[sector]=0;
        }
        seriesLength[sector]=Math.min(Math.max(3,rules.get(COUNT)),seriesLength[sector]+1);
        return seriesLength[sector]>=rules.get(COUNT);
    }

    boolean closeCell(int id,double ox,double oy) {
        return id>=0 && Math.hypot(worldX(id)-ox,worldY(id)-oy)<=rules.get(SINGLE);
    }

    private void markCarCell() {
        if (fixed()) return;
        int here = cellAt(x, y);
        if (here == previousCarCell) return;
        previousCarCell = here;
        if (here < 0) return;
        visited[here] = true;
        walls.clearTraversedTile(here);
        obstacleViews.remove(here);
        // Traversal supplies one weak free observation. Sonar may already have stronger evidence.
        evidence[here] = limitScore(Math.min(evidence[here], -rules.get(BODY)));
        contrarySign[here] = 0;
    }

    private void noteHit(int id,double ox,double oy) {
        Witness w=obstacleViews.get(id);
        if (w==null) obstacleViews.put(id,new Witness((int)Math.round(ox),(int)Math.round(oy)));
        else if (w!=CORROBORATED && Math.hypot(w.x-ox,w.y-oy)>=rules.get(BASELINE))
            obstacleViews.put(id,CORROBORATED);
    }

    private byte limitScore(int score) {
        return (byte)Math.max(-rules.get(FREE_CAP),Math.min(rules.get(BLOCK_CAP),score));
    }

    private void vote(int id, int change, double ox, double oy, boolean singleStationVote) {
        int old = evidence[id];
        boolean conflicts = !singleStationVote && ((change<0 && old>=rules.get(BLOCK)) || (change>0 && old<=-rules.get(FREE)));
        if (change>0) noteHit(id,ox,oy);
        if (conflicts) {
            byte sign = (byte)Integer.signum(change);
            boolean first = contrarySign[id] != sign;
            if (!first && Math.hypot(ox - contraryX[id], oy - contraryY[id]) < rules.get(BASELINE)) return;
            contrarySign[id] = sign;
            contraryX[id] = (float)ox;
            contraryY[id] = (float)oy;
            if (first) return;
        } else {
            contrarySign[id] = 0;
        }
        evidence[id] = limitScore(old+change);
        if (change<0 && evidence[id]<=0) obstacleViews.remove(id);
    }

    void confirmedObstacle(Frame.Ray r) {
        if (fixed()) return;
        double a = Math.toRadians(r.angle) + rotation;
        int hit = cellAt(tx(r.x, r.y) + r.mm * Math.cos(a), ty(r.x, r.y) + r.mm * Math.sin(a));
        if (hit >= 0 && hit != cellAt(x,y) && evidence[hit] < rules.get(DETOUR))
            vote(hit, rules.get(DETOUR), tx(r.x,r.y), ty(r.x,r.y), false);
    }

    boolean clearTurn(int radius) {
        return clearFootprint(x, y, radius);
    }

    boolean clearFootprint(double x, double y, int radius) {
        return clearFootprint(x, y, radius, false);
    }

    private boolean clearFootprint(double x, double y, int radius, boolean boardRoute) {
        int rings = (int)Math.ceil(radius / (double)cellMm + 0.5);
        int here = cellAt(x, y);
        if (here < 0) return false;
        for (int a = -rings; a <= rings; a++)
            for (int b = -rings; b <= rings; b++) {
                double cx = worldX(here) + a * cellMm, cy = worldY(here) + b * cellMm;
                double dx = Math.max(0, Math.abs(x - cx) - cellMm / 2.0);
                double dy = Math.max(0, Math.abs(y - cy) - cellMm / 2.0);
                if (Math.hypot(dx, dy) >= radius) continue;
                int id = cellAt(cx, cy);
                if (boardRoute ? !boardFree(id) : id < 0 || occupied(id) || (fixed() && !free(id))
                    || (manual() && id == temporaryBlock)) return false;
            }
        return true;
    }

    boolean boardFree(int id) {
        return id >= 0 && id < evidence.length && id != temporaryBlock && free(id);
    }

    private static final int BOARD_CLEARANCE_MM = 50;

    boolean clearBoardPoint(double x, double y) {
        return clearFootprint(x, y, BOARD_CLEARANCE_MM, true);
    }

    // Exact swept disk for a board route. Its two ends are disks; the middle is
    // a rectangle aligned with the segment. A cell touching the margin is allowed.
    boolean clearBoardLeg(double x, double y, int target) {
        return boardFree(target) && clearBoardSegment(x, y, worldX(target), worldY(target));
    }

    boolean clearBoardSegment(double x, double y, double tx, double ty) {
        final int radius = BOARD_CLEARANCE_MM;
        if (!clearBoardPoint(x, y) || !clearBoardPoint(tx, ty)) return false;
        double length = Math.hypot(tx - x, ty - y);
        if (length == 0) return true;
        double ux = (tx - x) / length, uy = (ty - y) / length;
        double mx = (x + tx) / 2, my = (y + ty) / 2;
        double half = cellMm / 2.0;
        double spanX = Math.abs(tx - x) / 2 + radius * Math.abs(uy) + half;
        double spanY = Math.abs(ty - y) / 2 + radius * Math.abs(ux) + half;
        double projectedHalf = half * (Math.abs(ux) + Math.abs(uy));
        // Bounds on the map axes, then overlap on the two segment axes.
        int firstRow = Math.max(0, mid + (int)Math.floor((mx - spanX - centerX) / cellMm) + 1);
        int lastRow = Math.min(size - 1, mid + (int)Math.ceil((mx + spanX - centerX) / cellMm) - 1);
        int firstCol = Math.max(0, mid + (int)Math.floor((my - spanY - centerY) / cellMm) + 1);
        int lastCol = Math.min(size - 1, mid + (int)Math.ceil((my + spanY - centerY) / cellMm) - 1);
        for (int row = firstRow; row <= lastRow; row++) {
            for (int col = firstCol; col <= lastCol; col++) {
                int id = row * size + col;
                if (boardFree(id)) continue;
                double dx = worldX(id) - mx, dy = worldY(id) - my;
                if (Math.abs(dx * ux + dy * uy) < length / 2 + projectedHalf &&
                    Math.abs(dy * ux - dx * uy) < radius + projectedHalf) return false;
            }
        }
        return true;
    }

    boolean clearApproach(int destination) {
        double dx = worldX(destination) - x, dy = worldY(destination) - y;
        int origin = cellAt(x, y), samples = Math.max(1, (int)Math.ceil(Math.hypot(dx, dy) / (cellMm / 4.0)));
        for (int i = 1; i <= samples; i++) {
            int sample = cellAt(x + dx * i / samples, y + dy * i / samples);
            if (sample != origin && (sample < 0 || !clear(sample))) return false;
        }
        return true;
    }

    void ray(double ox,double oy,double a,int mm) {
        if (fixed()) return;
        ray(ox,oy,a,mm,false,cellAt(ox+mm*Math.cos(a),oy+mm*Math.sin(a)));
    }

    private void ray(double ox,double oy,double a,int mm,boolean stablePass,int hit) {
        double c = Math.cos(a), s = Math.sin(a);
        clearRay(ox,oy,c,s,mm,hit,false,stablePass,-rules.passWeight(mm));
        if (hit >= 0 && hit != cellAt(x,y))
            vote(hit, rules.hitWeight(mm), ox, oy, stablePass && mm<=rules.get(SINGLE));
    }

    private void clearRay(double ox,double oy,double c,double s,int mm,int hit,boolean provisional,boolean stablePass,int weight) {
        int last=-1;
        for(int d=0;d<mm;d+=cellMm/3){
            int id=cellAt(ox+c*d,oy+s*d);
            if(id<0 || id==last || id==hit)continue;
            // An oblique pass through part of a coarse tile cannot erase a fresh close endpoint there.
            if (id==liveCloseCells[0] || id==liveCloseCells[1] || id==liveCloseCells[2]) continue;
            boolean local=stablePass && closeCell(id,ox,oy);
            if(provisional && evidence[id]>0 && !local)break;
            boolean suspectPass=stablePass && !provisional && mm<=rules.get(MapRules.Option.MID) &&
                obstacleViews.get(id)!=CORROBORATED;
            vote(id, weight, ox, oy, local || suspectPass);
            last=id;
        }
    }

    // Two different bearings must independently imply the same translation normal
    // to established, finite walls. One flat wall cannot constrain along-wall drift.
    private int alignRevisit(Frame f,SonarWalls.Hit[] sweep) {
        SonarWalls.Segment[] refs=new SonarWalls.Segment[3];
        for(int i=0;i<refs.length;i++) {
            Frame.Ray ray=f.rays[i];
            if (sweep[i]==null || seriesLength[i]==0 || Math.hypot(ray.x-f.x,ray.y-f.y)>20 ||
                Math.abs(wrap(ray.angle-f.bearing[i]-f.angle))>3) continue;
            refs[i]=walls.landmark(sweep[i],true);
        }
        double bestAgreement=30, shiftX=0, shiftY=0;
        int pending=0;
        for(int i=0;i<refs.length;i++) for(int j=i+1;j<refs.length;j++) {
            SonarWalls.Segment a=refs[i], b=refs[j];
            if (a==null || b==null || Math.abs(wrap(f.rays[i].angle-f.rays[j].angle))<20 ||
                Math.hypot(sweep[i].x-sweep[j].x,sweep[i].y-sweep[j].y)<100) continue;
            double dot=a.tx*b.tx+a.ty*b.ty;
            if (Math.abs(dot)<.98) continue;
            double ea=a.residual(sweep[i]), eb=b.residual(sweep[j])*Math.signum(dot);
            double agreement=Math.abs(ea-eb), error=(ea+eb)/2;
            if (agreement>=bestAgreement || Math.abs(error)<25) continue;
            if (seriesLength[i]<3 || seriesLength[j]<3) {
                if (((f.boardMs-stopSince)&0xffffffffL)<2200) pending|=(1<<i)|(1<<j);
                continue;
            }
            bestAgreement=agreement;
            shiftX=error*a.ty; shiftY=-error*a.tx;
        }
        if (bestAgreement==30) return pending;
        dx+=shiftX; dy+=shiftY;
        fix="复访墙面校正";
        alignedAtStop=true;
        return 0;
    }

    /* Match endpoints to established local wall segments. A straight wall
       constrains only its normal. Two independent normals constrain x and y. */
    private void correct(SonarWalls.Hit[] hits) {
        double xx=0, xy=0, yy=0, bx=0, by=0;
        fix="轮速推算";
        for(SonarWalls.Hit hit:hits){
            if(hit==null)continue;
            SonarWalls.Segment wall=walls.landmark(hit);
            if(wall==null)continue;
            double error=-wall.residual(hit);
            if(Math.abs(error)<25)continue;
            double nx=-wall.ty, ny=wall.tx;
            xx+=nx*nx;xy+=nx*ny;yy+=ny*ny;
            bx+=nx*error;by+=ny*error;
        }
        if(xx+yy<.5)return;
        boolean corner=xx*yy-xy*xy>.25;
        xx+=.25;yy+=.25;
        double det=xx*yy-xy*xy;
        double cx=(yy*bx-xy*by)/det, cy=(xx*by-xy*bx)/det;
        double scale=Math.min(.20,20/Math.max(1,Math.hypot(cx,cy)));
        dx+=scale*cx;dy+=scale*cy;
        fix=corner?"超声双向校正":"超声墙面校正";
    }

    /** Four-connected shortest path. Inflate obstacles by one cell around the chassis. */
    ArrayList<Integer> plan(int start, int goal, boolean frontier, boolean survey) {
        return plan(start, goal, frontier, survey, true);
    }

    ArrayList<Integer> plan(int start, int goal, boolean frontier, boolean survey, boolean wide) {
        ArrayList<Integer> result = new ArrayList<>();
        if (start < 0 || (!frontier && goal < 0))
            return result;
        int[] parent = new int[size * size], queue = new int[size * size];
        Arrays.fill(parent, -1);
        int head = 0, tail = 1, found = -1;
        queue[0] = start;
        parent[start] = start;
        int[] depth = frontier ? new int[size * size] : null;
        double bestGain = 0;
        int[] offsets = {size, 1, -1, -size};
        while (head < tail) {
            int cur = queue[head++];
            if (!frontier && cur == goal) { found = cur; break; }
            if (frontier && cur != start && !visited[cur] && free(cur)) {
                int gain = frontierGain(cur);
                double score = gain / (1.0 + 0.35 * depth[cur]);
                if (score > bestGain) { bestGain = score; found = cur; }
            }
            for (int off : offsets) {
                int next = cur + off;
                if (next < 0 || next >= parent.length || Math.abs(next % size - cur % size) > 1
                    || parent[next] >= 0 || (!survey && !free(next)) || !(wide ? clear(next) : passable(next)))
                    continue;
                parent[next] = cur;
                if (frontier) depth[next] = depth[cur] + 1;
                queue[tail++] = next;
            }
        }
        for (int id = found; id >= 0 && id != start; id = parent[id]) result.add(id);
        Collections.reverse(result);
        return result;
    }

    boolean visualStartReady() {
        return visualStartReady(evidence, cellAt(x, y),size);
    }

    static boolean visualStartReady(byte[] cells, int start,int size) {
        if (start < 0 || start >= cells.length || cells[start] >= 0) return false;
        return (start >= size && cells[start - size] < 0)
            || (start + size < cells.length && cells[start + size] < 0)
            || (start % size > 0 && cells[start - 1] < 0)
            || (start % size < size - 1 && cells[start + 1] < 0);
    }

    int temporaryBlock = -1;
    boolean passable(int id) {
        return id >= 0 && id < evidence.length && id != temporaryBlock
            && (fixed() ? free(id) : !occupied(id));
    }

    boolean clear(int id) {
        if (!passable(id))
            return false;
        int row = id / size, col = id % size;
        int rings = fixed() ? 1 : (int)Math.ceil(200.0/cellMm);
        if (row < rings || col < rings || row >= size-rings || col >= size-rings)
            return false;
        for (int a = -rings; a <= rings; a++)
            for (int b = -rings; b <= rings; b++)
                if (occupied(id + a * size + b))
                    return false;
        return true;
    }
    private int frontierGain(int id) {
        int row=id/size, col=id%size, gain=0;
        for (int y=Math.max(0,row-1);y<=Math.min(size-1,row+1);y++) {
            for (int x=Math.max(0,col-1);x<=Math.min(size-1,col+1);x++) {
                int e=evidence[y*size+x];
                if (e==0) gain+=2;
                else if (!free(y*size+x) && !occupied(y*size+x)) gain++;
            }
        }
        return gain;
    }
}
