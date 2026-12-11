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
    private final long[] matched = {-1, -1, -1};
    double x, y, heading, dx, dy, rotation;
    String fix = "轮速推算";
    private double keyX, keyY;
    private boolean anchored;
    private final SonarWalls walls = new SonarWalls(this);
    boolean visionReference, routeOnKnownGround;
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
    boolean fixed() { return manual() || visionReference; }
    boolean hasAnchor() { return anchored; }

    Grid restarted() {
        Grid next = new Grid(size,cellMm, manualRows, manualColumns, startRow, startColumn,
            -centerX, centerY, manualBlocks);
        next.rules=rules;
        if (!manual()) {
            System.arraycopy(evidence, 0, next.evidence, 0, evidence.length);
            next.obstacleViews.putAll(obstacleViews);
            next.visionReference = visionReference;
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

    private double tx(double a, double b) {
        return dx + a * Math.cos(rotation) - b * Math.sin(rotation);
    }
    private double ty(double a, double b) {
        return dy + a * Math.sin(rotation) + b * Math.cos(rotation);
    }

    String waypoint(int cell) {
        double a = worldX(cell) - dx, b = worldY(cell) - dy;
        return "G " + Math.round(a * Math.cos(rotation) + b * Math.sin(rotation)) + " "
            + Math.round(-a * Math.sin(rotation) + b * Math.cos(rotation));
    }

    void accept(Frame f) { accept(f, true); }
    // The 5 cm local mapper owns sonar evidence during a bounded task.
    void accept(Frame f, boolean mapping) { accept(f, mapping, false); }

    void accept(Frame f, boolean mapping, boolean mapNearStop) {
        if (!anchored) {
            rotation = Math.toRadians(-f.angle);
            dx = -tx(f.x, f.y);
            dy = -ty(f.x, f.y);
            anchored = true;
        }
        heading = wrap(f.angle + Math.toDegrees(rotation));
        x = tx(f.x, f.y);
        y = ty(f.x, f.y);
        boolean stopped=f.parked() || (f.state==2 && f.pwmL==0 && f.pwmR==0);
        boolean stationaryScan=mapping && !fixed() && f.full && stopped &&
            f.sonarEnabled && f.servoMode==0 && f.centerSpeed==0 && f.leftRpm10==0 && f.rightRpm10==0;
        if (!stationaryScan) {
            Arrays.fill(seriesLength,0);
            Arrays.fill(liveCloseCells,-1);
            Arrays.fill(endpointCells,-1);
        }
        if (!mapping) {
            Arrays.fill(nearReturns, null);
            markCarCell();
            for (int i=0;i<3;i++) { seen[i]=f.rays[i].stamp; matched[i]=f.rays[i].stamp; }
            return;
        }
        // Near-stop telemetry also carries normal timestamped automatic scans, including at an obstacle stop.
        boolean scanning = f.sonarEnabled && f.servoMode == 0;
        if (fixed() || (f.sonarStopOnly && !mapNearStop && !scanning)) {
            Arrays.fill(nearReturns, null);
            markCarCell();
            if (visionReference) fix = "视觉地图 · 里程定位";
            else if (!manual()) fix = "轮速推算";
            return;
        }
        boolean complete = true;
        for (int i = 0; i < 3; i++)
            if (f.rays[i].stamp == matched[i])
                complete = false;
        SonarWalls.Hit[] hits = new SonarWalls.Hit[3];
        boolean[] stablePass = new boolean[3];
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
            nearReturns[i]=null;
            liveCloseCells[i]=-1;
            SonarWalls.Hit h=new SonarWalls.Hit(tx(r.x,r.y),ty(r.x,r.y),Math.toRadians(r.angle)+rotation,r.mm);
            int previous=endpointCells[i];
            int endpoint=endpointFor(h,stationaryScan && interval<=1500 ? previous : -1);
            if (stationaryScan) stablePass[i]=repeatScan(i,h,interval,previous!=endpoint);
            SonarWalls.Treatment treatment=walls.classify(h,stablePass[i]);
            if (treatment==SonarWalls.Treatment.HIT) {
                hits[i]=h;
                endpointCells[i]=endpoint;
                if (stablePass[i] && h.range<=rules.get(SINGLE)) liveCloseCells[i]=endpoint;
            } else if(treatment==SonarWalls.Treatment.FREE_PREFIX) {
                clearRay(h.ox,h.oy,h.c,h.s,Math.min(r.mm-200,1000),-1,true,stablePass[i],-rules.passWeight(r.mm));
            } else if (stablePass[i]) {
                // A disputed distant wall cannot invalidate the verified close prefix.
                clearRay(h.ox,h.oy,h.c,h.s,rules.get(SINGLE),-1,true,true,-rules.passWeight(r.mm));
            }
        }
        double beforeX=dx, beforeY=dy;
        if(complete && Math.hypot(x-keyX,y-keyY)>=180){
            correct(hits);
            x=tx(f.x,f.y);y=ty(f.x,f.y);
            keyX=x;keyY=y;
        }
        if(complete)for(int i=0;i<3;i++)matched[i]=f.rays[i].stamp;
        for(int i=0;i<hits.length;i++){
            if(hits[i]==null)continue;
            Frame.Ray r=f.rays[i];
            double a=Math.toRadians(r.angle)+rotation;
            SonarWalls.Hit h=hits[i];
            if(dx!=beforeX || dy!=beforeY)
                h=new SonarWalls.Hit(tx(r.x,r.y),ty(r.x,r.y),a,r.mm);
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
        seriesLength[sector]=Math.min(rules.get(COUNT),seriesLength[sector]+1);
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
                if (id < 0 || occupied(id) || ((fixed() || routeOnKnownGround) && !free(id))
                    || (manual() && id == temporaryBlock)) return false;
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
            && ((fixed() || routeOnKnownGround) ? free(id) : !occupied(id));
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
