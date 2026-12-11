package org.embeddedcars.patrol;

import java.util.ArrayDeque;
import java.util.HashMap;

/** Finite sonar wall segments in the live map's coordinate system (mm). */
final class SonarWalls {
    private final Grid grid;
    SonarWalls(Grid grid) { this.grid=grid; }

    private static final int MAX_STEP = 240, MIN_BASELINE = 75;
    private static final int RANGE_MARGIN = 200;
    private final ArrayDeque<Hit> recent = new ArrayDeque<>();
    private final HashMap<Integer, Tile> tiles = new HashMap<>();
    private final HashMap<Integer, Hit> farCandidates = new HashMap<>();

    static final class Hit {
        final double ox, oy, x, y, c, s;
        final int range;
        Hit(double ox, double oy, double angle, int range) {
            this.ox = ox; this.oy = oy; this.range = range;
            c = Math.cos(angle); s = Math.sin(angle);
            x = ox + range*c; y = oy + range*s;
        }
        boolean independent(Hit other) {
            return Math.hypot(ox-other.ox, oy-other.oy) >= MIN_BASELINE;
        }
    }

    static final class Segment {
        final double x, y, tx, ty, length;
        double low, high;
        Segment(Hit a, Hit b) {
            x = a.x; y = a.y;
            length = Math.hypot(b.x-x, b.y-y);
            tx = (b.x-x)/length; ty = (b.y-y)/length;
            high = length;
        }
        Segment(Segment wall) {
            x=wall.x; y=wall.y; length=wall.length; tx=wall.tx; ty=wall.ty;
            low=wall.low; high=wall.high;
        }
        void extendIfAligned(Segment other) {
            double cos=tx*other.tx+ty*other.ty;
            if(Math.abs(cos)<.99)return;
            double ox=other.x-x, oy=other.y-y;
            double normal=-ty*ox+tx*oy;
            double skew=tx*other.ty-ty*other.tx;
            if(Math.max(Math.abs(normal+other.low*skew),Math.abs(normal+other.high*skew))>35)return;
            double base=tx*ox+ty*oy;
            double first=base+other.low*cos, last=base+other.high*cos;
            if(Math.max(first,last)<low-1 || Math.min(first,last)>high+1)return;
            low=Math.min(low,Math.min(first,last));
            high=Math.max(high,Math.max(first,last));
        }
        double along(Hit h) { return tx*(h.x-x) + ty*(h.y-y); }
        double residual(Hit h) { return -ty*(h.x-x) + tx*(h.y-y); }
        double incidence(Hit h) { return -ty*h.c + tx*h.s; }
        double intersection(Hit h) {
            double inc = incidence(h);
            if (Math.abs(inc) < .55) return Double.NaN;
            double d = h.range - residual(h)/inc;
            double u = along(h) + (d-h.range)*(tx*h.c + ty*h.s);
            return u >= low && u <= high ? d : Double.NaN;
        }
    }

    private static final class Tile {
        final Segment[] byDirection = new Segment[4];
        Hit firstThrough, secondThrough;
    }

    // A wall requires three collinear endpoints, observed from three separate
    // viewpoints. No pair of consecutive supports may span a doorway-sized gap.
    void observe(Hit h) {
        if (h.range > 2000 || grid.cellAt(h.x,h.y)<0) return;
        for (Hit a : recent)
            if (!h.independent(a) && Math.hypot(h.x-a.x,h.y-a.y)<50) return;
        Segment best = null;
        for (Hit a : recent) {
            if (!h.independent(a)) continue;
            double span = Math.hypot(h.x-a.x,h.y-a.y);
            if (span < 200 || span > 2*MAX_STEP || (best!=null && span<=best.length)) continue;
            Segment candidate = new Segment(a,h);
            if (Math.abs(candidate.incidence(a))<.55 || Math.abs(candidate.incidence(h))<.55) continue;
            for (Hit b : recent) {
                double u=candidate.along(b);
                if (u<50 || u>MAX_STEP || span-u<50 || span-u>MAX_STEP ||
                    !b.independent(a) || !b.independent(h) || Math.abs(candidate.incidence(b))<.55 ||
                    Math.abs(candidate.residual(b))>35) continue;
                best=candidate;
                break;
            }
        }
        if (best!=null) remember(best);
        if (recent.size()==96) recent.removeFirst();
        recent.addLast(h);
    }

    private void remember(Segment wall) {
        int direction = Math.floorMod((int)Math.round(Math.atan2(wall.ty,wall.tx)/(Math.PI/4)),4);
        int steps=(int)Math.ceil(wall.length/40);
        for (int i=0;i<=steps;i++) {
            double u=wall.length*i/steps;
            int id=grid.cellAt(wall.x+wall.tx*u,wall.y+wall.ty*u);
            if (id<0) continue;
            Tile t=tiles.get(id);
            if (t==null) { t=new Tile(); tiles.put(id,t); }
            // Retain the reference instead of letting each later hit move the wall.
            if(t.byDirection[direction]==null) t.byDirection[direction]=new Segment(wall);
            else t.byDirection[direction].extendIfAligned(wall);
        }
    }

    void copyReferencesTo(SonarWalls next) {
        // Copy only the parts still present in their original tiles, including gaps in a wall.
        tiles.forEach((id,tile)->{
            for(int dir=0;dir<tile.byDirection.length;dir++) {
                Segment wall=tile.byDirection[dir];
                if(wall==null) continue;
                double center=(grid.worldX(id)-wall.x)*wall.tx+(grid.worldY(id)-wall.y)*wall.ty;
                double span=grid.cellMm*(Math.abs(wall.tx)+Math.abs(wall.ty))/2;
                double lo=Math.max(wall.low,center-span), hi=Math.min(wall.high,center+span);
                if(lo>hi) continue;
                double step=Math.min(grid.cellMm,next.grid.cellMm)/3.0;
                int count=Math.max(1,(int)Math.ceil((hi-lo)/step));
                for(int n=0;n<=count;n++) {
                    double u=lo+(hi-lo)*n/count;
                    double x=wall.x+wall.tx*u, y=wall.y+wall.ty*u;
                    if(grid.cellAt(x,y)!=id) continue;
                    int dest=next.grid.cellAt(x,y);
                    if(dest<0) continue;
                    Tile t=next.tiles.computeIfAbsent(dest,k->new Tile());
                    if(t.byDirection[dir]==null)t.byDirection[dir]=new Segment(wall);
                    else t.byDirection[dir].extendIfAligned(wall);
                }
            }
        });
    }

    void clearTraversedTile(int id) {
        tiles.remove(id);
        recent.removeIf(p -> grid.cellAt(p.x,p.y)==id);
        farCandidates.remove(id);
    }

    private Segment intersectionInTile(Tile tile, int id, Hit h) {
        Segment nearest=null;
        double best=Double.POSITIVE_INFINITY;
        for(Segment seg:tile.byDirection) if(seg!=null) {
            double d=seg.intersection(h);
            double half=grid.cellMm/2.0+1e-6;
            if(d>0 && d<best && Math.abs(h.ox+d*h.c-grid.worldX(id))<=half &&
                Math.abs(h.oy+d*h.s-grid.worldY(id))<=half) {
                nearest=seg; best=d;
            }
        }
        return nearest;
    }

    // Quarantine a ray BEFORE either its free cells or its obstacle endpoint are written.
    enum Treatment { HIT, FREE_PREFIX, HOLD }

    Treatment classify(Hit h, boolean stablePass) {
        if(h.range<=0)return Treatment.HOLD;
        // Traverse every intersected cell, including short clips at a cell corner.
        double stepX=grid.cellMm/Math.abs(h.c), stepY=grid.cellMm/Math.abs(h.s);
        double edgeX=grid.centerX+(Math.round((h.ox-grid.centerX)/grid.cellMm)+Math.copySign(.5,h.c))*grid.cellMm;
        double edgeY=grid.centerY+(Math.round((h.oy-grid.centerY)/grid.cellMm)+Math.copySign(.5,h.s))*grid.cellMm;
        double nextX=h.c==0?Double.POSITIVE_INFINITY:(edgeX-h.ox)/h.c;
        double nextY=h.s==0?Double.POSITIVE_INFINITY:(edgeY-h.oy)/h.s;
        double start=0;
        while(start<h.range){
            double end=Math.min(h.range,Math.min(nextX,nextY));
            double mid=(start+end)*.5;
            int id=grid.cellAt(h.ox+mid*h.c,h.oy+mid*h.s);
            start=end;
            if(nextX<=end)nextX+=stepX;
            if(nextY<=end)nextY+=stepY;
            Tile t=tiles.get(id);
            if(t==null)continue;
            Segment seg=intersectionInTile(t,id,h);
            if(seg==null)continue;
            double extra=h.range-seg.intersection(h);
            if(Math.abs(extra)<80) { t.firstThrough=t.secondThrough=null; }
            if(extra<=RANGE_MARGIN)continue;
            // Close, repeated through-echoes can reopen this tile at one station.
            if (!stablePass || !grid.closeCell(id,h.ox,h.oy)) {
                if(t.firstThrough==null || Math.hypot(h.x-t.firstThrough.x,h.y-t.firstThrough.y)>200) {
                    t.firstThrough=h; t.secondThrough=null; return Treatment.HOLD;
                }
                if(!h.independent(t.firstThrough))return Treatment.HOLD;
                if(t.secondThrough==null){t.secondThrough=h;return Treatment.HOLD;}
                if(!h.independent(t.secondThrough))return Treatment.HOLD;
            }
            for(int k=0;k<t.byDirection.length;k++) if(t.byDirection[k]==seg)t.byDirection[k]=null;
            t.firstThrough=t.secondThrough=null;
            recent.removeIf(p->grid.cellAt(p.x,p.y)==id);
        }
        // Sparse far echoes may belong to a different reflector in the ultrasonic fan.
        if(h.range>grid.rules.get(MapRules.Option.MID)) {
            int id=grid.cellAt(h.x,h.y);
            if(id<0)return Treatment.FREE_PREFIX;
            Hit prior=farCandidates.get(id);
            if(!farCandidates.containsKey(id)){farCandidates.put(id,h);return Treatment.FREE_PREFIX;}
            if(prior!=null){
                if(!h.independent(prior))return Treatment.FREE_PREFIX;
                farCandidates.put(id,null); // Independently confirmed endpoint tile.
            }
        }
        return Treatment.HIT;
    }

    void discardPending() {
        recent.clear();
        farCandidates.clear();
        for(Tile t:tiles.values()) t.firstThrough=t.secondThrough=null;
    }

    Segment landmark(Hit h) { return landmark(h,false); }

    Segment landmark(Hit h,boolean revisit) {
        if(h.range<180 || h.range>2000)return null;
        Segment best=null;
        double bestError=revisit ? 180 : 100;
        double alternateError=Double.POSITIVE_INFINITY;
        int radius=(int)Math.ceil(200.0/grid.cellMm);
        for(int i=-radius;i<=radius;i++)for(int j=-radius;j<=radius;j++){
            int id=grid.cellAt(h.x+i*grid.cellMm,h.y+j*grid.cellMm);
            Tile t=tiles.get(id);
            if(t==null || (!revisit && t.firstThrough!=null))continue;
            Segment seg=intersectionInTile(t,id,h);
            if(seg==null)continue;
            double err=Math.abs(seg.residual(h));
            if (revisit && best!=null) {
                // Copies of one finite wall occur in several tiles. A competing parallel
                // surface or corner with a similar residual makes association ambiguous.
                boolean same=Math.abs(best.tx*seg.tx+best.ty*seg.ty)>.98 &&
                    Math.abs(-best.ty*(seg.x-best.x)+best.tx*(seg.y-best.y))<35;
                if (!same) alternateError=Math.min(alternateError,Math.max(err,bestError));
            }
            if(err<bestError){best=seg;bestError=err;}
        }
        return revisit && alternateError-bestError<35 ? null : best;
    }
}
