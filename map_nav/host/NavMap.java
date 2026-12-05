package org.embeddedcars.mapnav;

import java.io.*;
import java.util.*;

/** Immutable known map. Geometry is in millimetres; rows run bottom to top.
 * The real room is NEVER consulted by the planner. Import measured maps with
 * tools/convert_map.py, or generate the same format from another mapping tool.
 */
public final class NavMap {
    public final int width, height, cell;
    public final double x0, y0;
    public final String identity;
    public final byte[] cells;
    public final double[][] edges;
    public final double radius, margin;
    private double sensorX=60;
    private final boolean[] blocked;
    private final ArrayList<double[]> unknown = new ArrayList<>();
    private final ArrayList<double[]> temporary = new ArrayList<>();

    public NavMap(int w,int h,int resolution,double ox,double oy,byte[] occupancy,
                  double[][] segments,String id,double bodyRadius,double safetyMargin) {
        if (w<2 || h<2 || w>512 || h>512 || resolution<10 || resolution>500 ||
            occupancy.length!=w*h || segments.length<4 || segments.length>20000 ||
            (long)w*h*segments.length>8000000L || !Double.isFinite(ox) || !Double.isFinite(oy) || Math.abs(ox)>1e6 || Math.abs(oy)>1e6 ||
            !Double.isFinite(bodyRadius) || !Double.isFinite(safetyMargin) || bodyRadius<=0 || bodyRadius>500 || safetyMargin<80 || safetyMargin>1000)
            throw new IllegalArgumentException("map dimensions/geometry out of bounds");
        width=w; height=h; cell=resolution; x0=ox; y0=oy;
        radius=bodyRadius; margin=safetyMargin; identity=id;
        cells=occupancy.clone(); edges=new double[segments.length][];
        for (int i=0;i<edges.length;i++) {
            if (segments[i].length!=4) throw new IllegalArgumentException("segment needs four coordinates");
            edges[i]=segments[i].clone();
            for (double v:edges[i]) if (!Double.isFinite(v) || Math.abs(v)>2e6)
                throw new IllegalArgumentException("invalid segment");
            if (Math.hypot(edges[i][0]-edges[i][2],edges[i][1]-edges[i][3])<1e-6)
                throw new IllegalArgumentException("zero-length segment");
        }
        for (int i=0;i<cells.length;i++) {
            byte b=cells[i];
            if (b!=0 && b!=1 && b!=-1) throw new IllegalArgumentException("cell must be free/occupied/unknown");
            if (b==-1) unknown.add(new double[]{cx(i),cy(i)});
        }
        if ((long)w*h*(edges.length+unknown.size())>8000000L)
            throw new IllegalArgumentException("map exceeds bounded geometry work budget");
        blocked=new boolean[w*h];
        for (int i=0;i<blocked.length;i++)
            blocked[i]=cells[i]!=0 || clearance(cx(i),cy(i))<radius+margin+cell*0.71;
    }
    public static NavMap read(Reader input) throws IOException {
        BufferedReader r=new BufferedReader(input);
        if (!"MAPNAV 1".equals(r.readLine())) throw new IOException("expected MAPNAV 1");
        String id=r.readLine();
        if (id==null || id.length()>128) throw new IOException("missing map identity");
        String[] g=words(r.readLine(),7);
        int w=Integer.parseInt(g[0]),h=Integer.parseInt(g[1]),res=Integer.parseInt(g[2]);
        if (w<2 || h<2 || w>512 || h>512) throw new IOException("map too large");
        byte[] occupancy=new byte[w*h];
        for (int y=0;y<h;y++) {
            String row=r.readLine(); if (row==null || row.length()!=w) throw new IOException("grid row width");
            for (int x=0;x<w;x++) {
                char c=row.charAt(x);
                if (c!='.' && c!='#' && c!='?') throw new IOException("unknown cell symbol");
                occupancy[y*w+x]=(byte)(c=='.'?0:(c=='#'?1:-1));
            }
        }
        String line=r.readLine();
        int n=Integer.parseInt(line==null?"-1":line);
        if (n<4 || n>20000) throw new IOException("segment count");
        double[][] e=new double[n][4];
        for (int i=0;i<n;i++) { String[] s=words(r.readLine(),4); for(int j=0;j<4;j++) e[i][j]=Double.parseDouble(s[j]); }
        if (r.readLine()!=null) throw new IOException("trailing map data");
        return new NavMap(w,h,res,Double.parseDouble(g[3]),Double.parseDouble(g[4]),occupancy,e,id,
                          Double.parseDouble(g[5]),Double.parseDouble(g[6]));
    }
    private static String[] words(String s,int count) throws IOException {
        if (s==null) throw new IOException("truncated map");
        String[] out=s.trim().split("\\s+"); if(out.length!=count) throw new IOException("map field count"); return out;
    }
    public int index(double x,double y) {
        if(!Double.isFinite(x)||!Double.isFinite(y))return -1;
        int ix=(int)Math.floor((x-x0)/cell),iy=(int)Math.floor((y-y0)/cell);
        return ix<0||iy<0||ix>=width||iy>=height?-1:iy*width+ix;
    }
    public double cx(int i) { return x0+(i%width+0.5)*cell; }
    public double cy(int i) { return y0+(i/width+0.5)*cell; }
    public static double wrap(double a) { return Math.IEEEremainder(a,2*Math.PI); }
    private static double distSegment(double x,double y,double[] e) {
        double dx=e[2]-e[0],dy=e[3]-e[1];
        double t=Math.max(0,Math.min(1,((x-e[0])*dx+(y-e[1])*dy)/(dx*dx+dy*dy)));
        return Math.hypot(x-e[0]-t*dx,y-e[1]-t*dy);
    }
    public double clearance(double x,double y) {
        int i=index(x,y); if(i<0 || cells[i]!=0) return 0;
        double best=Math.min(Math.min(x-x0,x0+width*cell-x),Math.min(y-y0,y0+height*cell-y));
        for(double[] e:edges) best=Math.min(best,distSegment(x,y,e));
        // Unknown cells constrain the entire footprint, even if the imported
        // segment list omits their boundaries. Treat each as a closed box.
        for(double[] u:unknown) best=Math.min(best,Math.hypot(
            Math.max(0,Math.abs(x-u[0])-cell/2.0),Math.max(0,Math.abs(y-u[1])-cell/2.0)));
        return best;
    }
    public void addTemporary(double x,double y,long now) {
        for(double[] t:temporary) if(Math.hypot(x-t[0],y-t[1])<150) { t[2]=now+8000; return; }
        if(temporary.size()>=32) temporary.remove(0);
        temporary.add(new double[]{x,y,now+8000});
    }
    public void expire(long now) { temporary.removeIf(t->now>t[2]); }
    public double minimumClearance(){return radius+80;}
    public boolean free(double x,double y) {
        if(clearance(x,y)<minimumClearance()) return false;
        for(double[] t:temporary) if(Math.hypot(x-t[0],y-t[1])<radius+margin+100) return false;
        return true;
    }
    private boolean freeCell(int i) {
        if(i<0 || i>=blocked.length || blocked[i]) return false;
        for(double[] t:temporary) if(Math.hypot(cx(i)-t[0],cy(i)-t[1])<radius+margin+100+cell*0.71) return false;
        return true;
    }
    private static double cross(double ax,double ay,double bx,double by,double cx,double cy){return (bx-ax)*(cy-ay)-(by-ay)*(cx-ax);}
    private static double segmentDistance(double ax,double ay,double bx,double by,double[] e){
        double o1=cross(ax,ay,bx,by,e[0],e[1]),o2=cross(ax,ay,bx,by,e[2],e[3]);
        double o3=cross(e[0],e[1],e[2],e[3],ax,ay),o4=cross(e[0],e[1],e[2],e[3],bx,by);
        if(o1*o2<=0 && o3*o4<=0 && Math.max(Math.min(ax,bx),Math.min(e[0],e[2]))<=Math.min(Math.max(ax,bx),Math.max(e[0],e[2]))+1e-6 &&
           Math.max(Math.min(ay,by),Math.min(e[1],e[3]))<=Math.min(Math.max(ay,by),Math.max(e[1],e[3]))+1e-6)return 0;
        double d=Math.min(distSegment(ax,ay,e),distSegment(bx,by,e));
        if(Math.hypot(bx-ax,by-ay)<1e-9)return d;
        double[] path={ax,ay,bx,by};return Math.min(d,Math.min(distSegment(e[0],e[1],path),distSegment(e[2],e[3],path)));
    }
    public boolean visible(double ax,double ay,double bx,double by) {
        if(!free(ax,ay)||!free(bx,by))return false;
        // Permit a bounded recovery from the desired planning margin, while
        // preserving the hard footprint + 80 mm safety clearance everywhere.
        double required=Math.min(radius+margin,Math.min(clearance(ax,ay),clearance(bx,by)));
        required=Math.max(minimumClearance(),required-1e-6);
        for(double[] e:edges)if(segmentDistance(ax,ay,bx,by,e)<required)return false;
        double[] path={ax,ay,bx,by};
        if(Math.hypot(bx-ax,by-ay)>1e-9)
            for(double[] t:temporary)if(distSegment(t[0],t[1],path)<radius+margin+100)return false;
        // Grid cells additionally preserve explicitly unknown/occupied regions.
        double d=Math.hypot(ax-bx,ay-by); int n=Math.max(1,(int)Math.ceil(d/(cell*0.4)));
        for(int i=0;i<=n;i++) if(!free(ax+(bx-ax)*i/n,ay+(by-ay)*i/n)) return false;
        return true;
    }
    /** Coverage of all headings in a bounded uncertainty interval. Each map
     * segment is clipped to the sonar range circle; its angular interval is
     * expanded by the beam half-angle. Union coverage catches narrow no-echo
     * gaps that checking only centre/left/right angles misses. */
    boolean observable(double x,double y,double angle,double uncertainty){
        final double max=3900,half=Math.toRadians(7.5);
        ArrayList<double[]> spans=new ArrayList<>();
        for(double[] u:unknown){
            double d=Math.hypot(u[0]-x,u[1]-y),r=cell*0.708;
            if(d-r<=max && (d<=r || Math.abs(wrap(Math.atan2(u[1]-y,u[0]-x)-angle))
                <=uncertainty+half+Math.asin(Math.min(1,r/d))))return false;
        }
        for(double[] e:edges){
            double ax=e[0]-x,ay=e[1]-y,vx=e[2]-e[0],vy=e[3]-e[1];
            double aa=vx*vx+vy*vy,bb=2*(ax*vx+ay*vy),cc=ax*ax+ay*ay-max*max;
            double disc=bb*bb-4*aa*cc;if(disc<0)continue;
            double lo=Math.max(0,(-bb-Math.sqrt(disc))/(2*aa));
            double hi=Math.min(1,(-bb+Math.sqrt(disc))/(2*aa));if(lo>hi)continue;
            double a=Math.atan2(ay+lo*vy,ax+lo*vx),b=Math.atan2(ay+hi*vy,ax+hi*vx);
            double r=wrap(a-angle),d=wrap(b-a);
            double left=Math.min(r,r+d)-half,right=Math.max(r,r+d)+half;
            for(int k=-1;k<=1;k++){
                double l=Math.max(-uncertainty,left+k*2*Math.PI),h=Math.min(uncertainty,right+k*2*Math.PI);
                if(l<=h)spans.add(new double[]{l,h});
            }
        }
        spans.sort(Comparator.comparingDouble(v->v[0]));
        double covered=-uncertainty;
        for(double[] v:spans){if(v[0]>covered+1e-8)return false;covered=Math.max(covered,v[1]);if(covered>=uncertainty-1e-8)return true;}
        return false;
    }
    public void sensorOffset(double mm){
        if(!Double.isFinite(mm)||Math.abs(mm)>radius)throw new IllegalArgumentException("sensor outside footprint");
        sensorX=mm;
    }
    public boolean driveVisible(double ax,double ay,double bx,double by) {
        if(!visible(ax,ay,bx,by)) return false;
        double d=Math.hypot(bx-ax,by-ay),a=Math.atan2(by-ay,bx-ax);
        if(d<1)return true;
        int n=Math.max(1,(int)Math.ceil(d/100));
        for(int i=0;i<=n;i++) {
            double x=ax+(bx-ax)*i/n+sensorX*Math.cos(a),y=ay+(by-ay)*i/n+sensorX*Math.sin(a);
            if(!observable(x,y,a,Math.toRadians(5)))return false;
        }
        return true;
    }
    private int snap(double x,double y,boolean outgoing) {
        int here=index(x,y); if(here<0 || !free(x,y)) return -1;
        int best=-1; double distance=Double.POSITIVE_INFINITY;
        int ox=here%width,oy=here/width;
        for(int dy=-3;dy<=3;dy++) for(int dx=-3;dx<=3;dx++) {
            int a=ox+dx,b=oy+dy; if(a<0||b<0||a>=width||b>=height) continue;
            int i=b*width+a;
            double d=Math.hypot(cx(i)-x,cy(i)-y);
            if(d<distance && freeCell(i) &&
               (outgoing?driveVisible(x,y,cx(i),cy(i)):driveVisible(cx(i),cy(i),x,y))) { best=i; distance=d; }
        }
        return best;
    }
    private static final class Node implements Comparable<Node> {
        final int id; final double g,f;
        Node(int i,double a,double b){id=i;g=a;f=b;}
        public int compareTo(Node o){int c=Double.compare(f,o.f);return c!=0?c:Integer.compare(id,o.id);}
    }
    public ArrayList<double[]> plan(double sx,double sy,double gx,double gy) {
        int start=snap(sx,sy,true),goal=snap(gx,gy,false);
        ArrayList<double[]> none=new ArrayList<>(); if(start<0||goal<0) return none;
        int[] parent=new int[cells.length]; Arrays.fill(parent,-1);
        double[] cost=new double[cells.length]; Arrays.fill(cost,Double.POSITIVE_INFINITY);
        PriorityQueue<Node> open=new PriorityQueue<>(); cost[start]=0;
        open.add(new Node(start,0,heuristic(start,goal)));
        int[] dirs={-width,-1,1,width,-width-1,-width+1,width-1,width+1}; int expanded=0;
        while(!open.isEmpty() && expanded++<cells.length*5) {
            Node cur=open.remove(); if(cur.g!=cost[cur.id]) continue;
            if(cur.id==goal) break;
            for(int off:dirs) {
                int j=cur.id+off;
                if(j<0||j>=cells.length||Math.abs(j%width-cur.id%width)>1||!freeCell(j)) continue;
                boolean diagonal=j/width!=cur.id/width && j%width!=cur.id%width;
                if(!driveVisible(cx(cur.id),cy(cur.id),cx(j),cy(j)))continue;
                double next=cur.g+cell*(diagonal?Math.sqrt(2):1);
                if(next<cost[j]) { cost[j]=next;parent[j]=cur.id;open.add(new Node(j,next,next+heuristic(j,goal))); }
            }
        }
        if(!Double.isFinite(cost[goal])) return none;
        ArrayList<double[]> raw=new ArrayList<>();
        raw.add(new double[]{gx,gy});
        for(int i=goal;i!=start;i=parent[i]) { if(i<0) return none; raw.add(new double[]{cx(i),cy(i)}); }
        raw.add(new double[]{cx(start),cy(start)}); raw.add(new double[]{sx,sy}); Collections.reverse(raw);
        ArrayList<double[]> path=new ArrayList<>(); int a=0;
        while(a<raw.size()-1) {
            int b=raw.size()-1; double[] p=raw.get(a);
            while(b>a+1 && !driveVisible(p[0],p[1],raw.get(b)[0],raw.get(b)[1])) b--;
            if(!driveVisible(p[0],p[1],raw.get(b)[0],raw.get(b)[1])) return none;
            path.add(raw.get(b)); a=b;
        }
        return path;
    }
    private double heuristic(int a,int b){
        int dx=Math.abs(a%width-b%width),dy=Math.abs(a/width-b/width);
        return cell*(Math.max(dx,dy)+(Math.sqrt(2)-1)*Math.min(dx,dy));
    }

    /** Finite-cone minimum distance. No echo is NaN, never free-space evidence. */
    public double range(double x,double y,double angle,double halfAngle,double max) {
        int i=index(x,y); if(i<0||cells[i]!=0) return Double.NaN;
        double best=max+1; double ca=Math.cos(angle),sa=Math.sin(angle),cosHalf=Math.cos(halfAngle);
        for(double[] e:edges) {
            double ax=e[0]-x,ay=e[1]-y,bx=e[2]-x,by=e[3]-y;
            double dx=bx-ax,dy=by-ay,len=dx*dx+dy*dy;
            double t=Math.max(0,Math.min(1,-(ax*dx+ay*dy)/len));
            double[] xs={ax,bx,ax+t*dx},ys={ay,by,ay+t*dy};
            for(int k=0;k<3;k++) {
                double d=Math.hypot(xs[k],ys[k]);
                if(d<best && d>1e-9 && (xs[k]*ca+ys[k]*sa)>=d*cosHalf-1e-6) best=d;
            }
            for(int side=-1;side<=1;side+=2) {
                double a=angle+side*halfAngle,ux=Math.cos(a),uy=Math.sin(a);
                double det=ux*dy-uy*dx;
                if(Math.abs(det)<1e-9) continue;
                double r=(ax*dy-ay*dx)/det,v=(ax*uy-ay*ux)/det;
                if(r>=0 && v>=0 && v<=1) best=Math.min(best,r);
            }
        }
        if(best>max)return Double.NaN;
        // A known wall behind an unknown region is not a localization landmark.
        // Circumscribed cell disks give a conservative cone-intersection test.
        for(double[] u:unknown){
            double distance=Math.hypot(u[0]-x,u[1]-y),r=cell*0.708;
            if(distance-r<=best && (distance<=r || Math.abs(wrap(Math.atan2(u[1]-y,u[0]-x)-angle))
                <=halfAngle+Math.asin(Math.min(1,r/distance))))return Double.NaN;
        }
        return best;
    }
}
