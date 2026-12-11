package org.embeddedcars.sonarmapping;

import java.io.*;
import java.util.*;

/** P0-P4 manual mapping. Metres, radians; row-major grids (y,x). No robot I/O. */
public final class Mapping {
    public static final double CELL=.05, PITCH=.2042*1.021/20, TRACK=.135, HALF=Math.PI/12, OCC=.65, FREE=.35;
    public static final int SIZE=160;
    private static final double PI=Math.PI;
    private Mapping() {}
    public static double wrap(double a) { double b=(a+PI)%(2*PI); return (b<0?b+2*PI:b)-PI; }
    private static double sinc(double x) { return x==0?1:Math.sin(x)/x; }
    private static double sq(double x) { return x*x; }
    private static double rad(double x) { return Math.toRadians(x); }
    private static void check(boolean ok,String what) { if(!ok) throw new IllegalArgumentException(what); }
    private static boolean finite(double... x) { for(double v:x) if(!Double.isFinite(v)) return false; return true; }
    private static double[] vector(double[] v,int n) { check(v!=null&&v.length==n&&finite(v),"invalid vector"); return v.clone(); }
    public static double[] move(double[] p,double s,double a) {
        double t=p[2]+a/2,d=s*sinc(a/2); return new double[]{p[0]+d*Math.cos(t),p[1]+d*Math.sin(t),wrap(p[2]+a)};
    }
    private static double[] relative(double[] a,double[] b) {
        double x=b[0]-a[0],y=b[1]-a[1],c=Math.cos(a[2]),s=Math.sin(a[2]);
        return new double[]{c*x+s*y,-s*x+c*y,wrap(b[2]-a[2])};
    }
    public enum Mode { A,B,C,D,E,F,G }
    public static final class Beam {
        public final double bearing,distance,quality; // NaN distance denotes no echo
        public Beam(double bearing,double distance,double quality) {
            check(finite(bearing,quality),"invalid beam"); this.bearing=bearing;this.distance=distance;this.quality=quality;
        }
        /** Same median/spread rule as the simulation (strict spread < 9 cm). */
        public static Beam fromEchoes(double bearing,double... echoes) {
            double[] a=Arrays.stream(echoes).filter(v->v>=.03&&v<=2).sorted().toArray();
            if(a.length<2||a[a.length-1]-a[0]>=.09) return new Beam(bearing,Double.NaN,0);
            return new Beam(bearing,(a[(a.length-1)/2]+a[a.length/2])/2,Math.min(1,a.length/3.0));
        }
    }
    public static final class Frame {
        private final double[][] motion; private final Beam[] scan;
        public Frame(double[][] motion,Beam... scan) {
            this.motion=new double[motion.length][];
            for(int i=0;i<motion.length;i++) { double[] u=vector(motion[i],3);check(Math.max(Math.abs(u[0]),Math.abs(u[1]))<=.5&&Math.abs(u[2])<=PI,"invalid motion increment");this.motion[i]=u; }
            this.scan=scan.clone(); for(Beam b:this.scan) Objects.requireNonNull(b);
        }
    }
    public static final class Result {
        public final double[] probability,origin; public final boolean[] seen; public final double[][] track;
        public final int matches; public final boolean closed;
        private Result(Grid g,List<double[]> t,int m,boolean closed) {
            origin=g.origin.clone();probability=new double[g.log.length];seen=g.seen.clone();
            for(int i=0;i<probability.length;i++) probability[i]=1/(1+Math.exp(-g.log[i]));
            track=new double[t.size()][];for(int i=0;i<t.size();i++) track[i]=t.get(i).clone();matches=m;this.closed=closed;
        }
        public int occupancy(int x,int y) { check(x>=0&&x<SIZE&&y>=0&&y<SIZE,"cell out of bounds");double p=probability[y*SIZE+x];return p>=OCC?100:p<=FREE?0:-1; }
    }
    public static Result run(List<Frame> frames,Mode mode,double[] start,double[] anchor,double[] origin) {
        Session s=new Session(mode,start,origin);for(Frame f:frames)s.accept(f);return s.finish(anchor);
    }
    /** Single-thread-confined incremental session. A keyframe is a stopped scan, not a raw echo. */
    public static final class Session {
        private final Mode mode; private final Grid grid; private double[] p; private double[][] P;
        private final List<Frame> frames=new ArrayList<>();private final List<double[]> track=new ArrayList<>();private final List<double[][]> covs=new ArrayList<>();private int matches;
        public Session(double[] start,double[] origin) { this(Mode.C,start,origin); }
        public Session(Mode mode,double[] start,double[] origin) {
            this.mode=Objects.requireNonNull(mode);p=vector(start,3);grid=new Grid(vector(origin,2));P=diag(sq(.008),sq(.008),sq(rad(.5)));
        }
        public double[] accept(Frame frame) {
            Objects.requireNonNull(frame);
            for(double[] u:frame.motion) {
                double s=(u[0]+u[1])/2,a=(mode==Mode.A||mode==Mode.B)?(u[1]-u[0])/TRACK:u[2];
                double t=p[2]+a/2,c=Math.cos(t),sn=Math.sin(t);double[][] F=eye(3);F[0][2]=-s*sn;F[1][2]=s*c;
                double[][] rot={{c,-sn,0},{sn,c,0},{0,0,1}};
                double[][] Q=mul(mul(rot,diag(sq(.006+.035*Math.abs(s)),sq(.003+.035*Math.abs(a)),sq(rad(.18)+.02*Math.abs(a)))),tr(rot));
                p=move(p,s,a);P=add(mul(mul(F,P),tr(F)),Q);
            }
            boolean aware=mode==Mode.E||mode==Mode.F;
            if(aware&&frames.size()>=2) { Match m=grid.match(p,frame.scan,P);if(m!=null){p=m.p;P=m.P;matches++;} }
            frames.add(frame);track.add(p.clone());covs.add(P);grid.update(p,frame.scan,mode,aware?P:null);return p.clone();
        }
        public double[][] covariance() { double[][] copy=new double[3][];for(int i=0;i<3;i++)copy[i]=P[i].clone();return copy; }
        public Result snapshot() { check(!frames.isEmpty(),"empty replay");return new Result(grid,track,matches,false); }
        /** Non-mutating closure; the session remains available for further frames. */
        public Result finish(double[] anchor) {
            check(!frames.isEmpty(),"empty replay");if(anchor!=null)anchor=vector(anchor,3);
            if(mode==Mode.F||mode==Mode.G) { List<double[]> closed=optimize(track,anchor);if(closed!=null){Grid g=new Grid(grid.origin);for(int i=0;i<frames.size();i++)g.update(closed.get(i),frames.get(i).scan,mode==Mode.F?Mode.F:Mode.C,mode==Mode.F?covs.get(i):null);return new Result(g,closed,matches,true);} }
            return snapshot();
        }
    }
    /** Live Mode C, consuming MCU-fused absolute odometry in metres/radians.
     * The same inverse sensor model as offline C; do not integrate gyro twice.
     * Single-thread confined. No artificial endpoint constraint. */
    public static final class Live {
        private final Grid grid;
        private final List<double[]> track = new ArrayList<>();
        public Live(double[] origin) { this(origin,false); }
        public Live(double[] origin, boolean independentViews) {
            grid = new Grid(vector(origin,2),independentViews);
        }
        /** Only the inner 7 cm of the measured chassis footprint is certain free space. */
        public void markBody(double[] pose) {
            if (grid.votes == null) return;
            int cx=(int)Math.floor((pose[0]-grid.origin[0])/CELL);
            int cy=(int)Math.floor((pose[1]-grid.origin[1])/CELL);
            for (int y=Math.max(0,cy-2);y<=Math.min(SIZE-1,cy+2);y++) {
                for (int x=Math.max(0,cx-2);x<=Math.min(SIZE-1,cx+2);x++) {
                    int i=y*SIZE+x;
                    if (Math.hypot(grid.x(i)-pose[0],grid.y(i)-pose[1])>.07) continue;
                    grid.log[i]=-4; grid.seen[i]=true; grid.votes[i]=0;
                }
            }
        }
        public void accept(double[] fusedPose, Beam... scan) {
            double[] p = vector(fusedPose,3); p[2]=wrap(p[2]);
            for(Beam b:scan) Objects.requireNonNull(b);
            grid.update(p,scan,Mode.C,null); markBody(p); track.add(p);
        }
        public Result snapshot() { return new Result(grid,track,0,false); }
        public int views() { return track.size(); }
    }
    private static final class Grid {
        final double[] origin,log=new double[SIZE*SIZE],lastX=new double[SIZE*SIZE],lastY=new double[SIZE*SIZE];
        final boolean[] seen=new boolean[SIZE*SIZE]; final int[] nfree=new int[SIZE*SIZE];
        final byte[] votes;
        Grid(double[] origin){this(origin,false);}
        Grid(double[] origin,boolean independentViews){
            this.origin=origin.clone();Arrays.fill(lastX,Double.NaN);
            votes=independentViews?new byte[SIZE*SIZE]:null;
        }
        boolean freshVote(int i,double x,double y,byte sign) {
            // Repeated pings and stationary rotations share a physical viewpoint.
            // A strong prior needs the same contrary sign from two separated locations.
            boolean changed = votes[i]!=sign;
            if (!changed && Math.hypot(lastX[i]-x,lastY[i]-y)<.12) return false;
            votes[i]=sign;lastX[i]=x;lastY[i]=y;
            return !(changed && sign*log[i]<=-0.62);
        }
        double x(int i){return origin[0]+(i%SIZE+.5)*CELL;} double y(int i){return origin[1]+(i/SIZE+.5)*CELL;}
        void update(double[] p,Beam[] scan,Mode mode,double[][] P) {
            double sx=p[0]+.06*Math.cos(p[2]),sy=p[1]+.06*Math.sin(p[2]);
            double xy=P==null?0:Math.sqrt(Math.max(0,(P[0][0]+P[1][1]+Math.hypot(P[0][0]-P[1][1],2*P[1][0]))/2));
            double yaw=P==null?0:Math.sqrt(Math.max(0,P[2][2]));if(xy>.25||yaw>rad(15))return;
            boolean carve=mode==Mode.D||mode==Mode.E||mode==Mode.F;
            for(int i=0;i<log.length;i++) {
                double dx=x(i)-sx,dy=y(i)-sy,r=Math.hypot(dx,dy);if(r>2.141)continue;double ang=Math.atan2(dy,dx),o=0,f=0;
                for(Beam b:scan) {
                    double d=b.distance,q=b.quality;if(!(d>=.03&&d<=2&&q>0))continue;double phi=Math.abs(wrap(ang-p[2]-b.bearing));
                    if(mode==Mode.A) { if(phi<PI/2&&r*Math.sin(phi)<CELL*.65){if(Math.abs(r-d)<=CELL*.75)o=Math.max(o,.85*q);if(r<d-CELL*.75&&r>.03)f=Math.max(f,.85*q);}continue; }
                    double a=HALF+Math.min(rad(8),yaw+xy/Math.max(d,.15)),thick=.04+Math.min(.10,xy+d*yaw*.25);
                    double w=sq(Math.max(0,Math.cos(PI/2*Math.min(phi/a,1)))),quality=q/(1+xy/.08+d*yaw/.08);
                    if(Math.abs(r-d)<=thick&&phi<a)o=Math.max(o,.85*quality*w);
                    if(r<d-thick&&r>.03&&phi<Math.max(HALF*.22,HALF*.65-yaw))f=Math.max(f,.95*quality*w);
                }
                boolean clear=f>.12&&o<.12,hit=o>f;
                if(votes!=null) {
                    if(!clear && !(hit && o>.08))continue;
                    if(!freshVote(i,p[0],p[1],(byte)(hit?1:-1)))continue;
                }
                if(carve&&clear&&(Double.isNaN(lastX[i])||Math.hypot(sx-lastX[i],sy-lastY[i])>=.15)) {nfree[i]=Math.min(255,nfree[i]+1);lastX[i]=sx;lastY[i]=sy;if(nfree[i]>=2&&log[i]>0)log[i]-=Math.min(log[i]+.35,1.5);}
                log[i]=Math.max(-4,Math.min(4,log[i]+(hit?o:0)-(clear?f:0)));seen[i]|=(hit&&o>.08)||clear;
            }
        }
        Match match(double[] p,Beam[] scan,double[][] P) {
            List<Beam> good=new ArrayList<>();for(Beam b:scan)if(b.distance>.08&&b.distance<1.95&&b.quality>=.45)good.add(b);
            List<double[]> points=new ArrayList<>();int occupied=0;for(int i=0;i<log.length;i++)if(log[i]>.75){occupied++;if(Math.hypot(x(i)-p[0],y(i)-p[1])<2.25)points.add(new double[]{x(i),y(i)});}
            if(occupied<12||good.size()<3||points.size()<8)return null;
            double base=cost(residual(p,points,good)),score=base;double[] best=p.clone(),limits=new double[3];double[] lo={.025,.025,rad(1)},hi={.10,.10,rad(5)};
            for(int i=0;i<3;i++)limits[i]=Math.min(hi[i],Math.max(2*Math.sqrt(Math.max(0,P[i][i])),lo[i]));
            for(double scale:new double[]{1,.5}) { double[] center=best.clone();for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)for(int k=-1;k<=1;k++) {
                double[] v={center[0]+i*limits[0]*scale,center[1]+j*limits[1]*scale,center[2]+k*limits[2]*scale};double penalty=0;boolean ok=true;
                for(int h=0;h<3;h++){double delta=v[h]-p[h];if(Math.abs(delta)>limits[h]+1e-9)ok=false;penalty+=sq(delta/limits[h]);}if(!ok)continue;
                double c=cost(residual(v,points,good))+.0005*penalty;if(c<score){best=v;score=c;}
            }}
            if(base-score<.0006||score>base*.78)return null;
            double[] z=residual(best,points,good);int n=0;for(double a:z)if(Math.abs(a)<.12)n++;if(n<3||n/(double)z.length<.65)return null;
            double[][] J=new double[n][3];double[] steps={.035,.035,rad(2)};
            for(int k=0;k<3;k++){double[] plus=best.clone(),minus=best.clone();plus[k]+=steps[k];minus[k]-=steps[k];double[] a=residual(plus,points,good),b=residual(minus,points,good);int row=0;for(int i=0;i<z.length;i++)if(Math.abs(z[i])<.12)J[row++][k]=(a[i]-b[i])/(2*steps[k]);}
            Eigen eig=new Eigen(mul(tr(J),J));double[] sv=eig.values;for(int i=0;i<3;i++)sv[i]=Math.sqrt(Math.max(0,sv[i]));int rank=0;while(rank<3&&sv[rank]>Math.max(.45,.23*sv[0]))rank++;if(rank==0)return null;
            double[][] H=Arrays.copyOf(eig.rows,rank),R=new double[rank][rank];for(int i=0;i<rank;i++)R[i][i]=sq(.10/Math.max(sv[i],.45))+.0025;
            double[][] S=add(mul(mul(H,P),tr(H)),R),inv=inverse(S);double[] delta={best[0]-p[0],best[1]-p[1],best[2]-p[2]},innovation=mv(H,delta);if(dot(innovation,mv(inv,innovation))>9.21)return null;
            double[][] K=mul(mul(P,tr(H)),inv),A=add(eye(3),scale(mul(K,H),-1));double[] d=mv(K,innovation),out={p[0]+d[0],p[1]+d[1],wrap(p[2]+d[2])};
            return new Match(out,add(mul(mul(A,P),tr(A)),mul(mul(K,R),tr(K))));
        }
    }
    private static final class Match { final double[] p;final double[][] P;Match(double[] p,double[][] P){this.p=p;this.P=P;} }
    private static double[] residual(double[] p,List<double[]> pts,List<Beam> beams) {
        double[] out=new double[beams.size()];Arrays.fill(out,Double.POSITIVE_INFINITY);double sx=p[0]+.06*Math.cos(p[2]),sy=p[1]+.06*Math.sin(p[2]);
        for(double[] pt:pts){double x=pt[0]-sx,y=pt[1]-sy,r=Math.hypot(x,y),a=Math.atan2(y,x)-p[2];for(int i=0;i<out.length;i++)out[i]=Math.min(out[i],Math.abs(wrap(a-beams.get(i).bearing))<HALF+.025?r:2.2);}
        for(int i=0;i<out.length;i++)out[i]=(out[i]-beams.get(i).distance)*Math.sqrt(beams.get(i).quality);return out;
    }
    private static double cost(double[] z){double s=0;for(double a:z)s+=sq(Math.min(Math.abs(a),.3));return s/z.length;}
    /** Soft-L1 SE(2) chain. Fixed first pose; banded damped Gauss-Newton, analytic Jacobian. */
    private static List<double[]> optimize(List<double[]> track,double[] anchor) {
        int n=track.size();if(anchor==null||n<3)return null;double[] last=track.get(n-1);if(Math.hypot(last[0]-anchor[0],last[1]-anchor[1])>.8||Math.abs(wrap(last[2]-anchor[2]))>rad(35))return null;
        double[][] edges=new double[n-1][];List<double[]> p=new ArrayList<>();for(int i=0;i<n;i++){p.add(track.get(i).clone());if(i>0)edges[i-1]=relative(track.get(i-1),track.get(i));}
        double current=objective(p,edges,anchor,null,null),lambda=1e-3;int dim=3*(n-1);boolean converged=false;
        for(int it=0;it<100;it++) {
            double[][] band=new double[dim][6];double[] grad=new double[dim];objective(p,edges,anchor,band,grad);double max=0;for(double v:grad)max=Math.max(max,Math.abs(v));if(max<1e-7){converged=true;break;}
            for(int i=0;i<dim;i++)band[i][0]+=lambda*Math.max(1,band[i][0]);double[] rhs=grad.clone();for(int i=0;i<dim;i++)rhs[i]=-rhs[i];double[] d=bandSolve(band,rhs);if(d==null){lambda*=10;continue;}
            List<double[]> candidate=new ArrayList<>();candidate.add(p.get(0).clone());double step=0;for(int i=1;i<n;i++){double[] v=p.get(i).clone();for(int j=0;j<3;j++){double q=d[3*(i-1)+j];v[j]+=q;step=Math.max(step,Math.abs(q));}candidate.add(v);}
            double next=objective(candidate,edges,anchor,null,null);if(Double.isFinite(next)&&next<=current){double improvement=current-next;p=candidate;current=next;lambda=Math.max(1e-12,lambda/3);if(step<1e-9||improvement<1e-11*(1+current)){converged=true;break;}}else lambda*=10;
        }
        if(!converged)return null;for(double[] v:p)v[2]=wrap(v[2]);return p;
    }
    private static double objective(List<double[]> p,double[][] edges,double[] anchor,double[][] B,double[] g) {
        double cost=0;double[] std={.025,.045,rad(2)},as={.02,.02,rad(2)};
        for(int i=0;i<edges.length;i++) {double[] a=p.get(i),b=p.get(i+1),rel=relative(a,b);double c=Math.cos(a[2]),s=Math.sin(a[2]);double[][] J={{-c,-s,rel[1],c,s,0},{s,-c,-rel[0],-s,c,0},{0,0,-1,0,0,1}};
            for(int k=0;k<3;k++){double r=rel[k]-edges[i][k];if(k==2)r=wrap(r);cost+=term(r,std[k],J[k],3*(i-1),B,g);}
        }
        double[] last=p.get(p.size()-1);for(int k=0;k<3;k++){double r=last[k]-anchor[k];if(k==2)r=wrap(r);cost+=term(r,as[k],new double[]{1},3*(p.size()-2)+k,B,g);}return cost;
    }
    private static double term(double error,double std,double[] J,int offset,double[][] B,double[] g) {
        double r=error/std,w=1/Math.sqrt(1+sq(r/2));if(B!=null)for(int i=0;i<J.length;i++){int a=offset+i;if(a<0)continue;double v=J[i]/std;g[a]+=w*v*r;for(int j=0;j<=i;j++){int b=offset+j;if(b>=0)B[a][a-b]+=w*v*J[j]/std;}}
        return 4*sq(r/2)/(Math.sqrt(1+sq(r/2))+1); // 4*(sqrt(1+(r/2)^2)-1)
    }
    private static double[] bandSolve(double[][] a,double[] b) {
        int n=b.length;for(int i=0;i<n;i++)for(int j=Math.max(0,i-5);j<=i;j++){double v=a[i][i-j];for(int k=Math.max(0,i-5);k<j;k++)v-=a[i][i-k]*a[j][j-k];if(i==j){if(!(v>0)||!Double.isFinite(v))return null;a[i][0]=Math.sqrt(v);}else a[i][i-j]=v/a[j][0];}
        double[] x=b.clone();for(int i=0;i<n;i++){for(int j=Math.max(0,i-5);j<i;j++)x[i]-=a[i][i-j]*x[j];x[i]/=a[i][0];}for(int i=n-1;i>=0;i--){for(int j=i+1;j<Math.min(n,i+6);j++)x[i]-=a[j][j-i]*x[j];x[i]/=a[i][0];}return finite(x)?x:null;
    }
    private static final class Eigen {
        final double[] values=new double[3];final double[][] rows=new double[3][];
        Eigen(double[][] a){double[][] v=eye(3);for(int it=0;it<60;it++){int p=0,q=1;for(int i=0;i<3;i++)for(int j=i+1;j<3;j++)if(Math.abs(a[i][j])>Math.abs(a[p][q])){p=i;q=j;}if(Math.abs(a[p][q])<1e-13)break;double t=.5*Math.atan2(2*a[p][q],a[q][q]-a[p][p]),c=Math.cos(t),s=Math.sin(t);double[][] R=eye(3);R[p][p]=R[q][q]=c;R[p][q]=s;R[q][p]=-s;a=mul(mul(tr(R),a),R);v=mul(v,R);}Integer[] idx={0,1,2};final double[][] f=a;Arrays.sort(idx,(i,j)->Double.compare(f[j][j],f[i][i]));double[][] vt=tr(v);for(int i=0;i<3;i++){values[i]=a[idx[i]][idx[i]];rows[i]=vt[idx[i]];}}
    }
    private static double[][] diag(double... d){double[][] a=new double[d.length][d.length];for(int i=0;i<d.length;i++)a[i][i]=d[i];return a;}
    private static double[][] eye(int n){double[] a=new double[n];Arrays.fill(a,1);return diag(a);}
    private static double[][] tr(double[][] a){double[][] b=new double[a[0].length][a.length];for(int i=0;i<a.length;i++)for(int j=0;j<a[i].length;j++)b[j][i]=a[i][j];return b;}
    private static double[][] mul(double[][] a,double[][] b){double[][] c=new double[a.length][b[0].length];for(int i=0;i<a.length;i++)for(int k=0;k<b.length;k++)for(int j=0;j<b[k].length;j++)c[i][j]+=a[i][k]*b[k][j];return c;}
    private static double[][] add(double[][] a,double[][] b){double[][] c=new double[a.length][a[0].length];for(int i=0;i<a.length;i++)for(int j=0;j<a[i].length;j++)c[i][j]=a[i][j]+b[i][j];return c;}
    private static double[][] scale(double[][] a,double k){double[][] b=new double[a.length][a[0].length];for(int i=0;i<a.length;i++)for(int j=0;j<a[i].length;j++)b[i][j]=k*a[i][j];return b;}
    private static double dot(double[] a,double[] b){double r=0;for(int i=0;i<a.length;i++)r+=a[i]*b[i];return r;}
    private static double[] mv(double[][] a,double[] b){double[] c=new double[a.length];for(int i=0;i<a.length;i++)c[i]=dot(a[i],b);return c;}
    private static double[][] inverse(double[][] a){int n=a.length;double[][] b=new double[n][2*n];for(int i=0;i<n;i++){System.arraycopy(a[i],0,b[i],0,n);b[i][i+n]=1;}for(int k=0;k<n;k++){int p=k;for(int i=k+1;i<n;i++)if(Math.abs(b[i][k])>Math.abs(b[p][k]))p=i;double[] t=b[k];b[k]=b[p];b[p]=t;double d=b[k][k];if(Math.abs(d)<1e-14)throw new ArithmeticException("singular covariance");for(int j=0;j<2*n;j++)b[k][j]/=d;for(int i=0;i<n;i++)if(i!=k){double v=b[i][k];for(int j=0;j<2*n;j++)b[i][j]-=v*b[k][j];}}double[][] out=new double[n][n];for(int i=0;i<n;i++)System.arraycopy(b[i],n,out[i],0,n);return out;}
    /** Offline numeric replay, stdin: start(3), origin(2), anchor flag + optional pose, then frames until EOF. Each frame: motionCount scanCount, motion triples, beam triples (NaN for no echo). stdout: counts, trajectory, then probability/seen pairs. */
    public static void main(String[] args)throws IOException {
        check(args.length<=1,"usage: Mapping [A|B|C|D|E|F|G]");Mode mode=args.length==0?Mode.C:Mode.valueOf(args[0]);Scanner in=new Scanner(new BufferedInputStream(System.in)).useLocale(Locale.ROOT);
        double[] start={in.nextDouble(),in.nextDouble(),in.nextDouble()},origin={in.nextDouble(),in.nextDouble()};int has=in.nextInt();check(has==0||has==1,"anchor flag");double[] anchor=has==0?null:new double[]{in.nextDouble(),in.nextDouble(),in.nextDouble()};Session s=new Session(mode,start,origin);
        while(in.hasNext()){int m=in.nextInt(),k=in.nextInt();check(m>=0&&k>=0,"negative frame size");double[][] motion=new double[m][3];for(int i=0;i<m;i++)for(int j=0;j<3;j++)motion[i][j]=in.nextDouble();Beam[] scan=new Beam[k];for(int i=0;i<k;i++)scan[i]=new Beam(in.nextDouble(),in.nextDouble(),in.nextDouble());s.accept(new Frame(motion,scan));}
        Result r=s.finish(anchor);PrintWriter out=new PrintWriter(new BufferedWriter(new OutputStreamWriter(System.out)));out.println(r.track.length+" "+r.matches+" "+(r.closed?1:0));for(double[] p:r.track)out.println(p[0]+" "+p[1]+" "+p[2]);for(int i=0;i<r.probability.length;i++)out.println(r.probability[i]+" "+(r.seen[i]?1:0));out.flush();
    }
}
