package org.embeddedcars.patrol;

/** Map-only yaw observations, in degrees. Motors, gyro integration and MCU targets are untouched. */
final class HeadingCorrection {
    private static final double TRACK_MM = 135; // Assembled chassis, firmware/calibration.h.
    private Frame previous;
    // Keep comparable forward, reverse and pivot evidence separate across short button presses.
    private final MotionWindow[] windows={new MotionWindow(),new MotionWindow(),new MotionWindow(),new MotionWindow()};
    private final WallView[] views = {new WallView(), new WallView(), new WallView()};
    private final long[] wallStamps = {-1,-1,-1};

    private static final class MotionWindow {
        int leftTicks,rightTicks;
        double wheelDifference,imuTurn,previousResidual;
        long lastMs=-1;
        void clear() {
            leftTicks=rightTicks=0; wheelDifference=imuTurn=previousResidual=0;lastMs=-1;
        }
        double add(long now,int dl,int dr,double difference,double yaw) {
            if(lastMs>=0 && ((now-lastMs)&0xffffffffL)>12000) clear();
            lastMs=now;leftTicks+=dl;rightTicks+=dr;wheelDifference+=difference;imuTurn+=yaw;
            if (leftTicks+rightTicks<24) return 0;
            double residual=Math.toDegrees(wheelDifference/TRACK_MM)-imuTurn;
            boolean credible=leftTicks>=5 && rightTicks>=5 && Math.abs(residual)<=12;
            leftTicks=rightTicks=0; wheelDifference=imuTurn=0;
            double correction=0;
            if (credible && Math.abs(residual)>2 && residual*previousResidual>0 &&
                Math.abs(residual-previousResidual)<=5)
                correction=Math.max(-1.5,Math.min(1.5,.2*(residual+previousResidual)/2));
            previousResidual=credible && Math.abs(residual)>2 ? residual : 0;
            return correction;
        }
    }

    void resetWalls() {
        for (WallView view : views) view.clear();
        java.util.Arrays.fill(wallStamps,-1);
    }
    void reset() {
        previous=null;
        for(MotionWindow w:windows)w.clear();
        resetWalls();
    }
    double wheels(Frame f) {
        Frame p=previous;
        previous=f;
        if (p==null || !p.full || !f.full || !p.imuFresh() || !f.imuFresh() ||
            p.fault!=0 || f.fault!=0 || p.state!=1 || f.state!=1) return 0;
        int left=Integer.signum(f.pwmL),right=Integer.signum(f.pwmR);
        if(left==0 || right==0 || left!=Integer.signum(p.pwmL) || right!=Integer.signum(p.pwmR))return 0;
        long dt=(f.boardMs-p.boardMs)&0xffffffffL;
        if(dt==0)return 0;
        MotionWindow w=windows[(left>0?2:0)+(right>0?1:0)];
        long dl=(f.pulses-p.pulses)&0xffffffffL,dr=(f.rightPulses-p.rightPulses)&0xffffffffL;
        long ml=(f.travel-p.travel)&0xffffffffL,mr=(f.rightTravel-p.rightTravel)&0xffffffffL;
        // Reject reset, stale and inconsistent intervals. Do not assign a sign to coast or hand pushing.
        if(dt>550 || dl>dt/10+3 || dr>dt/10+3 ||
           Math.abs(ml-dl*10.42)>2+dl || Math.abs(mr-dr*10.42)>2+dr){
            w.clear();return 0;
        }
        return w.add(f.boardMs,(int)dl,(int)dr,right*mr-left*ml,Grid.wrap(f.headingDegrees()-p.headingDegrees()));
    }

    double wall(int sector,long stamp,SonarWalls.Hit hit,SonarWalls.Segment landmark) {
        if (wallStamps[sector]==stamp) return 0;
        if(wallStamps[sector]>=0 && ((stamp-wallStamps[sector])&0xffffffffL)>4000)views[sector].clear();
        wallStamps[sector]=stamp;
        return views[sector].add(hit,landmark);
    }

    /** Compare a newly observed tangent with an older finite wall; do not derive
     * orientation from one range, collinear viewpoints at one spot, or a corner. */
    private static final class WallView {
        SonarWalls.Segment reference;
        final double[] x=new double[6], y=new double[6];
        double ox,oy, firstAlong, lastAlong, low,high;
        int count;
        void clear() { reference=null; count=0; }
        double add(SonarWalls.Hit h,SonarWalls.Segment wall) {
            if (wall==null || h==null) { clear(); return 0; }
            if (reference!=null) {
                // Freeze the physical span available before this view started.
                double u=reference.along(h);
                if (Math.abs(reference.tx*wall.ty-reference.ty*wall.tx)>.09 ||
                    Math.abs(reference.residual(h))>95 || u<low-20 || u>high+20 ||
                    (count>1 && (u-lastAlong)*(lastAlong-firstAlong)<-1000)) clear();
            }
            if (reference==null) {
                reference=wall;low=wall.low;high=wall.high;firstAlong=wall.along(h);
            } else if (Math.hypot(h.ox-ox,h.oy-oy)<75 ||
                       Math.abs(reference.along(h)-lastAlong)<50) return 0;
            ox=h.ox;oy=h.oy;lastAlong=reference.along(h);
            x[count]=h.x;y[count]=h.y;count++;
            if (count<4) return 0;
            double span=Math.abs(lastAlong-firstAlong);
            if(span<300 && count<x.length)return 0;
            if(span<300){clear();return 0;}
            double mx=0,my=0;
            for(int i=0;i<count;i++){mx+=x[i];my+=y[i];}
            mx/=count;my/=count;
            double xx=0,yy=0,xy=0;
            for(int i=0;i<count;i++){
                double a=x[i]-mx,b=y[i]-my;xx+=a*a;yy+=b*b;xy+=a*b;
            }
            double tangent=.5*Math.atan2(2*xy,xx-yy);
            double error=Math.IEEEremainder(Math.toDegrees(Math.atan2(reference.ty,reference.tx)-tangent),180);
            double worst=0;
            for(int i=0;i<count;i++)
                worst=Math.max(worst,Math.abs(-(x[i]-mx)*Math.sin(tangent)+(y[i]-my)*Math.cos(tangent)));
            clear();
            if(worst>18 || Math.abs(error)<2 || Math.abs(error)>12) return 0;
            return Math.max(-2,Math.min(2,.35*error));
        }
    }
}
