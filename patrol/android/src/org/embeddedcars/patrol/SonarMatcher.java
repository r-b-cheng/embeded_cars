package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.HashSet;

/** Beam-aware planar-wall registration from raw sonar triples, NOT centre-ray
 * endpoints or thick occupancy shells. The reference is frozen at beginView().
 * A wall must explain all three distances with the cone's nearest-return model.
 * Short/occluded walls and inconsistent triples are rejected, not forced to fit.
 */
final class SonarMatcher {
    static final class Wall {
        final double theta, c, cx, cy, rangeVariance, angleVariance;
        Wall(double theta,double c,double cx,double cy,double rv,double av) {
            this.theta=theta;this.c=c;this.cx=cx;this.cy=cy;rangeVariance=rv;angleVariance=av;
        }
    }
    final ArrayList<Wall> reference=new ArrayList<>(), pending=new ArrayList<>();
    private final HashSet<Integer> used=new HashSet<>();
    int fits, rejected;
    void beginView() {
        // Keep a fixed-size history; current observations never enter their own
        // localization reference. This bounds work and preserves causality.
        reference.addAll(pending);pending.clear();used.clear();
        while(reference.size()>32)reference.remove(0);
    }
    static double secant(double normal,double beam) {
        double d=PoseFusion.wrap(normal-beam);
        double off=Math.max(0,Math.abs(d)-Math.toRadians(ActiveSonar.HIT_HALF));
        return 1/Math.cos(off);
    }
    /** Fit normal and perpendicular range with least squares. All inputs are
     * timestamped sensor-origin readings at one stopped chassis heading. */
    static Wall fit(ArrayList<ActiveSonar.Reading> r) {
        if(r.size()!=3)return null;
        double base=Math.toRadians(r.get(1).a),px=0,py=0;
        // Caller order is front/left/right on-device; use circular mean instead.
        double ux=0,uy=0;
        for(ActiveSonar.Reading a:r){
            if(!Double.isFinite(a.d)||!Double.isFinite(a.x)||!Double.isFinite(a.y)||!Double.isFinite(a.a)||a.d<200||a.d>3000)return null;
            px+=a.x/3;py+=a.y/3;ux+=Math.cos(Math.toRadians(a.a));uy+=Math.sin(Math.toRadians(a.a));
        }
        base=Math.atan2(uy,ux);
        double minAngle=Double.POSITIVE_INFINITY,maxAngle=Double.NEGATIVE_INFINITY;
        for(ActiveSonar.Reading a:r){double d=PoseFusion.wrap(Math.toRadians(a.a)-base);minAngle=Math.min(minAngle,d);maxAngle=Math.max(maxAngle,d);
            if(Math.hypot(a.x-px,a.y-py)>20)return null;}
        if(minAngle>Math.toRadians(-25)||maxAngle<Math.toRadians(25)||maxAngle-minAngle>Math.toRadians(80))return null;
        double best=Double.POSITIVE_INFINITY,bestTheta=0,bestDistance=0;
        int bestIndex=0;
        for(int k=-80;k<=80;k++){
            double normal=base+Math.toRadians(k*.25),nx=Math.cos(normal),ny=Math.sin(normal),num=0,den=0;
            for(ActiveSonar.Reading a:r){double s=secant(normal,Math.toRadians(a.a));
                double offset=nx*(a.x-px)+ny*(a.y-py);num+=s*(a.d+s*offset);den+=s*s;}
            double distance=num/den,error=0;
            for(ActiveSonar.Reading a:r){double prediction=(distance-nx*(a.x-px)-ny*(a.y-py))*secant(normal,Math.toRadians(a.a));
                double e=a.d-prediction;error+=e*e;}
            if(error<best){best=error;bestTheta=normal;bestDistance=distance;bestIndex=k;}
        }
        if(Math.abs(bestIndex)>=78||Math.sqrt(best/3)>15)return null;
        // Require beams on both sides outside the normal plateau: otherwise
        // orientation is unobservable. Fisher covariance with a 15 mm noise floor.
        double j00=0,j01=0,j11=0;boolean positive=false,negative=false;
        for(ActiveSonar.Reading a:r){
            double beam=Math.toRadians(a.a),delta=PoseFusion.wrap(bestTheta-beam),off=Math.abs(delta)-Math.toRadians(ActiveSonar.HIT_HALF);
            if(off>Math.toRadians(5)){positive|=delta>0;negative|=delta<0;}
            double s=secant(bestTheta,beam),eps=1e-4;
            double plus=(bestDistance-Math.cos(bestTheta+eps)*(a.x-px)-Math.sin(bestTheta+eps)*(a.y-py))*secant(bestTheta+eps,beam);
            double minus=(bestDistance-Math.cos(bestTheta-eps)*(a.x-px)-Math.sin(bestTheta-eps)*(a.y-py))*secant(bestTheta-eps,beam);
            double j=(plus-minus)/(2*eps);j00+=s*s;j01+=s*j;j11+=j*j;
        }
        double det=j00*j11-j01*j01;
        if(!positive||!negative||det<1)return null;
        double rv=Math.max(225,225*j11/det),av=Math.max(Math.pow(Math.toRadians(.6),2),225*j00/det);
        if(av>Math.pow(Math.toRadians(5),2))return null;
        return new Wall(bestTheta,bestDistance+Math.cos(bestTheta)*px+Math.sin(bestTheta)*py,px,py,rv,av);
    }
    int correct(PoseFusion pose,ArrayList<ActiveSonar.Reading> raw) {
        ArrayList<ActiveSonar.Reading> transformed=new ArrayList<>();
        for(ActiveSonar.Reading r:raw)transformed.add(pose.transform(r));
        Wall current=fit(transformed);
        if(current==null){rejected++;return 0;}
        fits++;
        Wall chosen=null;int index=-1;double score=Double.POSITIVE_INFINITY;
        for(int i=0;i<reference.size();i++){
            Wall old=reference.get(i);
            if(used.contains(i)||Math.hypot(old.cx-current.cx,old.cy-current.cy)>600)continue;
            double angle=PoseFusion.wrap(old.theta-current.theta);
            double distance=(old.c-Math.cos(old.theta)*current.cx-Math.sin(old.theta)*current.cy)
                -(current.c-Math.cos(current.theta)*current.cx-Math.sin(current.theta)*current.cy);
            if(Math.abs(angle)>Math.toRadians(10)||Math.abs(distance)>150)continue;
            double cost=angle*angle/(old.angleVariance+current.angleVariance+pose.covariance[2][2])
                +distance*distance/(old.rangeVariance+current.rangeVariance+pose.positionSigma()*pose.positionSigma());
            if(cost<score){chosen=old;index=i;score=cost;}
        }
        int count=0;
        if(chosen!=null&&score<9.21){
            double residualAngle=PoseFusion.wrap(chosen.theta-current.theta);
            double av=2*(chosen.angleVariance+current.angleVariance);
            // Reference and current walls share earlier odometry. Inflate noise;
            // do not nudge a good estimate for a sub-resolution discrepancy.
            if(Math.abs(residualAngle)>Math.sqrt(av))
                if(pose.update(residualAngle,new double[]{0,0,1},av))count++;
            transformed.clear();for(ActiveSonar.Reading r:raw)transformed.add(pose.transform(r));
            current=fit(transformed);
            if(current!=null){
                double nx=Math.cos(chosen.theta),ny=Math.sin(chosen.theta);
                double measured=current.c-Math.cos(current.theta)*current.cx-Math.sin(current.theta)*current.cy;
                double predicted=chosen.c-nx*current.cx-ny*current.cy;
                double rv=2*(chosen.rangeVariance+current.rangeVariance)+625;
                if(Math.abs(measured-predicted)>Math.sqrt(rv)){
                    double leverX=current.cx-pose.x,leverY=current.cy-pose.y;
                    if(pose.update(measured-predicted,new double[]{-nx,-ny,nx*leverY-ny*leverX},rv))count++;
                }
            }
            used.add(index);
        }
        // Rebuild the feature at the corrected pose; commit only at next view.
        transformed.clear();for(ActiveSonar.Reading r:raw)transformed.add(pose.transform(r));
        Wall saved=fit(transformed);if(saved!=null)pending.add(saved);
        return count;
    }
}
