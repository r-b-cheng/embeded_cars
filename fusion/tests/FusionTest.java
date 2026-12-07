package org.embeddedcars.patrol;
import java.util.ArrayList;
public final class FusionTest {
    static void check(boolean v,String m){if(!v)throw new AssertionError(m);}
    static void near(double a,double b){check(Math.abs(a-b)<1e-6,a+" != "+b);}
    public static void main(String[] args) {
        PoseFusion p=new PoseFusion();p.reset(0,0,179,0xfffffff0L);
        check(p.predict(10,0,-179,84),"clock wrap");near(p.x,10);
        check(!p.predict(10,0,-179,80),"reject stale sample");
        double old=p.covariance[0][0];check(p.predict(10,0,-179,84),"duplicate");near(old,p.covariance[0][0]);
        check(!p.predict(Double.NaN,0,0,184),"NaN");
        p=new PoseFusion();p.reset(0,0,0,0);p.predict(200,0,0,100);
        double y=p.covariance[1][1];
        check(p.update(50,new double[]{1,0,0},2500),"normal constraint");
        near(p.y,0);near(p.covariance[1][1],y);check(p.x>200,"correction sign");
        double x=p.x;check(!p.update(2000,new double[]{1,0,0},2500),"NIS gate");near(x,p.x);
        for(int i=0;i<300;i++)p.update(1,new double[]{.6,.8,.1},2500);
        double[][] c=p.covariance;
        for(int i=0;i<3;i++)check(c[i][i]>0&&Double.isFinite(c[i][i]),"finite covariance");
        check(c[0][0]*c[1][1]-c[0][1]*c[1][0]>0,"PSD 2x2");
        double det=c[0][0]*(c[1][1]*c[2][2]-c[1][2]*c[2][1])-c[0][1]*(c[1][0]*c[2][2]-c[1][2]*c[2][0])+c[0][2]*(c[1][0]*c[2][1]-c[1][1]*c[2][0]);
        check(det>0,"PSD 3x3");
        ActiveSonar.LocalMap m=new ActiveSonar.LocalMap();SonarMatcher ref=new SonarMatcher();
        ArrayList<ActiveSonar.Reading> rays=new ArrayList<>();rays.add(new ActiveSonar.Reading(60,0,0,1000));
        m.integrate(rays,0,0,0);check(ref.reference.size()==0&&ref.correct(p,rays)==0,"old empty map cannot self-match");
        ArrayList<ActiveSonar.Reading> plane=new ArrayList<>();
        for(int angle:new int[]{-35,0,35})plane.add(new ActiveSonar.Reading(0,0,angle,1000*SonarMatcher.secant(0,Math.toRadians(angle))));
        SonarMatcher.Wall wall=SonarMatcher.fit(plane);check(wall!=null,"planar fit");near(wall.c,1000);near(wall.theta,0);
        plane.set(2,new ActiveSonar.Reading(0,0,35,1600));check(SonarMatcher.fit(plane)==null,"switched reflector rejected");
        Frame f=ActiveSonarTest.frame();f.hasPreciseHeading=true;f.preciseHeading=12.345;near(f.headingDegrees(),12.345);
        ActiveSonar a=new ActiveSonar(f,0,0);f.boardMs=2000;a.tick(f,2000);check(!a.running&&a.command.equals("S"),"long gap stops task");
        System.out.println("Fusion regression passed: time wrap/stale/duplicates/NaN/normal-only/NIS/Joseph/old-map/fine-yaw/stop");
    }
}
