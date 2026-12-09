package org.embeddedcars.patrol;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;
/** Deterministic estimator and winding tests; no scene geometry is supplied. */
public final class RobustSonarTest {
    static void check(boolean c,String why){if(!c)throw new AssertionError(why);}
    public static void main(String[] args){
        Mapping.Beam b=HybridSonar.robustBeam(0,new double[]{.50,.50,.51,.91});
        check(b.distance>.495&&b.distance<.53,"far outlier influence");
        check(b.quality>0&&b.quality<=1,"bounded positive evidence");
        b=HybridSonar.robustBeam(0,new double[]{Double.NaN,-1,2.1});
        check(b.quality==0&&!Double.isFinite(b.distance),"missing is not free space");
        b=HybridSonar.robustBeam(0,new double[]{.1,.3,.5,.7});
        check(b.quality>0&&b.quality<1,"variable valid measurements are downweighted, not a mission abort");
        Frame f=new Frame();f.full=f.imuReady=true;f.x=2000;f.y=1000;f.angle=17;f.applied="S";
        HybridSonar h=new HybridSonar(f,7);h.start(f,0,0,55);
        check(h.headings.length==9,"initial wall-seeking bearings");
        check(HybridSonar.RADIUS==.50&&HybridSonar.SEED==.40&&HybridSonar.BUDGET==240000&&HybridSonar.EXPLORE==180000,"authorized extended effort; spatial and protocol limits unchanged");
        h.issue('D',100);check(h.command.equals("D 1 100 55 0"),"no reverse or protection bypass");
        Set<Integer> bins=new HashSet<>();for(double x:h.headings)bins.add((int)Math.round(Math.toDegrees(x)));
        check(bins.size()==9,"unwrapped full sweep preserves both endpoints");
        System.out.println("RobustSonarTest PASS: estimator, missing data, winding, authorized expanded effort and unchanged command semantics");
    }
}
