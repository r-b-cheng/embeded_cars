package org.embeddedcars.sonarmapping;
import java.util.*;
import static org.embeddedcars.sonarmapping.Mapping.*;

public final class MappingTest {
    private static void require(boolean b,String m){if(!b)throw new AssertionError(m);}
    private static boolean near(double a,double b){return Math.abs(a-b)<1e-10;}
    private static final double[] START={0,0,0},ORIGIN={-4,-4};
    private static Frame frame(double l,double r,double yaw,Beam... scan){return new Frame(new double[][]{{l,r,yaw}},scan);}
    public static void main(String[] args){
        require(near(move(START,.2,0)[0],.2),"straight");require(near(move(START,0,Math.PI/2)[2],Math.PI/2),"pivot");require(near(wrap(Math.PI+.1),-Math.PI+.1),"wrap");
        require(Double.isNaN(Beam.fromEchoes(0,.4,.7).distance),"inconsistent echoes");require(near(Beam.fromEchoes(0,.6,.62,.61).distance,.61),"median");
        Session s=new Session(START,ORIGIN);s.accept(frame(0,0,0,new Beam(0,Double.NaN,1)));for(boolean v:s.snapshot().seen)require(!v,"timeout painted map");
        s.accept(frame(0,0,0,new Beam(0,.6,1)));Result a=s.snapshot();int count=0;for(int i=0;i<a.seen.length;i++)if(a.seen[i]){count++;require(ORIGIN[0]+(i%SIZE+.5)*CELL<=.8,"cleared behind hit");}require(count>0,"no painted cells");
        List<Frame> frames=Arrays.asList(frame(0,0,0,new Beam(0,.6,1)),frame(.3,.3,0,new Beam(0,.4,1)),frame(-.26,-.26,0,new Beam(0,.6,1)));
        for(Mode m:Mode.values()){
            Session live=new Session(m,START,ORIGIN);for(Frame f:frames)live.accept(f);Result batch=run(frames,m,START,START,ORIGIN),stream=live.finish(START);require(Arrays.equals(batch.probability,stream.probability)&&Arrays.deepEquals(batch.track,stream.track),"stream parity "+m);
            if(m==Mode.F||m==Mode.G){require(batch.closed,"closure "+m);require(Math.abs(batch.track[2][0])<.04,"endpoint not corrected");require(Arrays.equals(batch.track[0],START),"first pose moved");require(!live.finish(new double[]{4,0,0}).closed,"bad anchor accepted");require(near(live.snapshot().track[2][0],.04),"finish mutated session");}
            require(!live.finish(null).closed,"closed without anchor");
        }
        try{frame(.6,0,0);throw new AssertionError("invalid motion accepted");}catch(IllegalArgumentException expected){}
        System.out.println("Java smoke tests passed (motion, wrap, echo filter, timeout, occlusion, all modes, streaming, closure, invalid motion)");
    }
}
