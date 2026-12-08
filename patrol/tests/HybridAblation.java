package org.embeddedcars.patrol;
import java.io.*;
import java.nio.file.*;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

/** Development seeds 200..202; fixed stationary control and cumulative variants.
 * Ground truth is used by the simulated plant and metrics only. */
public final class HybridAblation {
    static HybridSonar manual(HybridSonarTest.Plant p,int variant){
        HybridSonar h=new HybridSonar(p.frame("S"),variant);
        p.manualStop(-.25,h);p.manualStop(0,h);return h;
    }
    static Mapping.Result stationary(HybridSonarTest.Plant p,int count){
        HybridSonar h=manual(p,0);int initial=h.map.views();
        // Cover azimuth uniformly while holding the same centre. Match the
        // number of accepted extra keyframes, not only requested positions.
        for(int k=1;k<=23&&h.map.views()-initial<count;k++){
            String command="A "+k+" 15 55 0";Frame f;
            do{f=p.frame(command);}while(f.state!=6);
            h.resetScan();for(int i=0;i<45;i++)h.observe(p.frame("S"),p.now);
        }
        return h.map.snapshot();
    }
    public static void main(String[] args)throws Exception{
        Path out=Paths.get(args[0]);Files.createDirectories(out.getParent());
        try(PrintWriter csv=new PrintWriter(Files.newBufferedWriter(out))){
            csv.println("variant,scene,seed,profile,views,manual_f1,static_f1,hybrid_f1,static_frames,hybrid_frames,static_certain,hybrid_certain,hybrid_false_free,max_radius_mm,return_mm,return_deg,contacts,estimated_returned,seconds");
            for(int v=0;v<=5;v++)for(int s=0;s<5;s++)for(int seed=200;seed<=202;seed++)for(boolean stress:new boolean[]{false,true}){
                double[][] walls=HybridSonarTest.scene(s);
                HybridSonarTest.Plant p=new HybridSonarTest.Plant(walls,seed,stress,false);
                HybridSonar h=manual(p,v);
                Mapping.Result before=h.map.snapshot();Frame f=p.frame("S");long start=p.now;
                h.start(f,p.now,0,55);
                for(int i=0;i<1230&&h.running;i++){f=p.frame(h.command);h.observe(f,p.now);h.tick(f,p.now);}
                p.frame("S");
                if(h.running)throw new AssertionError("nonterminal");
                Mapping.Result after=h.map.snapshot();
                Mapping.Result still=stationary(new HybridSonarTest.Plant(walls,seed,stress,false),after.track.length-before.track.length);
                double[] m0=HybridSonarTest.metrics(before,walls),m1=HybridSonarTest.metrics(after,walls),ms=HybridSonarTest.metrics(still,walls);
                csv.printf(Locale.ROOT,"%d,%s,%d,%s,%d,%.6f,%.6f,%.6f,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%d,%b,%.1f%n",
                    v,HybridSonarTest.NAMES[s],seed,stress?"stress":"nominal",h.views,m0[0],ms[0],m1[0],still.track.length,after.track.length,(int)ms[1],(int)m1[1],(int)m1[2],
                    p.maxRadius*1000,Math.hypot(p.x,p.y)*1000,Math.abs(Math.toDegrees(Mapping.wrap(p.a))),p.contacts,h.returned,(p.now-start)/1000.);
            }
        }
    }
}
