package org.embeddedcars.patrol;

import java.io.*;
import java.nio.file.*;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;
import static org.embeddedcars.patrol.FixedRouteBench.*;

/** Experiment-only driver. Reuses the original plant, local controller,
 * matched stationary control, and noise from FixedRouteBench. Controller receives
 * only Frame telemetry; truth remains in the plant/evaluator. Every failed route
 * is retained. Optional stationaryStrategy isolates estimator vs planner changes.
 */
public final class RobustRouteBench {
    static int strategy=7, stationaryStrategy=6;
    static Trial run(Scene scene,int seed,boolean stress,String group,int[] match,Path out,PrintWriter results,PrintWriter tasks)throws Exception{
        Plant p=new Plant(scene,seed,stress);HybridSonar h=new HybridSonar(p.frame("S"),group.equals("active")?strategy:group.equals("stationary")?stationaryStrategy:6);Trial t=new Trial();
        String tag=scene.name+"-"+seed+"-"+(stress?"stress":"nominal")+"-"+protocol+"-"+group;
        for(int i=0;i<scene.targets.length;i++){
            p.phase=0;p.randomize(seed,10,i);
            if(!p.operatorTo(scene.targets[i])){t.complete=false;break;}
            p.stopRecord(i,scene.targets[i]);t.manualStops++;
            t.maxRouteError=Math.max(t.maxRouteError,d(p.truth,scene.targets[i]));
            p.echo=random(seed,20,i);
            if(protocol.equals("legacy7"))p.scanLegacy(h);else p.scanLive(h);
            int point=scene.checkpoints[i];
            if(point>0){
                // Capture the same feature map before and after the scheduled scan.
                // Snapshotting does not feed truth or change commands.
                writeMap(out.resolve(tag+"-cp"+point+"-before.bin"),h.map.snapshot());
                if(!group.equals("manual")){
                    local(p,h,t,seed,point,i,group,match==null?-1:match[point],tasks);
                    writeMap(out.resolve(tag+"-cp"+point+"-after.bin"),h.map.snapshot());
                    if(p.hit||!t.complete){t.complete=false;break;}
                }
            }
            if(p.hit){t.complete=false;break;}
        }
        t.complete=t.complete&&t.manualStops==scene.targets.length&&!p.hit;
        Mapping.Result r=h.map.snapshot();
        writeMap(out.resolve(tag+".bin"),r);
        writeTrace(out.resolve(tag+"-stops.csv"),p.stops,"index,target_x,target_y,target_yaw,true_x,true_y,true_yaw,est_x,est_y,est_yaw");
        if(seed==100||seed==1000)writeTrace(out.resolve(tag+"-trace.csv"),p.trace,"t,true_x,true_y,true_yaw,est_x,est_y,est_yaw,phase,checkpoint");
        results.printf(Locale.ROOT,"%s,%d,%s,%s,%s,%b,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f%n",
            scene.name,seed,stress?"stress":"nominal",protocol,group,t.complete,t.manualStops,scene.targets.length,p.contacts,
            h.map.views(),t.extraFrames,t.started,t.estimatedReturns,t.trueReturns,t.assists,
            t.maxRouteError,t.maxRadius,p.manualLength,p.extraLength,p.rejoinLength,p.manualTime/1000.,(p.extraTime+p.rejoinTime)/1000.);
        return t;
    }
    public static void main(String[] args)throws Exception{
        Scene scene=new Scene(Paths.get(args[0]));Path out=Paths.get(args[1]);Files.createDirectories(out);
        int first=Integer.parseInt(args[2]),count=Integer.parseInt(args[3]);protocol=args[4];strategy=Integer.parseInt(args[5]);stationaryStrategy=args.length>6?Integer.parseInt(args[6]):6;
        if(!protocol.equals("live3")&&!protocol.equals("legacy7"))throw new IllegalArgumentException("protocol");
        try(PrintWriter results=new PrintWriter(Files.newBufferedWriter(out.resolve("runs.csv")));
            PrintWriter tasks=new PrintWriter(Files.newBufferedWriter(out.resolve("tasks.csv")))){
            results.println("scene,seed,profile,protocol,group,completed,manual_stops,planned_stops,contacts,frames,extra_frames,tasks_started,estimated_returns,true_returns,assists,max_route_error_m,max_radius_m,manual_length_m,extra_length_m,rejoin_length_m,manual_seconds,extra_seconds");
            tasks.println("scene,seed,profile,protocol,group,checkpoint,op,clearance_m,started,matched_target,extra_frames,estimated_return,true_return,return_mm,return_deg,max_radius_m,extra_length_m,extra_seconds,rejoin_length_m,rejoin_seconds,rejoined,status");
            for(boolean stress:new boolean[]{false,true})for(int seed=first;seed<first+count;seed++){
                run(scene,seed,stress,"manual",null,out,results,tasks);
                Trial active=run(scene,seed,stress,"active",null,out,results,tasks);
                run(scene,seed,stress,"stationary",active.extraAt,out,results,tasks);
                results.flush();tasks.flush();
                System.out.println(scene.name+" "+protocol+" "+seed+" "+(stress?"stress":"nominal")+" complete");
            }
        }
    }
}
