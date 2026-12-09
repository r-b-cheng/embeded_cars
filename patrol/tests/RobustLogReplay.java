package org.embeddedcars.patrol;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

/** Offline observer-only replay of existing DriveLog TSV. Never issues commands.
 * Replays a fixed real trajectory; it cannot evaluate counterfactual planning.
 * Selection is explicit by timestamp, or defaults to the last HYBRID session.
 */
public final class RobustLogReplay {
    static void map(Path path, Mapping.Result r) throws IOException {
        try(PrintWriter w=new PrintWriter(Files.newBufferedWriter(path,StandardCharsets.UTF_8))){
            w.println("x_m,y_m,probability,seen,occupancy");
            for(int y=0;y<Mapping.SIZE;y++)for(int x=0;x<Mapping.SIZE;x++){
                int k=y*Mapping.SIZE+x;
                w.printf(Locale.ROOT,"%.4f,%.4f,%.7f,%d,%d%n",r.origin[0]+(x+.5)*Mapping.CELL,
                    r.origin[1]+(y+.5)*Mapping.CELL,r.probability[k],r.seen[k]?1:0,r.occupancy(x,y));
            }
        }
    }
    public static void main(String[] args)throws Exception{
        if(args.length!=2&&args.length!=4)throw new IllegalArgumentException("usage: RobustLogReplay input.tsv output-dir [from-unix-ms to-unix-ms]");
        List<String> lines=Files.readAllLines(Paths.get(args[0]),StandardCharsets.UTF_8);
        Path out=Paths.get(args[1]);Files.createDirectories(out);
        long from=args.length==4?Long.parseLong(args[2]):-1,to=args.length==4?Long.parseLong(args[3]):Long.MAX_VALUE;
        if(from<0)for(String line:lines){String[] t=line.split("\\t",4);
            if(t.length==4&&t[2].equals("#HYBRID")&&t[3].contains("start manual mapping session"))from=Long.parseLong(t[0]);}
        if(from<0)throw new IllegalArgumentException("No HYBRID session marker; specify explicit start and end timestamps.");
        if(to<from)throw new IllegalArgumentException("end precedes start");
        HybridSonar old=null,now=null;double[] first=null,last=null;long lastMs=-1,lastBoard=-1;
        int parsed=0,bad=0,gaps=0,restarts=0;double length=0,turn=0;
        long[] stamps={-1,-1,-1};
        try(PrintWriter obs=new PrintWriter(Files.newBufferedWriter(out.resolve("observations.csv"),StandardCharsets.UTF_8));
            PrintWriter poses=new PrintWriter(Files.newBufferedWriter(out.resolve("odometry.csv"),StandardCharsets.UTF_8));
            PrintWriter warnings=new PrintWriter(Files.newBufferedWriter(out.resolve("warnings.txt"),StandardCharsets.UTF_8))){
            obs.println("phone_ms,board_ms,ray_stamp,channel,range_mm,ray_x_mm,ray_y_mm,ray_heading_deg,parked");
            poses.println("phone_ms,board_ms,x_m,y_m,yaw_rad,state,command");
            for(int n=0;n<lines.size();n++){
                String[] t=lines.get(n).split("\\t",4);if(t.length!=4||t[0].equals("phone_unix_ms"))continue;
                long ms;try{ms=Long.parseLong(t[0]);}catch(NumberFormatException ex){bad++;warnings.println("line "+(n+1)+": invalid timestamp");continue;}
                if(ms<from||ms>to)continue;
                if(t[2].equals("#GAP")){gaps++;warnings.println("logger gap: "+lines.get(n));continue;}
                if(t[2].startsWith("#"))continue;
                Frame f;try{f=Frame.parse(t[3],Integer.parseInt(t[1]),t[2]);}
                catch(RuntimeException ex){bad++;warnings.println("line "+(n+1)+": "+ex.getMessage());continue;}
                if(!f.full||f.rawSonar)continue;
                if(lastMs>=0&&(ms<lastMs||!Frame.continuesUptime(lastBoard,f.boardMs,ms-lastMs))){
                    restarts++;warnings.println("clock discontinuity at line "+(n+1)+"; select one continuous session before interpreting closure");
                }
                if(old==null){old=new HybridSonar(f,6);now=new HybridSonar(f,7);first=HybridSonar.pose(f);}
                // Both algorithms see exactly the same raw telemetry and time.
                old.observe(f,ms-from);now.observe(f,ms-from);
                double[] p=HybridSonar.pose(f);
                if(last!=null){length+=HybridSonar.dist(p,last);turn+=Math.abs(HybridSonar.wrap(p[2]-last[2]));}
                last=p;lastMs=ms;lastBoard=f.boardMs;parsed++;
                poses.printf(Locale.ROOT,"%d,%d,%.6f,%.6f,%.6f,%d,\"%s\"%n",ms,f.boardMs,p[0],p[1],p[2],f.state,t[2].replace("\"","\"\""));
                for(int i=0;i<3;i++){Frame.Ray ray=f.rays[i];if(ray==null||ray.stamp==stamps[i])continue;stamps[i]=ray.stamp;
                    obs.printf(Locale.ROOT,"%d,%d,%d,%d,%d,%d,%d,%d,%b%n",ms,f.boardMs,ray.stamp,i,ray.mm,ray.x,ray.y,ray.angle,f.parked());}
            }
        }
        if(old==null)throw new IllegalArgumentException("No supported full telemetry in selected interval");
        map(out.resolve("replay-v6.csv"),old.map.snapshot());map(out.resolve("replay-v7.csv"),now.map.snapshot());
        try(PrintWriter w=new PrintWriter(Files.newBufferedWriter(out.resolve("replay-summary.csv"),StandardCharsets.UTF_8))){
            w.println("frames,malformed_rows,gap_events,clock_discontinuities,estimated_path_m,estimated_turn_rad,estimated_end_distance_m,estimated_end_heading_deg,v6_keyframes,v7_keyframes");
            w.printf(Locale.ROOT,"%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%d,%d%n",parsed,bad,gaps,restarts,length,turn,
                HybridSonar.dist(first,last),Math.toDegrees(Math.abs(HybridSonar.wrap(last[2]-first[2]))),old.map.views(),now.map.views());
        }
        System.out.println("Observer-only replay complete. Closure is odometry self-consistency, NOT physical ground truth. See warnings.txt.");
    }
}
