package org.embeddedcars.mapnav;
import java.io.*;
import java.nio.charset.StandardCharsets;
/** Line bridge for the evaluator; controller sees only telemetry and the supplied known map. */
public final class HostRunner {
 public static void main(String[] args)throws Exception{
  if(args.length!=6)throw new IllegalArgumentException("map.nav sx sy yaw gx gy");
  NavMap map;try(Reader r=new InputStreamReader(new FileInputStream(args[0]),StandardCharsets.UTF_8)){map=NavMap.read(r);}
  Navigator n=new Navigator(map,Double.parseDouble(args[1]),Double.parseDouble(args[2]),Double.parseDouble(args[3]),Double.parseDouble(args[4]),Double.parseDouble(args[5]));
  BufferedReader in=new BufferedReader(new InputStreamReader(System.in,StandardCharsets.UTF_8));String line;
  while((line=in.readLine())!=null){
   try{String[] fields=line.split(" ");Wire f=new Wire(line,Integer.parseInt(fields[1]));String command=n.step(f);
    System.out.printf(java.util.Locale.ROOT,"%s|%s|%.3f %.3f %.7f|%d %d %d %d|%s\n",command,n.finished?"done":n.failed?"failed":"running",n.x,n.y,n.heading,n.scans,n.corrections,n.replans,n.recoveries,n.status);
    System.out.flush();
   }catch(RuntimeException ex){System.out.println("S|failed|0 0 0|0 0 0 0|"+ex.toString());System.out.flush();}
  }
 }
}
