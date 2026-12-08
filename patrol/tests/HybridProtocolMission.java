package org.embeddedcars.patrol;
import java.io.*;
import java.util.Locale;
/** Actual K parser/controller exercised by the C host plant; no truth in Java. */
public final class HybridProtocolMission {
    static final BufferedReader in=new BufferedReader(new InputStreamReader(System.in));
    static int seq;
    static Frame send(String action)throws Exception{
        int n=++seq&65535;String c="K "+action;System.out.println(n+" "+c);System.out.flush();
        String line=in.readLine();if(line==null)throw new EOFException();return Frame.parse(line,n,c);
    }
    public static void main(String[] args)throws Exception{
        Frame f=send("S");for(int i=0;i<20&&!f.parked();i++)f=send("S");
        f=send("C 0 2");for(int i=0;i<20;i++)f=send("S");
        if(!f.parked()||!f.sonarStopOnly)throw new AssertionError("not ready");
        HybridSonar h=new HybridSonar(f);
        for(int i=0;i<45;i++){f=send("S");h.observe(f,f.boardMs);}
        h.start(f,f.boardMs,f.taskId,55);
        for(int i=0;i<1230&&h.running;i++){f=send(h.command);h.observe(f,f.boardMs);h.tick(f,f.boardMs);}
        for(int i=0;i<10;i++)f=send("S");
        if(h.running||!f.parked())throw new AssertionError("not parked");
        System.err.printf(Locale.ROOT,"{\"estimated_returned\":%b,\"views\":%d,\"frames\":%d,\"missing_scans\":%d}%n",
            h.returned,h.views,h.map.views(),h.missingScans);
    }
}
