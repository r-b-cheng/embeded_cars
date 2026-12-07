package org.embeddedcars.patrol;
import java.io.*;
import java.nio.charset.StandardCharsets;
/** Actual controller/telemetry integration. No ground-truth input. */
public final class FusionMission {
    static final BufferedReader in=new BufferedReader(new InputStreamReader(System.in,StandardCharsets.US_ASCII));
    static int sequence;static String prefix="K ";
    static Frame send(String action)throws IOException {
        int id=++sequence&65535;String cmd=prefix+action;
        System.out.println(id+" "+cmd);System.out.flush();
        String response=in.readLine();if(response==null)throw new EOFException();
        return Frame.parse(response,id,cmd);
    }
    public static void main(String[] args)throws Exception {
        Frame f=send("Q");for(int i=0;i<20&&!f.parked();i++)f=send("S");
        f=send("C 0 1");prefix="P ";for(int i=0;i<20;i++)f=send("S");
        if(!ActiveSonar.ready(f))throw new AssertionError("not ready");
        ActiveSonar task=new ActiveSonar(f,f.boardMs,f.taskId);
        int requests=0;
        for(;requests<1000&&task.running;requests++){
            f=send(task.command);task.tick(f,f.boardMs);
        }
        for(int i=0;i<10;i++)f=send("S");
        if(task.running||!f.parked())throw new AssertionError("not stopped");
        System.err.printf(java.util.Locale.ROOT,"{\"returned\":%s,\"views\":%d,\"scans\":%d,\"estimated_x\":%.3f,\"estimated_y\":%.3f,\"sigma_mm\":%.3f,\"requests\":%d,\"corrections\":%d}%n",
            task.returned,task.views,task.map.independentViews,task.px,task.py,task.pose.positionSigma(),requests,task.pose.accepted);
    }
}
