package org.embeddedcars.patrol;
import java.io.*;
import java.nio.charset.StandardCharsets;

/** Host Java controller driving the existing compiled C firmware simulator
 * through exactly the K wire protocol used by the Android activity. */
public final class ActiveSonarProtocolTest {
    static final BufferedReader in=new BufferedReader(new InputStreamReader(System.in,StandardCharsets.US_ASCII));
    static int seq;
    static Frame send(String cmd)throws IOException{
        int id=++seq&65535;
        String wire="K "+cmd;
        System.out.println(id+" "+wire);System.out.flush();
        String line=in.readLine();
        if(line==null)throw new EOFException("firmware simulator disconnected");
        return Frame.parse(line,id,wire);
    }
    public static void main(String[] args)throws Exception{
        Frame f=send("Q");
        for(int i=0;i<20&&!f.parked();i++)f=send("S");
        f=send("C 0 1");
        for(int i=0;i<20;i++)f=send("S");
        if(!ActiveSonar.ready(f))throw new AssertionError("firmware not ready");
        ActiveSonar task=new ActiveSonar(f,f.boardMs,f.taskId);
        for(int i=0;i<1000&&task.running;i++){
            f=send(task.command);
            task.tick(f,f.boardMs);
        }
        for(int i=0;i<10;i++)f=send("S");
        System.err.println(task.summary().replace('\n',' '));
        System.err.printf(java.util.Locale.ROOT,"protocol final x=%d y=%d heading=%d views=%d returned=%s%n",
            f.x,f.y,f.angle,task.views,task.returned);
        if(!f.parked()||task.running)throw new AssertionError("controller failed to terminate safely");
        if(task.map.independentViews<3)throw new AssertionError("no valid mapping observations");
        if(!task.returned)throw new AssertionError("return failed: "+task.status);
        if(task.views<2)throw new AssertionError("no translated view");
    }
}
