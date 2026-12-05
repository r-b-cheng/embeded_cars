package org.embeddedcars.mapnav;

/** Versioned, bounded telemetry shared by Android and the JVM acceptance runner. */
public final class Wire {
    public static final int[] BEARINGS={-35000,-23000,-12000,0,12000,23000,35000};
    public static final int IDLE=0,PREPARE=1,DRIVE=2,TURN=3,SETTLE=4,SCAN=5,DONE=6,WAIT_RANGE=7,BLOCKED=8,FAULT=9;
    public final long seq,now,task,leftTicks,rightTicks,imuStamp,scanId,scanStamp,frontStamp,maxTick,maxLoopUs;
    public final int state,fault,pwmL,pwmR,front,servo;
    public final long misses;
    public final boolean imuReady,scanComplete;
    public final double x,y,yaw,travel,scanX,scanY,scanYaw,sensorX,radius;
    public final int[] ranges=new int[7],quality=new int[7];
    public Wire(String line,int expectedSeq) {
        if(line==null || line.length()>895) throw new IllegalArgumentException("missing/oversized telemetry");
        String[] t=line.trim().split(" ",-1);
        if(t.length!=50 || !t[0].equals("N")) throw new IllegalArgumentException("requires map_nav N firmware (50 fields)");
        long[] v=new long[49];
        for(int i=1;i<50;i++) { if(t[i].isEmpty()) throw new IllegalArgumentException("empty field"); v[i-1]=Long.parseLong(t[i]); }
        seq=v[0]; if(seq!=expectedSeq || seq<0 || seq>65535) throw new IllegalArgumentException("response sequence mismatch");
        state=integer(v[1],0,9);fault=integer(v[2],0,12);
        now=u32(v[3]);task=v[4]; if(task<0||task>65535) throw new IllegalArgumentException("task range");
        x=bounded(v[5],1e6);y=bounded(v[6],1e6);yaw=bounded(v[7],180001)*Math.PI/180000.0;
        leftTicks=u32(v[8]);rightTicks=u32(v[9]);imuReady=flag(v[10]);imuStamp=u32(v[11]);
        pwmL=(int)bounded(v[12],100);pwmR=(int)bounded(v[13],100);travel=bounded(v[14],1e8);
        scanId=u32(v[15]);scanComplete=flag(v[16]);scanStamp=u32(v[17]);
        scanX=bounded(v[18],1e6);scanY=bounded(v[19],1e6);scanYaw=bounded(v[20],180001)*Math.PI/180000.0;
        front=integer(v[21],-1,4000);frontStamp=u32(v[22]);servo=(int)bounded(v[23],35000);maxTick=u32(v[24]);
        misses=u32(v[28]);sensorX=bounded(v[29],1000);radius=bounded(v[30],1000);maxLoopUs=u32(v[31]);
        if(front!=-1 && (front<20||front>4000)) throw new IllegalArgumentException("front range");
        for(int i=0;i<7;i++) {
            ranges[i]=integer(v[32+i],-1,4000);quality[i]=integer(v[39+i],0,3);
            if((ranges[i]!=-1&&(ranges[i]<20||ranges[i]>4000))||quality[i]<0||quality[i]>3)
                throw new IllegalArgumentException("scan range/quality");
            if((ranges[i]<0)!=(quality[i]==0)) throw new IllegalArgumentException("scan quality inconsistent");
        }
    }
    private static int integer(long x,int lo,int hi){if(x<lo||x>hi)throw new IllegalArgumentException("integer range");return (int)x;}
    private static long u32(long x){if(x<0||x>0xffffffffL)throw new IllegalArgumentException("uint32 range");return x;}
    private static double bounded(long x,double bound){if(Math.abs((double)x)>bound)throw new IllegalArgumentException("field range");return x;}
    private static boolean flag(long x){if(x!=0&&x!=1)throw new IllegalArgumentException("flag range");return x!=0;}
    public static long age(long now,long then){return (now-then)&0xffffffffL;}
}
