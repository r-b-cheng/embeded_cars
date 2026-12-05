package org.embeddedcars.mapnav;
import java.io.*;
import java.util.*;
public final class HostTest {
 public static void main(String[] args)throws Exception{
  double[][] edges={{0,0,4000,0},{4000,0,4000,4000},{4000,4000,0,4000},{0,4000,0,0}};
  NavMap m=new NavMap(40,40,100,0,0,new byte[1600],edges,"test",100,200);
  assert m.free(1000,1000);assert !m.free(100,100);
  assert !m.free(Double.NaN,1000);assert !m.free(Double.POSITIVE_INFINITY,1000);
  // Bounded recovery from nominal margin infringement remains inside hard margin.
  assert m.visible(280,500,450,500);assert !m.visible(160,500,450,500);
  byte[] unknown=new byte[1600];unknown[20*40+20]=-1;
  NavMap u=new NavMap(40,40,100,0,0,unknown,edges,"unknown",100,200);
  assert !u.free(1900,2050);assert !u.visible(600,1900,3400,1900);
  assert Double.isNaN(u.range(1000,2050,0,Math.toRadians(7.5),4000));
  // Parallel corridor geometry preserves reachability without grid corner heuristics.
  double[][] corridor={{0,0,4000,0},{4000,0,4000,1000},{4000,1000,0,1000},{0,1000,0,0}};
  NavMap cm=new NavMap(40,10,100,0,0,new byte[400],corridor,"corridor",100,200);
  assert cm.visible(500,450,3500,550);assert !cm.plan(500,500,3500,500).isEmpty();
  ArrayList<double[]> p=m.plan(600,600,3400,3400);assert !p.isEmpty();assert m.visible(600,600,3400,3400);
  assert Math.abs(m.range(1000,1000,0,Math.toRadians(7.5),4000)-3000)<1e-6;
  assert Math.abs(m.range(1000,1000,Math.PI/2,Math.toRadians(7.5),4000)-3000)<1e-6;
  assert Double.isNaN(m.range(1000,1000,0,0.1,2000));
  m.addTemporary(2000,2000,0);assert !m.visible(600,600,3400,3400);p=m.plan(600,600,3400,3400);assert !p.isEmpty();
  m.expire(8001);assert m.visible(600,600,3400,3400);
  assert Wire.age(10,0xfffffff0L)==26;
  try{new Wire("N 0",0);throw new AssertionError("truncated");}catch(IllegalArgumentException expected){}
  try{NavMap.read(new StringReader("MAPNAV 1\nx\n999 999 100 0 0 100 200\n"));throw new AssertionError("oversized");}catch(IOException expected){}
  for(int i=0;i<100;i++){
   double a=-Math.PI+i*2*Math.PI/100;
   double d=m.range(2000,2000,a,Math.toRadians(7.5),4000);
   assert Double.isFinite(d)&&d>=1999&&d<=2829;
  }
  String[] frame=new String[50];Arrays.fill(frame,"0");frame[0]="N";
  frame[22]="-1";frame[30]="60";frame[31]="100";
  for(int i=33;i<40;i++)frame[i]="-1";
  new Wire(String.join(" ",frame),0);
  for(int k:new int[]{2,3,22,33,40}){
   String old=frame[k];frame[k]="4294967296";
   try{new Wire(String.join(" ",frame),0);throw new AssertionError("integer narrowing accepted");}catch(IllegalArgumentException expected){}
   frame[k]=old;
  }
  // IMU loss at DONE must cancel, then use a NEW scan task ID after S.
  frame[11]="1";Navigator nav=new Navigator(m,600,600,0,3400,3400);
  assert nav.step(new Wire(String.join(" ",frame),0)).equals("Q 1");
  frame[2]="6";frame[5]="1";frame[4]="100";frame[11]="0";
  assert nav.step(new Wire(String.join(" ",frame),0)).equals("S");
  frame[2]="0";frame[4]="200";frame[11]="1";frame[12]="200";
  assert nav.step(new Wire(String.join(" ",frame),0)).equals("Q 2");
  assert nav.recoveries==1;
  System.out.println("host map/planner/cone/temporary-obstacle/protocol/recovery tests passed");
 }
}
