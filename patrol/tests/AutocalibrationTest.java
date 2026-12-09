package org.embeddedcars.patrol;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;
/** Synthetic unit tests; known motion is used only to construct test inputs. */
public final class AutocalibrationTest {
 static void check(boolean ok,String message){if(!ok)throw new AssertionError(message);}
 static Mapping.Beam[] wall(double localNormal){
  double[] bearing={0,35,-35};Mapping.Beam[] b=new Mapping.Beam[3];
  for(int i=0;i<3;i++){double a=Math.toRadians(bearing[i]);double edge=Math.max(0,Math.abs(Mapping.wrap(localNormal-a))-Mapping.HALF);b[i]=new Mapping.Beam(a,.7/Math.cos(edge),1);}
  return b;
 }
 static SonarYawCalibration cycle(double measuredScale,int sign){
  SonarYawCalibration c=new SonarYawCalibration();double[] p={0,0,0};c.predict(p);c.observe(p,wall(0),true);
  for(int i=1;i<=180;i++){p=new double[]{0,0,Mapping.wrap(sign*i*Math.PI/90*measuredScale)};c.predict(p);}
  c.observe(p,wall(0),true);return c;
 }
 public static void main(String[] args){
  SonarYawCalibration cw=cycle(1.03,1),ccw=cycle(1.03,-1);
  check(cw.pairs==1&&ccw.pairs==1,"full-turn wall pair must be observed");
  check(Math.abs(cw.gain-1/1.03)<.002,"clockwise sensor-derived scale");
  check(Math.abs(ccw.gain-1/1.03)<.002,"counterclockwise sensor-derived scale");
  check(Math.abs(cw.gain-ccw.gain)<1e-8,"direction symmetry");
  check(Math.abs(cw.poseAt(cw.index())[2])<Math.toRadians(1),"replayed heading closes without pose snapping");
  SonarYawCalibration empty=new SonarYawCalibration();empty.predict(new double[]{0,0,0});
  check(!empty.observe(new double[]{0,0,0},new Mapping.Beam[0],true)&&empty.gain==1,"no echo does not invent calibration");
  Mapping.Live m=new Mapping.Live(new double[]{-4,-4});cw.accepted(m,wall(0));
  double[] before=m.snapshot().probability;cw.rebuildMap(m);
  check(Arrays.equals(before,m.snapshot().probability)&&m.views()==1,"rebuild reuses the same real evidence exactly once");
  Frame f=new Frame();f.full=f.imuReady=f.sonarEnabled=f.sonarStopOnly=true;f.applied="S";
  HybridSonar h=new HybridSonar(f,7);h.start(f,0,0,55);
  check(h.running&&h.calibrationSweep&&h.calibrationSeek,"active calibration starts");
  check(h.headings.length==9,"nine seek bearings, authorized extra exploration");
  check(HybridSonar.BUDGET==240000&&HybridSonar.EXPLORE==180000,"explicit expanded effort budget");
  h.issue('D',100);check(h.command.equals("D 1 100 55 0"),"unchanged command protocol, no protection bypass");
  HybridSonarTest.feedbackRegression();
  System.out.println("AutocalibrationTest PASS: signed scale, evidence replay, missing echoes, command semantics and IMU recovery");
 }
}
