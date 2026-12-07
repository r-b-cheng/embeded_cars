package org.embeddedcars.patrol;
import java.io.*;
import java.nio.file.*;
import java.util.*;
/** Equal-input estimator experiment. Ground truth enters ONLY scoring methods;
 * PoseFusion/SonarMatcher/LocalMap see only the MCU estimates and sonar ranges. */
public final class FusionReplay {
    static final class Estimator {
        final ActiveSonar.LocalMap map=new ActiveSonar.LocalMap();
        final PoseFusion pose=new PoseFusion();
        final SonarMatcher reference=new SonarMatcher();
        final ArrayList<ActiveSonar.Reading> batch=new ArrayList<>();
        final boolean fusion; double x,y,a,sse,maxError;int n,updates;long maxCpu;
        Estimator(boolean f){fusion=f;}
        void predict(double x,double y,double a,long t){
            this.x=x;this.y=y;this.a=a;
            if(!pose.predict(x,y,a,t))throw new IllegalStateException("input time or pose");
        }
        void begin(){reference.beginView();}
        void reading(double range,double servo){
            if(range<20||range>ActiveSonar.RANGE)return;
            double h=Math.toRadians(a);
            batch.add(new ActiveSonar.Reading(x+60*Math.cos(h),y+60*Math.sin(h),a+servo,range));
        }
        void flush(){
            long start=System.nanoTime();
            if(fusion)updates+=reference.correct(pose,batch);
            ArrayList<ActiveSonar.Reading> mapped=new ArrayList<>();
            for(ActiveSonar.Reading r:batch)mapped.add(fusion?pose.transform(r):r);
            map.integrate(mapped,fusion?pose.x:x,fusion?pose.y:y,fusion?pose.degrees():a);
            batch.clear();maxCpu=Math.max(maxCpu,System.nanoTime()-start);
        }
        void score(double trueX,double trueY){
            double e=Math.hypot((fusion?pose.x:x)-trueX,(fusion?pose.y:y)-trueY);sse+=e*e;maxError=Math.max(maxError,e);n++;
        }
    }
    static double wallDistance(double x,double y,double[] w){
        double dx=w[2]-w[0],dy=w[3]-w[1],u=Math.max(0,Math.min(1,((x-w[0])*dx+(y-w[1])*dy)/(dx*dx+dy*dy)));
        return Math.hypot(x-w[0]-u*dx,y-w[1]-u*dy);
    }
    static double[] metrics(ActiveSonar.LocalMap map,ArrayList<double[]> walls){
        ArrayList<double[]> predicted=new ArrayList<>(),truth=new ArrayList<>();int tp=0,covered=0;
        for(int i=0;i<map.evidence.length;i++)if(map.evidence[i]>=ActiveSonar.OCC){double x=ActiveSonar.LocalMap.x(i),y=ActiveSonar.LocalMap.y(i);if(Math.hypot(x,y)<=2500)predicted.add(new double[]{x,y});}
        for(double[] w:walls){int n=(int)Math.ceil(Math.hypot(w[2]-w[0],w[3]-w[1])/50);for(int j=0;j<=n;j++){double x=w[0]+(w[2]-w[0])*j/n,y=w[1]+(w[3]-w[1])*j/n;if(Math.hypot(x,y)<=2500)truth.add(new double[]{x,y});}}
        for(double[] q:predicted)for(double[] w:walls)if(wallDistance(q[0],q[1],w)<=100){tp++;break;}
        for(double[] t:truth)for(double[] q:predicted)if(Math.hypot(t[0]-q[0],t[1]-q[1])<=100){covered++;break;}
        double p=predicted.isEmpty()?0:(double)tp/predicted.size(),r=truth.isEmpty()?0:(double)covered/truth.size();
        return new double[]{p,r,p+r==0?0:2*p*r/(p+r),predicted.size()};
    }
    public static void main(String[] args)throws Exception {
        BufferedReader input=new BufferedReader(new InputStreamReader(System.in,"UTF-8"));
        Estimator[] modes=null;ArrayList<double[]> walls=new ArrayList<>();String scene="",profile="";int seed=0;
        double tx=0,ty=0;String line;
        while((line=input.readLine())!=null){String[] t=line.split(" ");
            switch(t[0]){
            case "C": scene=t[1];profile=t[2];seed=Integer.parseInt(t[3]);walls.clear();modes=new Estimator[]{new Estimator(false),new Estimator(false),new Estimator(true)};break;
            case "W": walls.add(new double[]{Double.parseDouble(t[1]),Double.parseDouble(t[2]),Double.parseDouble(t[3]),Double.parseDouble(t[4])});break;
            case "P":
                long stamp=Long.parseLong(t[1]);
                modes[0].predict(Double.parseDouble(t[2]),Double.parseDouble(t[3]),Double.parseDouble(t[4]),stamp);
                for(int k=1;k<3;k++)modes[k].predict(Double.parseDouble(t[5]),Double.parseDouble(t[6]),Double.parseDouble(t[7]),stamp);
                tx=Double.parseDouble(t[8]);ty=Double.parseDouble(t[9]);
                for(Estimator e:modes)e.score(tx,ty);break;
            case "B":for(Estimator e:modes)e.begin();break;
            case "R":for(Estimator e:modes)e.reading(Double.parseDouble(t[1]),Double.parseDouble(t[2]));break;
            case "U":for(Estimator e:modes)e.flush();break;
            case "E":for(int k=0;k<3;k++){
                Estimator e=modes[k];double[] m=metrics(e.map,walls);
                double end=Math.hypot((e.fusion?e.pose.x:e.x)-tx,(e.fusion?e.pose.y:e.y)-ty);
                System.out.printf(Locale.ROOT,"%s,%s,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%.6f%n",scene,profile,seed,k,Math.sqrt(e.sse/e.n),e.maxError,end,m[0],m[1],m[2],e.updates,e.maxCpu/1e6);
                if(args.length>0&&seed==100){Path dir=Paths.get(args[0]);Files.createDirectories(dir);
                    try(DataOutputStream out=new DataOutputStream(Files.newOutputStream(dir.resolve(scene+"_"+profile+"_"+k+".grid")))){for(float v:e.map.evidence)out.writeFloat(v);}}
            }break;
            default:throw new IllegalArgumentException(line);
            }
        }
    }
}
