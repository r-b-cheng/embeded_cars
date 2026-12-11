package org.embeddedcars.patrol;
import java.io.*;
import java.nio.file.*;
import java.util.*;
import org.embeddedcars.sonarmapping.Mapping;

public class BMapReplay {
    static Frame frame(String[] row) {
        return Frame.parse(row[3],Integer.parseInt(row[1]),row[2]);
    }
    static List<String[]> rows(Path session) throws Exception {
        List<String[]> out=new ArrayList<>();
        for(String s:Files.readAllLines(session.resolve("drive.tsv"))) {
            String[] row=s.split("\t",4);
            if(row.length==4 && row[2].startsWith("K ") && row[3].startsWith("T "))out.add(row);
        }
        return out;
    }
    static HybridSonar replay(List<String[]> rows) {
        HybridSonar h=new HybridSonar(frame(rows.get(0)));
        for(String[] row:rows)h.observe(frame(row),Long.parseLong(row[0]));
        return h;
    }
    static void verify(HybridSonar h,Path file) throws Exception {
        List<String> lines=Files.readAllLines(file.resolve("map.csv"));
        Mapping.Result r=h.map.snapshot(); int mismatch=0;
        for(int i=0;i<r.seen.length;i++) {
            String[] c=lines.get(i+1).split(",");
            if(Math.abs(Double.parseDouble(c[2])-r.probability[i])>0.000000051 ||
               (Integer.parseInt(c[3])!=0)!=r.seen[i])mismatch++;
        }
        System.out.printf("session=%s keyframes=%d grid_mismatches=%d%n",file,h.map.views(),mismatch);
        if(mismatch!=0)throw new IllegalStateException("Independent replay differs from device export");
    }
    static double[] transform(int x,int y,double[] from,double[] to,double c,double s) {
        double dx=x-from[0]*1000,dy=y-from[1]*1000;
        return new double[]{to[0]*1000+c*dx-s*dy,to[1]*1000+s*dx+c*dy};
    }
    public static void main(String[] args) throws Exception {
        Path a=Paths.get(args[0]),b=a.resolve("P3-supplement");
        List<String[]> first=rows(a),second=rows(b);
        HybridSonar h=replay(first),supplement=replay(second);
        verify(h,a);verify(supplement,b);
        double[][] track=h.map.snapshot().track;
        double[] to=track[track.length-1],from=supplement.map.snapshot().track[0];
        double angle=to[2]-from[2],c=Math.cos(angle),s=Math.sin(angle);
        System.out.println("P3 anchors (m,m,rad) "+Arrays.toString(to)+" "+Arrays.toString(from));
        Arrays.fill(h.stamps,-1L);h.resetScan();
        for(String[] row:second) {
            Frame f=frame(row);
            double[] p=transform(f.x,f.y,from,to,c,s);
            f.x=(int)Math.round(p[0]);f.y=(int)Math.round(p[1]);f.angle+=(int)Math.round(Math.toDegrees(angle));
            for(Frame.Ray ray:f.rays) {
                p=transform(ray.x,ray.y,from,to,c,s);
                ray.x=(int)Math.round(p[0]);ray.y=(int)Math.round(p[1]);ray.angle+=(int)Math.round(Math.toDegrees(angle));
            }
            h.observe(f,Long.parseLong(row[0]));
        }
        Mapping.Result r=h.map.snapshot();int n=Mapping.SIZE;
        System.out.println("reconstructed keyframes="+r.track.length);
        try(PrintWriter out=new PrintWriter(Files.newBufferedWriter(a.resolve("reconstructed-map.csv")))){
            out.println("x_m,y_m,probability,seen,occupancy");
            for(int j=0;j<n;j++)for(int i=0;i<n;i++){
                int k=j*n+i;
                out.printf(Locale.ROOT,"%.4f,%.4f,%.7f,%d,%d%n",r.origin[0]+(i+.5)*Mapping.CELL,r.origin[1]+(j+.5)*Mapping.CELL,r.probability[k],r.seen[k]?1:0,r.occupancy(i,j));
            }
        }
    }
}
