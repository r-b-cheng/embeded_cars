package org.embeddedcars.patrol;

import java.util.Locale;
import org.embeddedcars.sonarmapping.Mapping;

/** Three stationary, tape-measured references on one straight wall. Distances in metres. */
final class WallCalibration {
    final int side;
    final double[][] raw = new double[3][];
    final double[][] anchors = new double[3][];
    final Mapping.Beam[][] scans = new Mapping.Beam[3][];
    final double[] tape = new double[3], ranges = new double[3];
    int count;
    double offset, worstError;
    private double requestedDistance;
    private double[] from, to;
    private double[] requestedPose;

    WallCalibration(int side) {
        if (side != 1 && side != 2) throw new IllegalArgumentException("请选择左墙或右墙");
        this.side = side;
    }

    boolean complete() { return count == raw.length; }
    boolean waiting() { return requestedPose != null; }
    String sideName() { return side == 1 ? "左" : "右"; }

    void request(double[] p, double metres) {
        if (complete() || !Double.isFinite(metres) || metres < .08 || metres > 1)
            throw new IllegalArgumentException("请输入 8 至 100 厘米的实测垂距");
        if (count > 0) {
            double[] last = raw[count-1];
            double h = raw[0][2];
            double advance = (p[0]-last[0])*Math.cos(h) + (p[1]-last[1])*Math.sin(h);
            if (advance < .20) throw new IllegalArgumentException("沿同一面墙向前移动至少 20 厘米，再停车记录");
            if (Math.abs(Mapping.wrap(p[2]-h)) > Math.toRadians(15))
                throw new IllegalArgumentException("请将车头摆回与起点相同的沿墙方向");
        }
        requestedDistance = metres;
        requestedPose = p.clone();
    }

    String record(double[] p, Mapping.Beam[] beams) {
        if (!waiting()) throw new IllegalStateException("没有待记录的参考点");
        double[] at = requestedPose;
        requestedPose = null;
        if (Math.hypot(p[0]-at[0],p[1]-at[1]) > .025 ||
                Math.abs(Mapping.wrap(p[2]-at[2])) > Math.toRadians(3))
            return "采样时车身移动，请停稳后重新记录";
        int sign = side == 1 ? 1 : -1;
        Mapping.Beam wall = null;
        for (Mapping.Beam b : beams) if (sign*b.bearing > 0) wall=b;
        if (wall == null || !Double.isFinite(wall.distance) || wall.quality < .9)
            return "侧墙稳定回波不足，请对准同一面平直墙，再记录本点";
        double nominal = Math.abs(wall.bearing);
        double angle = Math.asin(requestedDistance / wall.distance);
        if (!Double.isFinite(angle) || Math.abs(angle-nominal) > Math.toRadians(12))
            return "尺量垂距与侧向回波不符，请核对墙侧、单位和摆放方向";
        if (count > 0 && Math.abs(requestedDistance - wall.distance * fittedSine(count)) > .04)
            return "与前面参考点相差超过 4 厘米，请复核尺量值和反射面";
        tape[count] = requestedDistance;
        ranges[count] = wall.distance;
        raw[count] = p.clone();
        scans[count] = beams.clone();
        count++;
        if (!complete()) return "已记录 "+count+"/3；沿墙向前至少 20 厘米，停稳后记录下一点";
        double sine = fittedSine(count);
        offset = sign * (Math.asin(sine) - nominal);
        double h=raw[0][2], c=Math.cos(h), s=Math.sin(h);
        for (int i=0;i<count;i++) {
            // A single wall anchors yaw and cross-track distance; retain odometry along the wall.
            double along=(raw[i][0]-raw[0][0])*c+(raw[i][1]-raw[0][1])*s;
            double lateral=sign*(tape[0]-tape[i]);
            anchors[i]=new double[]{raw[0][0]+along*c-lateral*s,raw[0][1]+along*s+lateral*c,h};
            worstError=Math.max(worstError,Math.abs(tape[i]-ranges[i]*sine));
        }
        reanchor(raw[count-1],anchors[count-1]);
        return String.format(Locale.ROOT,"%s墙校准完成 · 有效波束角 %.1f° · 三点最大拟合误差 %.1f cm",
                sideName(),Math.toDegrees(sign*nominal+offset),worstError*100);
    }

    private double fittedSine(int n) {
        double rd=0, rr=0;
        for (int i=0;i<n;i++) { rd+=ranges[i]*tape[i]; rr+=ranges[i]*ranges[i]; }
        return rd/rr;
    }

    void reanchor(double[] source,double[] target) {
        from=source.clone();to=target.clone();
    }

    double[] aligned(double[] p) {
        if (!complete()) return p;
        double turn=Mapping.wrap(to[2]-from[2]), c=Math.cos(turn), s=Math.sin(turn);
        double dx=p[0]-from[0], dy=p[1]-from[1];
        return new double[]{to[0]+c*dx-s*dy,to[1]+s*dx+c*dy,Mapping.wrap(p[2]+turn)};
    }
}
