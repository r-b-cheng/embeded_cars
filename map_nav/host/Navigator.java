package org.embeddedcars.mapnav;

import java.util.*;

/** Known-map supervisor. This same class runs on Android and in acceptance tests.
 * Input is validated telemetry only. No simulator state or true pose is accepted.
 * One outstanding MCU task; repeated commands renew the lease, never restart it.
 */
public final class Navigator {
    public final NavMap map;
    public double x,y,heading;
    public String status="尚未启动", localization="初始位姿";
    public boolean finished,failed;
    public int corrections,scans,replans,recoveries;
    public double lastResidual=Double.NaN;
    private final double startX,startY,startYaw,goalX,goalY;
    private double dx,dy,rot;
    private boolean anchored;
    private int task;
    private char action='S';
    private int target;
    private boolean taskActive,awaitRecovery;
    private long recoveryStart, started, lastScan=-1;
    private int rejectedScans, blockedCount;
    private double distanceSinceConstraint,lastLocatedX,lastLocatedY;
    private boolean blockedScan;
    private ArrayList<double[]> path=new ArrayList<>();

    public Navigator(NavMap knownMap,double sx,double sy,double yaw,double gx,double gy) {
        if(!Double.isFinite(yaw)||!knownMap.free(sx,sy)||!knownMap.free(gx,gy))
            throw new IllegalArgumentException("起点/目标不在已知安全区域，或航向无效");
        map=knownMap;startX=sx;startY=sy;startYaw=NavMap.wrap(yaw);goalX=gx;goalY=gy;
        x=sx;y=sy;heading=startYaw;
    }
    private double tx(double a,double b){return dx+a*Math.cos(rot)-b*Math.sin(rot);}
    private double ty(double a,double b){return dy+a*Math.sin(rot)+b*Math.cos(rot);}
    private void pose(Wire f){x=tx(f.x,f.y);y=ty(f.x,f.y);heading=NavMap.wrap(rot+f.yaw);}
    public void stop(String reason){failed=true;taskActive=false;action='S';status=reason;}
    private String request(){return action== 'S'?"S":action+" "+task+(action=='Q'?"":" "+target);}
    private String issue(char a,int value,Wire f){
        task=(task+1)&65535;if(task==0)task=1;
        action=a;target=value;taskActive=true;
        status=a=='Q'?"停车扫描":a=='A'?"调整航向":"分段行驶";
        return request();
    }
    public String step(Wire f) {
        if(finished||failed)return "S";
        if(!anchored){
            map.sensorOffset(f.sensorX);
            task=(int)f.task;rot=NavMap.wrap(startYaw-f.yaw);
            dx=startX-f.x*Math.cos(rot)+f.y*Math.sin(rot);
            dy=startY-f.x*Math.sin(rot)-f.y*Math.cos(rot);
            anchored=true;started=f.now;lastLocatedX=startX;lastLocatedY=startY;
        }
        pose(f);map.expire(f.now);
        if(Wire.age(f.now,started)>900000){stop("导航总时限已到");return "S";}
        if(Math.abs(f.radius-map.radius)>5){stop("地图车身尺寸与固件不一致");return "S";}
        if(f.state==Wire.FAULT){
            if(f.fault==1 || f.fault==9 || f.fault==12){
                if(!awaitRecovery){awaitRecovery=true;recoveryStart=f.now;recoveries++;if(f.fault==9)path.clear();}
                taskActive=false;action='S';status="反馈暂时不可用，停车等待恢复";
                if(recoveries>3){stop("反馈反复失效，请检查硬件");}
                return "S";
            }
            stop("车端安全故障 "+f.fault+"；需人工确认");return "S";
        }
        if(awaitRecovery){
            if(Wire.age(f.now,recoveryStart)>10000){stop("反馈恢复超时");return "S";}
            if(!f.imuReady || Wire.age(f.now,f.imuStamp)>100)return "S";
            awaitRecovery=false;blockedScan=false;
            return issue('Q',0,f);
        }
        if(!f.imuReady){
            // DONE/IDLE can lose IMU freshness without entering the MCU active-task
            // fault path. Sending S cancels the old action, so never renew that ID.
            if(taskActive){
                awaitRecovery=true;recoveryStart=f.now;recoveries++;
                taskActive=false;action='S';
                if(recoveries>3)stop("反馈反复失效，请检查硬件");
            }
            status="保持停车，等待 IMU 有效样本与校准";
            if(!awaitRecovery && Wire.age(f.now,started)>20000)stop("IMU 尚未就绪");
            return "S";
        }
        if(f.state==Wire.BLOCKED){
            if(++blockedCount>4){stop("重复遇障，停止自动重试");return "S";}
            blockedScan=true;taskActive=false;action='S';return "S";
        }
        if(taskActive){
            if(f.task!=task){stop("任务编号不一致");return "S";}
            if(f.state!=Wire.DONE)return request();
            taskActive=false;
            if(action!='Q')return issue('Q',0,f);
            if(!f.scanComplete || f.scanId!=task || f.scanId==lastScan){stop("扫描批次缺失或重复");return "S";}
            lastScan=f.scanId;scans++;
            boolean located=localize(f);
            pose(f);
            if(!located){
                if(++rejectedScans<=2){status="观测不足，有限次数补扫";return issue('Q',0,f);}
                stop("地图定位未确认，禁止继续盲行");return "S";
            }
            rejectedScans=0;
            distanceSinceConstraint+=Math.hypot(x-lastLocatedX,y-lastLocatedY);
            lastLocatedX=x;lastLocatedY=y;
            if(localization.equals("双向地图校正"))distanceSinceConstraint=0;
            double driftBound=30+0.03*distanceSinceConstraint;
            if(driftBound>Math.min(180,map.clearance(x,y)-map.radius-80)){
                stop("未约束方向的误差预算超过可用净空，需人工重定位");return "S";
            }
            if(blockedScan){
                // Only add repeated, short returns from the completed scan, not stale forward data.
                for(int i=0;i<7;i++) if(f.quality[i]>=2 && f.ranges[i]>0){
                    double a=heading+Wire.BEARINGS[i]*Math.PI/180000.0;
                    double ox=x+f.sensorX*Math.cos(heading),oy=y+f.sensorX*Math.sin(heading);
                    double predicted=map.range(ox,oy,a,Math.toRadians(7.5),4000);
                    if(Double.isFinite(predicted) && f.ranges[i]+150<predicted)
                        map.addTemporary(ox+f.ranges[i]*Math.cos(a),oy+f.ranges[i]*Math.sin(a),f.now);
                }
                path.clear();blockedScan=false;
            }
            if(Math.hypot(goalX-x,goalY-y)<=90){finished=true;action='S';status="终点扫描已确认，保持停车";return "S";}
        } else if(action=='S')return issue('Q',0,f);
        if(path.isEmpty() || !routeValid()){
            path=map.plan(x,y,goalX,goalY);replans++;
            if(path.isEmpty()){stop("没有满足车身安全余量的路径");return "S";}
        }
        while(path.size()>1 && Math.hypot(path.get(0)[0]-x,path.get(0)[1]-y)<80)path.remove(0);
        double[] next=path.get(0);
        double a=Math.atan2(next[1]-y,next[0]-x),err=NavMap.wrap(a-heading);
        // Turning is permitted only inside a conservative circular footprint clearance.
        if(Math.abs(err)>Math.toRadians(1.5)){
            if(map.clearance(x,y)<map.minimumClearance()){stop("转向净空不足");return "S";}
            return issue('A',(int)Math.round(err*180000/Math.PI),f);
        }
        double distance=Math.hypot(next[0]-x,next[1]-y);
        int segment=(int)Math.round(Math.min(300,distance));
        if(segment<10){path.clear();return issue('Q',0,f);}
        return issue('D',segment,f);
    }
    private boolean routeValid(){
        double px=x,py=y;
        for(double[] p:path){if(!map.visible(px,py,p[0],p[1]))return false;px=p[0];py=p[1];}
        return true;
    }
    private static final class Score {
        double cost,residual;int valid,inliers;
    }
    private Score score(Wire f,double px,double py,double angle,double priorX,double priorY,double priorA){
        Score s=new Score();double[] errors=new double[7];
        double ox=px+f.sensorX*Math.cos(angle),oy=py+f.sensorX*Math.sin(angle);
        for(int i=0;i<7;i++)if(f.quality[i]>=2 && f.ranges[i]>=180 && f.ranges[i]<=3900){
            double d=map.range(ox,oy,angle+Wire.BEARINGS[i]*Math.PI/180000.0,Math.toRadians(7.5),4000);
            if(!Double.isFinite(d)){s.cost+=16;continue;}
            double error=Math.abs(f.ranges[i]-d),z=error/35.0;
            s.cost+=z<=2?z*z:4*z-4;
            errors[s.valid++]=error;if(error<75)s.inliers++;
        }
        if(s.valid<3){s.cost=Double.POSITIVE_INFINITY;s.residual=Double.POSITIVE_INFINITY;return s;}
        Arrays.sort(errors,0,s.valid);s.residual=errors[s.valid/2];
        s.cost/=s.valid;
        // Odometry prior prevents unobservable corridor directions from drifting freely.
        s.cost+=0.35*(Math.pow((px-priorX)/70,2)+Math.pow((py-priorY)/70,2)
                     +Math.pow(NavMap.wrap(angle-priorA)/Math.toRadians(3),2));
        return s;
    }
    boolean localize(Wire f){
        double px=tx(f.scanX,f.scanY),py=ty(f.scanX,f.scanY),pa=NavMap.wrap(f.scanYaw+rot);
        Score base=score(f,px,py,pa,px,py,pa),best=base;
        double bx=px,by=py,ba=pa;
        // Bounded coarse-to-fine local search; never expand into global relocalization.
        for(int pass=0;pass<2;pass++){
            double cx=bx,cy=by,ca=ba,step=pass==0?30:10,ang=Math.toRadians(pass==0?2:0.5);
            for(int ix=-2;ix<=2;ix++)for(int iy=-2;iy<=2;iy++)for(int ia=-2;ia<=2;ia++){
                double xx=cx+ix*step,yy=cy+iy*step,aa=NavMap.wrap(ca+ia*ang);
                if(Math.hypot(xx-px,yy-py)>95 || Math.abs(NavMap.wrap(aa-pa))>Math.toRadians(5) || !map.free(xx,yy))continue;
                Score candidate=score(f,xx,yy,aa,px,py,pa);
                if(candidate.cost<best.cost){best=candidate;bx=xx;by=yy;ba=aa;}
            }
        }
        lastResidual=best.residual;
        if(best.inliers<3 || best.inliers*2<best.valid || best.residual>60 || !Double.isFinite(best.cost)){
            localization="观测不可信";return false;
        }
        // Determine whether range gradients constrain one or two translation axes.
        double hxx=0,hxy=0,hyy=0;
        for(int i=0;i<7;i++)if(f.quality[i]>=2 && f.ranges[i]>180){
            double a=ba+Wire.BEARINGS[i]*Math.PI/180000.0;
            double ox=bx+f.sensorX*Math.cos(ba),oy=by+f.sensorX*Math.sin(ba);
            double d=map.range(ox,oy,a,Math.toRadians(7.5),4000);
            double rx=map.range(ox+5,oy,a,Math.toRadians(7.5),4000),ry=map.range(ox,oy+5,a,Math.toRadians(7.5),4000);
            if(!Double.isFinite(d)||!Double.isFinite(rx)||!Double.isFinite(ry)||Math.abs(d-f.ranges[i])>75)continue;
            double gx=(rx-d)/5,gy=(ry-d)/5;
            hxx+=gx*gx;hxy+=gx*gy;hyy+=gy*gy;
        }
        double trace=hxx+hyy,minor=(trace-Math.hypot(hxx-hyy,2*hxy))/2;
        localization=minor>0.25?"双向地图校正":"部分方向约束";
        if(base.cost-best.cost>0.025 && (Math.hypot(bx-px,by-py)>1 || Math.abs(NavMap.wrap(ba-pa))>1e-4)){
            double newRot=NavMap.wrap(ba-f.scanYaw);
            dx=bx-f.scanX*Math.cos(newRot)+f.scanY*Math.sin(newRot);
            dy=by-f.scanX*Math.sin(newRot)-f.scanY*Math.cos(newRot);
            rot=newRot;corrections++;
        }
        return true;
    }
}
