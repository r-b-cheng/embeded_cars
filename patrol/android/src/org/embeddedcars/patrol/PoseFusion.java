package org.embeddedcars.patrol;

/** Three-state (mm, mm, rad) error-aware pose filter. MCU odometry already uses
 * gyro yaw: do not fuse the same raw gyro as an independent observation here.
 * Updates use ONLY a frozen, older sonar submap. No acceleration integration.
 */
final class PoseFusion {
    double x, y, yaw;
    double rawX, rawY, rawYaw;
    final double[][] covariance = {{25,0,0},{0,25,0},{0,0,Math.pow(Math.toRadians(.5),2)}};
    long stamp;
    int accepted, rejected;
    private boolean initialized;

    void reset(double ox, double oy, double degrees, long now) {
        if(!Double.isFinite(ox)||!Double.isFinite(oy)||!Double.isFinite(degrees))
            throw new IllegalArgumentException("non-finite pose origin");
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)covariance[i][j]=0;
        covariance[0][0]=covariance[1][1]=25;
        covariance[2][2]=Math.pow(Math.toRadians(.5),2);
        accepted=rejected=0;
        x=rawX=ox; y=rawY=oy; yaw=rawYaw=Math.toRadians(degrees);
        stamp=now & 0xffffffffL; initialized=true;
    }
    static double wrap(double a) { return Math.IEEEremainder(a, 2*Math.PI); }
    boolean predict(double ox, double oy, double degrees, long now) {
        if (!Double.isFinite(ox)||!Double.isFinite(oy)||!Double.isFinite(degrees)) return false;
        now &= 0xffffffffL;
        if (!initialized) { reset(ox,oy,degrees,now); return true; }
        long dt=(now-stamp)&0xffffffffL;
        if (dt==0) return Math.hypot(ox-rawX,oy-rawY)<.01 && Math.abs(wrap(Math.toRadians(degrees)-rawYaw))<1e-6;
        if (dt>1500) return false; // reset, delayed/out-of-order packet or disconnected task
        double theta=Math.toRadians(degrees), da=wrap(theta-rawYaw);
        double rx=ox-rawX, ry=oy-rawY, a=wrap(yaw-rawYaw), c=Math.cos(a), s=Math.sin(a);
        double dx=c*rx-s*ry, dy=s*rx+c*ry;
        if (Math.hypot(dx,dy)>500 || Math.abs(da)>Math.toRadians(150)) return false;
        double[][] f={{1,0,-dy},{0,1,dx},{0,0,1}};
        double[][] p=mul(mul(f,covariance),transpose(f));
        // Conservative DESIGN noises; the 0.41 deg bench statistic is internal
        // consistency, not ground truth. Encoder quantization is ~10.4 mm/tick.
        double distance=Math.hypot(dx,dy), turn=Math.abs(da);
        double qxy=.06*distance+25*turn;
        double qtheta=Math.pow(Math.toRadians(.5),2)*turn/(Math.PI/2)
            +Math.pow(Math.toRadians(.02),2)*dt/1000.0;
        p[0][0]+=qxy; p[1][1]+=qxy; p[2][2]+=qtheta;
        copy(p,covariance);
        x+=dx; y+=dy; yaw=wrap(yaw+da);
        rawX=ox; rawY=oy; rawYaw=theta; stamp=now;
        return true;
    }
    ActiveSonar.Reading transform(ActiveSonar.Reading r) {
        double a=wrap(yaw-rawYaw), c=Math.cos(a), s=Math.sin(a);
        double dx=r.x-rawX,dy=r.y-rawY;
        return new ActiveSonar.Reading(x+c*dx-s*dy,y+s*dx+c*dy,
            r.a+Math.toDegrees(a),r.d);
    }
    double[] transformPoint(double ox,double oy) {
        double a=wrap(yaw-rawYaw),c=Math.cos(a),s=Math.sin(a);
        return new double[]{x+c*(ox-rawX)-s*(oy-rawY),y+s*(ox-rawX)+c*(oy-rawY)};
    }
    double degrees() { return Math.toDegrees(yaw); }
    double positionSigma() {
        double a=covariance[0][0],b=covariance[0][1],d=covariance[1][1];
        return Math.sqrt(Math.max(0,.5*(a+d+Math.hypot(a-d,2*b))));
    }
    /** Scalar wall-normal range update. A corridor cannot constrain its tangent.
     * h is dh/d[x,y,yaw]. variance includes reference-map correlation/error.
     * Joseph form preserves covariance positive semidefiniteness.
     */
    boolean update(double residual,double[] h,double variance) {
        if(h.length!=3||!Double.isFinite(residual)||!Double.isFinite(variance)||variance<(Math.abs(h[0])+Math.abs(h[1])<1e-12?1e-8:625)) {rejected++;return false;}
        for(double v:h) if(!Double.isFinite(v)){rejected++;return false;}
        double[] ph=new double[3];
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)ph[i]+=covariance[i][j]*h[j];
        double innovation=variance;for(int i=0;i<3;i++)innovation+=h[i]*ph[i];
        if(!Double.isFinite(innovation)||innovation<=0||residual*residual>9*innovation||Math.abs(residual)>150) {rejected++;return false;}
        double[] k=new double[3];for(int i=0;i<3;i++)k[i]=ph[i]/innovation;
        double dx=k[0]*residual,dy=k[1]*residual,da=k[2]*residual;
        if(Math.hypot(dx,dy)>40||Math.abs(da)>Math.toRadians(2)) {rejected++;return false;}
        double[][] a={{1,0,0},{0,1,0},{0,0,1}};
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)a[i][j]-=k[i]*h[j];
        double[][] p=mul(mul(a,covariance),transpose(a));
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)p[i][j]+=k[i]*variance*k[j];
        for(int i=0;i<3;i++)for(int j=i;j<3;j++)p[i][j]=p[j][i]=.5*(p[i][j]+p[j][i]);
        copy(p,covariance);x+=dx;y+=dy;yaw=wrap(yaw+da);accepted++;return true;
    }
    private static double[][] mul(double[][] a,double[][] b){
        double[][] c=new double[3][3];
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)c[i][j]+=a[i][k]*b[k][j];
        return c;
    }
    private static double[][] transpose(double[][] a){
        double[][] b=new double[3][3];for(int i=0;i<3;i++)for(int j=0;j<3;j++)b[i][j]=a[j][i];return b;
    }
    private static void copy(double[][] a,double[][] b){for(int i=0;i<3;i++)System.arraycopy(a[i],0,b[i],0,3);}
}
