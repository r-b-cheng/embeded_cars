package org.embeddedcars.patrol;

import android.content.Context;
import android.graphics.*;
import android.os.SystemClock;
import org.embeddedcars.sonarmapping.Mapping;

/** Main-screen occupancy preview. Forward is up and the car's left is screen left. */
final class HybridPreview extends MapView {
    private static final int N = Mapping.SIZE;
    private final int[] colors = new int[N*N];
    private final Bitmap tiles = Bitmap.createBitmap(N,N,Bitmap.Config.ARGB_8888);
    private final Paint tilesPaint = new Paint();
    private final RectF bounds = new RectF();
    private final Path arrow = new Path();
    private HybridSonar session;
    private Mapping.Result cached;
    private double lastX, lastY;
    private long refreshAfter;
    private final float density;

    HybridPreview(Context context) {
        super(context);
        density = getResources().getDisplayMetrics().density;
        tilesPaint.setFilterBitmap(false);
        setContentDescription("建图预览，显示障碍、空闲、起点和车头方向。拖动平移，双指缩放");
        arrow.moveTo(0,-9*density);
        arrow.lineTo(6*density,6*density);
        arrow.lineTo(0,3*density);
        arrow.lineTo(-6*density,6*density);
        arrow.close();
    }

    void display(HybridSonar next) {
        if (next != session) {
            session = next;
            cached = null;
            zoom = 1;
            panX = panY = 0;
        }
        invalidate();
    }

    private float pixelsPerMetre() { return Math.min(getWidth(),getHeight())*zoom/3f; }
    private float screenX(double y) { return getWidth()/2f+panX-(float)y*pixelsPerMetre(); }
    private float screenY(double x) { return getHeight()/2f+panY-(float)x*pixelsPerMetre(); }

    void centerOnCar() {
        if (session == null) return;
        panX = (float)session.pose[1]*pixelsPerMetre();
        panY = (float)session.pose[0]*pixelsPerMetre();
        invalidate();
    }

    private void updateTiles() {
        cached = session.map.snapshot();
        for (int y=0;y<N;y++) for (int x=0;x<N;x++) {
            int occupancy = cached.occupancy(x,y);
            colors[(N-1-x)*N+(N-1-y)] = occupancy==100 ? 0xff23424d
                : occupancy==0 ? 0xfffafcf8 : 0xffdbe4e4;
        }
        tiles.setPixels(colors,0,N,0,0,N,N);
        lastX = session.pose[0];
        lastY = session.pose[1];
        refreshAfter = SystemClock.uptimeMillis()+250;
    }

    @Override protected void onDraw(Canvas c) {
        c.drawColor(0xffdbe4e4);
        double span=N*Mapping.CELL, x0=-span/2, y0=-span/2;
        if (session!=null) {
            if (cached==null || cached.track.length!=session.map.views() ||
                (SystemClock.uptimeMillis()>=refreshAfter &&
                 (lastX!=session.pose[0] || lastY!=session.pose[1]))) updateTiles();
            x0=cached.origin[0];
            y0=cached.origin[1];
        }
        bounds.set(screenX(y0+span),screenY(x0+span),screenX(y0),screenY(x0));
        if (session!=null) c.drawBitmap(tiles,null,bounds,tilesPaint);
        p.setColor(0x24759291);
        p.setStrokeWidth(1);
        for (int i=0;i<=N;i+=4) {
            float x=screenX(y0+i*Mapping.CELL), y=screenY(x0+i*Mapping.CELL);
            c.drawLine(x,bounds.top,x,bounds.bottom,p);
            c.drawLine(bounds.left,y,bounds.right,y,p);
        }
        if (session==null) return;
        p.setColor(0xff255eab);
        p.setStyle(Paint.Style.STROKE);
        p.setStrokeWidth(2*density);
        c.drawCircle(screenX(0),screenY(0),11*density,p);
        p.setStyle(Paint.Style.FILL);
        c.save();
        c.translate(screenX(session.pose[1]),screenY(session.pose[0]));
        c.rotate((float)-Math.toDegrees(session.pose[2]));
        p.setColor(0xff035d61);
        c.drawPath(arrow,p);
        c.restore();
    }
}
