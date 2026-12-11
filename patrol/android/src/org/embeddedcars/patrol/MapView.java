package org.embeddedcars.patrol;

import android.content.Context;
import android.graphics.*;
import android.view.*;

final class MapView extends View {
    interface Tap {
        void add(int id);
    }
    final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
    Grid grid;
    Pilot pilot;
    java.util.List<Integer> routeLine = java.util.Collections.emptyList();
    Tap tap;
    float zoom = 1, panX, panY, lastX, lastY, downX, downY;
    boolean moved;
    boolean showOrigin = true;
    final ScaleGestureDetector scale;
    MapView(Context c) {
        super(c);
        scale = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            public boolean onScale(ScaleGestureDetector d) {
                zoom = Math.max(.22f, Math.min(5f, zoom * d.getScaleFactor()));
                moved = true;
                invalidate();
                return true;
            }
        });
        setContentDescription("巡逻地图，点按添加途经点，拖动平移，双指缩放");
    }
    float unit() {
        if (grid != null && grid.manual())
            return Math.min(getWidth() / (grid.manualColumns + 1f), getHeight() / (grid.manualRows + 1.5f)) * zoom;
        return Math.min(getWidth(), getHeight()) * (grid==null ? Grid.CELL : grid.cellMm) / 3600f * zoom;
    }
    float sx(double y) {
        double mid = grid.manual() ? (grid.worldY(grid.tile(1, 1)) + grid.worldY(grid.tile(1, grid.manualColumns))) / 2.0 : 0;
        return (float) (getWidth() / 2f + panX - (y - mid) * unit() / grid.cellMm);
    }
    float sy(double x) {
        double mid = grid.manual() ? (grid.worldX(grid.tile(1, 1)) + grid.worldX(grid.tile(grid.manualRows, 1))) / 2.0 : 0;
        return (float) (getHeight() / 2f + panY + (grid.manual() ? 1 : -1) * (x - mid) * unit() / grid.cellMm);
    }
    protected void onDraw(Canvas c) {
        c.drawColor(0xffdbe4e4);
        if (grid == null || getWidth() == 0)
            return;
        float u = unit(), h = u / 2;
        int minA = grid.manual() ? grid.mid + 1 - grid.startRow : Math.max(0, grid.mid + (int) Math.floor((sy(grid.centerX) - getHeight()) / u) - 1);
        int maxA = grid.manual() ? grid.mid + grid.manualRows - grid.startRow : Math.min(grid.size - 1, grid.mid + (int) Math.ceil(sy(grid.centerX) / u) + 1);
        int minB = grid.manual() ? grid.mid + grid.startColumn - grid.manualColumns : Math.max(0, grid.mid + (int) Math.floor((sx(grid.centerY) - getWidth()) / u) - 1);
        int maxB = grid.manual() ? grid.mid + grid.startColumn - 1 : Math.min(grid.size - 1, grid.mid + (int) Math.ceil(sx(grid.centerY) / u) + 1);
        for (int a = minA; a <= maxA; a++)
            for (int b = minB; b <= maxB; b++) {
                int id = a * grid.size + b, value = grid.evidence[id];
                float x = sx(grid.worldY(id)), y = sy(grid.worldX(id));
                if (grid.visionReference && value == Grid.VISUAL_PREVIEW) p.setColor(0xffe5d7a7);
                else p.setColor(grid.occupied(id) ? 0xff23424d : grid.free(id) ? 0xfffafcf8 : 0xffdbe4e4);
                c.drawRect(x - h, y - h, x + h, y + h, p);
                if (grid.manual()) {
                    p.setStyle(Paint.Style.STROKE);
                    p.setColor(0xffa3b5b6);
                    p.setStrokeWidth(1);
                    c.drawRect(x - h, y - h, x + h, y + h, p);
                    p.setStyle(Paint.Style.FILL);
                } else if ((b-grid.mid) % (1000/grid.cellMm) == 0 || (a-grid.mid) % (1000/grid.cellMm) == 0) {
                    p.setColor(0x33759291);
                    p.setStrokeWidth(1);
                    if ((a-grid.mid) % (1000/grid.cellMm) == 0)
                        c.drawLine(x - h, y, x + h, y, p);
                    if ((b-grid.mid) % (1000/grid.cellMm) == 0)
                        c.drawLine(x, y - h, x, y + h, p);
                }
            }
        if (grid.manual()) drawTileLabels(c, h);
        float x = sx(grid.y), y = sy(grid.x);
        p.setColor(0xff138975);
        p.setStrokeWidth(3);
        float px = x, py = y;
        for (int id : routeLine) {
            float nx = sx(grid.worldY(id)), ny = sy(grid.worldX(id));
            c.drawLine(px, py, nx, ny, p);
            px = nx;
            py = ny;
        }
        int n = 0;
        for (int id : pilot.goals) {
            float gx = sx(grid.worldY(id)), gy = sy(grid.worldX(id));
            p.setColor(0xffad531f);
            c.drawCircle(gx, gy, 11, p);
            p.setTextSize(16);
            p.setColor(-1);
            p.setTextAlign(Paint.Align.CENTER);
            c.drawText(Integer.toString(++n), gx, gy + 5, p);
        }
        c.save();
        c.rotate((float)(grid.manual() ? 180 + grid.heading : -grid.heading), x, y);
        Path arrow = new Path();
        arrow.moveTo(x, y - 16);
        arrow.lineTo(x + 11, y + 11);
        arrow.lineTo(x, y + 7);
        arrow.lineTo(x - 11, y + 11);
        arrow.close();
        p.setColor(0xff035d61);
        c.drawPath(arrow, p);
        c.restore();
        // A nearby reflector and the axle can share one tile.
        p.setColor(0xffba502e);
        for (SonarWalls.Hit hit : grid.nearReturns)
            if (hit != null && grid.cellAt(hit.x,hit.y)==grid.cellAt(grid.x,grid.y))
                c.drawCircle(sx(hit.y),sy(hit.x),Math.max(3, Math.min(7, u/8)),p);
        if (grid.fixed() && showOrigin) drawOrigin(c, h);
        p.setTextAlign(Paint.Align.LEFT);
        p.setColor(0xff294849);
        p.setTextSize(22);
        c.drawLine(18, getHeight() - 18, 18 + 1000 * u / grid.cellMm, getHeight() - 18, p);
        c.drawText("1 m", 18, getHeight() - 26, p);
    }

    private void drawTileLabels(Canvas canvas, float halfCell) {
        p.setColor(0xff294849);
        p.setTextAlign(Paint.Align.CENTER);
        p.setTextSize(Math.min(halfCell * 0.55f, 16 * getResources().getDisplayMetrics().density));
        float left = sx(grid.worldY(grid.tile(1, 1))) - 1.38f * halfCell;
        float top = sy(grid.worldX(grid.tile(1, 1))) - 1.22f * halfCell;
        for (int row = 1; row <= grid.manualRows; row++)
            canvas.drawText(Integer.toString(row), left, sy(grid.worldX(grid.tile(row, 1))) + p.getTextSize() / 3, p);
        for (int col = 1; col <= grid.manualColumns; col++)
            canvas.drawText(Integer.toString(col), sx(grid.worldY(grid.tile(1, col))), top, p);
    }

    private void drawOrigin(Canvas canvas, float halfCell) {
        int origin = grid.cellAt(0, 0);
        float x = sx(grid.worldY(origin)), y = sy(grid.worldX(origin));
        if (x < 0 || x > getWidth() || y < 0 || y > getHeight()) return;
        float density = getResources().getDisplayMetrics().density;
        float inset = Math.min(halfCell * .18f, 2 * density);
        p.setColor(0xff035d61);
        p.setStyle(Paint.Style.STROKE);
        p.setStrokeWidth(2 * density);
        canvas.drawRect(x - halfCell + inset, y - halfCell + inset,
            x + halfCell - inset, y + halfCell - inset, p);
        p.setStyle(Paint.Style.FILL);
        p.setTextAlign(Paint.Align.LEFT);
        p.setTextSize(13 * density);
        String label = "起点";
        float pad = 5 * density;
        float box = p.measureText(label) + 2 * pad;
        float left = grid.manual() ? x - halfCell + inset : x + halfCell + pad;
        if (left + box > getWidth()) left = Math.max(0, x - halfCell - pad - box);
        float labelY = grid.manual() ? y - halfCell + inset : y - 10 * density;
        float top = Math.max(0, Math.min(labelY, getHeight() - 21 * density));
        canvas.drawRoundRect(left, top, left + box, top + 21 * density, 4 * density, 4 * density, p);
        p.setColor(0xfffafcf8);
        canvas.drawText(label, left + pad, top + 15 * density, p);
    }

    public boolean onTouchEvent(MotionEvent e) {
        scale.onTouchEvent(e);
        float x = e.getX(), y = e.getY();
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                downX = lastX = x;
                downY = lastY = y;
                moved = false;
                return true;
            case MotionEvent.ACTION_MOVE:
                if (Math.hypot(x - downX, y - downY) > 10)
                    moved = true;
                if (moved && !scale.isInProgress()) {
                    panX += x - lastX;
                    panY += y - lastY;
                    invalidate();
                }
                lastX = x;
                lastY = y;
                return true;
            case MotionEvent.ACTION_UP:
                if (!moved && tap != null) {
                    int id = grid.cellAt((grid.manual() ? y - sy(0) : sy(0) - y) / unit() * grid.cellMm,
                        (sx(0) - x) / unit() * grid.cellMm);
                    if (id >= 0)
                        tap.add(id);
                    performClick();
                }
                return true;
            default:
                return true;
        }
    }
    public boolean performClick() {
        super.performClick();
        return true;
    }
}
