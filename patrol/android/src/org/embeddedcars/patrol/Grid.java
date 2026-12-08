package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;

/** World x = initial forward, y = initial left, all distances in mm. */
final class Grid {
    static final int N = 201, CELL = 200, MID = N / 2;
    static final byte VISUAL_PREVIEW = 1;
    final byte[] evidence = new byte[N * N];
    final boolean[] visited = new boolean[N * N];
    final long[] seen = {-1, -1, -1};
    private final long[] matched = {-1, -1, -1};
    double x, y, heading, dx, dy, rotation;
    String fix = "轮速推算";
    private double keyX, keyY, keyAngle;
    private boolean anchored;
    boolean visionReference;
    final int cellMm, centerX, centerY;
    final int manualRows, manualColumns, startRow, startColumn;
    private final boolean[] manualBlocks;

    Grid() {
        this(CELL, 0, 0, 0, 0, 0, 0, null);
    }

    Grid(int cellMm, int rows, int columns, int startRow, int startColumn,
            int forwardOffset, int rightOffset, boolean[] blocks) {
        this.cellMm = cellMm;
        manualRows = rows;
        manualColumns = columns;
        this.startRow = startRow;
        this.startColumn = startColumn;
        centerX = -forwardOffset;
        centerY = rightOffset;
        manualBlocks = blocks;
        if (manual()) {
            for (int row = 1; row <= rows; row++)
                for (int col = 1; col <= columns; col++)
                    evidence[tile(row, col)] = blocks[(row - 1) * columns + col - 1] ? (byte)8 : (byte)-8;
            fix = "手动地图 · 里程定位";
        }
    }

    boolean manual() { return manualBlocks != null; }
    boolean fixed() { return manual() || visionReference; }
    boolean hasAnchor() { return anchored; }

    Grid restarted() {
        Grid next = new Grid(cellMm, manualRows, manualColumns, startRow, startColumn,
            -centerX, centerY, manualBlocks);
        if (!manual()) {
            System.arraycopy(evidence, 0, next.evidence, 0, evidence.length);
            next.visionReference = visionReference;
            if (visionReference) next.fix = "视觉地图 · 里程定位";
        }
        return next;
    }

    int tile(int row, int col) { return (MID + row - startRow) * N + MID + startColumn - col; }
    int rowOf(int id) { return id / N - MID + startRow; }
    int columnOf(int id) { return MID + startColumn - id % N; }

    static int cell(double x, double y) {
        return index(x / CELL, y / CELL);
    }
    private static int index(double x, double y) {
        int a = MID + (int) Math.round(x), b = MID + (int) Math.round(y);
        return a < 0 || b < 0 || a >= N || b >= N ? -1 : a * N + b;
    }
    int cellAt(double x, double y) { return index((x - centerX) / cellMm, (y - centerY) / cellMm); }
    int worldX(int id) { return centerX + (id / N - MID) * cellMm; }
    int worldY(int id) { return centerY + (id % N - MID) * cellMm; }
    static int xOf(int id) {
        return (id / N - MID) * CELL;
    }
    static int yOf(int id) {
        return (id % N - MID) * CELL;
    }
    static double wrap(double d) {
        return Math.IEEEremainder(d, 360);
    }

    private double tx(double a, double b) {
        return dx + a * Math.cos(rotation) - b * Math.sin(rotation);
    }
    private double ty(double a, double b) {
        return dy + a * Math.sin(rotation) + b * Math.cos(rotation);
    }

    String waypoint(int cell) {
        double a = worldX(cell) - dx, b = worldY(cell) - dy;
        return "G " + Math.round(a * Math.cos(rotation) + b * Math.sin(rotation)) + " "
            + Math.round(-a * Math.sin(rotation) + b * Math.cos(rotation));
    }

    void accept(Frame f) { accept(f, true); }
    // The 5 cm local mapper owns sonar evidence during a bounded task.
    void accept(Frame f, boolean mapping) { accept(f, mapping, false); }

    void accept(Frame f, boolean mapping, boolean mapNearStop) {
        if (!anchored) {
            rotation = Math.toRadians(-f.angle);
            dx = -tx(f.x, f.y);
            dy = -ty(f.x, f.y);
            anchored = true;
        }
        heading = wrap(f.angle + Math.toDegrees(rotation));
        x = tx(f.x, f.y);
        y = ty(f.x, f.y);
        if (!mapping) {
            for (int i=0;i<3;i++) { seen[i]=f.rays[i].stamp; matched[i]=f.rays[i].stamp; }
            return;
        }
        if (fixed() || (f.sonarStopOnly && !mapNearStop)) {
            if (visionReference) fix = "视觉地图 · 里程定位";
            else if (!manual()) fix = "轮速推算";
            return;
        }
        boolean complete = true;
        for (int i = 0; i < 3; i++)
            if (f.rays[i].stamp == matched[i])
                complete = false;
        // Match the scan against the previous map, before marking the current position.
        if (complete && (Math.hypot(x - keyX, y - keyY) >= 180 || Math.abs(wrap(heading - keyAngle)) >= 18)) {
            correct(f);
            x = tx(f.x, f.y);
            y = ty(f.x, f.y);
            keyX = x;
            keyY = y;
            keyAngle = heading;
        }
        if (complete)
            for (int i = 0; i < 3; i++) matched[i] = f.rays[i].stamp;
        int here = cell(x, y);
        if (here >= 0) {
            visited[here] = true;
            if (evidence[here] <= 0) evidence[here] = -8;
        }
        for (int i = 0; i < 3; ++i) {
            Frame.Ray r = f.rays[i];
            if (r.stamp == seen[i]) continue;
            seen[i] = r.stamp;
            if (r.mm < 20 || r.mm > 4000)
                continue;
            double a = Math.toRadians(r.angle) + rotation;
            ray(tx(r.x, r.y), ty(r.x, r.y), a, r.mm);
        }
    }

    void confirmedObstacle(Frame.Ray r) {
        if (manual()) return;
        double a = Math.toRadians(r.angle) + rotation;
        int hit = cell(tx(r.x, r.y) + r.mm * Math.cos(a), ty(r.x, r.y) + r.mm * Math.sin(a));
        if (hit >= 0) evidence[hit] = (byte)Math.max(evidence[hit], 5);
    }

    boolean clearTurn(int radius) {
        return clearFootprint(x, y, radius);
    }

    boolean clearFootprint(double x, double y, int radius) {
        int rings = (int)Math.ceil(radius / (double)cellMm + 0.5);
        int here = cellAt(x, y);
        if (here < 0) return false;
        for (int a = -rings; a <= rings; a++)
            for (int b = -rings; b <= rings; b++) {
                double cx = worldX(here) + a * cellMm, cy = worldY(here) + b * cellMm;
                double dx = Math.max(0, Math.abs(x - cx) - cellMm / 2.0);
                double dy = Math.max(0, Math.abs(y - cy) - cellMm / 2.0);
                if (Math.hypot(dx, dy) >= radius) continue;
                int id = cellAt(cx, cy);
                if (id < 0 || evidence[id] >= 2 || (fixed() && evidence[id] >= 0)
                    || (manual() && id == temporaryBlock)) return false;
            }
        return true;
    }

    boolean clearApproach(int destination) {
        double dx = worldX(destination) - x, dy = worldY(destination) - y;
        int origin = cellAt(x, y), samples = Math.max(1, (int)Math.ceil(Math.hypot(dx, dy) / (cellMm / 4.0)));
        for (int i = 1; i <= samples; i++) {
            int sample = cellAt(x + dx * i / samples, y + dy * i / samples);
            if (sample != origin && (sample < 0 || !clear(sample))) return false;
        }
        return true;
    }

    void ray(double ox, double oy, double a, int mm) {
        double c = Math.cos(a), s = Math.sin(a);
        int hit = cell(ox + c * mm, oy + s * mm), last = -1;
        for (int d = 0; d < mm; d += CELL / 3) {
            int id = cell(ox + c * d, oy + s * d);
            if (id >= 0 && id != hit && id != last)
                evidence[id] = (byte) Math.max(-8, evidence[id] - 1);
            last = id;
        }
        if (hit >= 0)
            evidence[hit] = (byte) Math.min(9, evidence[hit] + 3);
    }

    /* Match endpoints to established local wall segments. A straight wall
       constrains only its normal. Two independent normals constrain x and y. */
    private void correct(Frame f) {
        double xx = 0, xy = 0, yy = 0, bx = 0, by = 0;
        fix = "轮速推算";
        for (int i = 0; i < 3; ++i) {
            Frame.Ray r = f.rays[i];
            if (r.mm < 180 || r.mm > 3500)
                continue;
            double a = Math.toRadians(r.angle) + rotation;
            double ex = tx(r.x, r.y) + r.mm * Math.cos(a), ey = ty(r.x, r.y) + r.mm * Math.sin(a);
            int center = cell(ex, ey);
            if (center < 0)
                continue;
            double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
            int n = 0;
            for (int u = -2; u <= 2; u++)
                for (int v = -2; v <= 2; v++) {
                    int id = cell(xOf(center) + u * CELL, yOf(center) + v * CELL);
                    if (id < 0 || evidence[id] < 5)
                        continue;
                    double px = xOf(id) - ex, py = yOf(id) - ey;
                    sx += px;
                    sy += py;
                    sxx += px * px;
                    sxy += px * py;
                    syy += py * py;
                    n++;
                }
            if (n < 3)
                continue;
            sx /= n;
            sy /= n;
            double vx = sxx / n - sx * sx, vy = syy / n - sy * sy, cov = sxy / n - sx * sy;
            double spread = Math.hypot(vx - vy, 2 * cov);
            if (spread < CELL * CELL / 2.0 || spread < .80 * (vx + vy))
                continue;
            double tangent = .5 * Math.atan2(2 * cov, vx - vy);
            double nx = -Math.sin(tangent), ny = Math.cos(tangent);
            double residual = nx * sx + ny * sy;
            if (Math.abs(residual) > 240 || Math.abs(nx * Math.cos(a) + ny * Math.sin(a)) < .45)
                continue;
            xx += nx * nx;
            xy += nx * ny;
            yy += ny * ny;
            bx += nx * residual;
            by += ny * residual;
        }
        if (xx + yy < .5)
            return;
        boolean corner = xx * yy - xy * xy > .25;
        xx += .25;
        yy += .25;
        double det = xx * yy - xy * xy;
        double cx = (yy * bx - xy * by) / det, cy = (xx * by - xy * bx) / det;
        double scale = Math.min(.65, 100 / Math.max(1, Math.hypot(cx, cy)));
        dx += scale * cx;
        dy += scale * cy;
        fix = corner ? "超声双向校正" : "超声墙面校正";
    }

    /** Four-connected shortest path. Inflate obstacles by one cell around the chassis. */
    ArrayList<Integer> plan(int start, int goal, boolean frontier, boolean survey) {
        return plan(start, goal, frontier, survey, true);
    }

    ArrayList<Integer> plan(int start, int goal, boolean frontier, boolean survey, boolean wide) {
        ArrayList<Integer> result = new ArrayList<>();
        if (start < 0 || (!frontier && goal < 0))
            return result;
        int[] parent = new int[N * N], queue = new int[N * N];
        Arrays.fill(parent, -1);
        int head = 0, tail = 1, found = -1;
        queue[0] = start;
        parent[start] = start;
        int[] offsets = {N, 1, -1, -N};
        while (head < tail) {
            int cur = queue[head++];
            if ((!frontier && cur == goal)
                || (frontier && cur != start && !visited[cur]
                    && Math.hypot(worldX(cur) - x, worldY(cur) - y) >= 600 && nearUnknown(cur))) {
                found = cur;
                break;
            }
            for (int off : offsets) {
                int next = cur + off;
                if (next < 0 || next >= parent.length || Math.abs(next % N - cur % N) > 1
                    || parent[next] >= 0 || (!survey && evidence[next] >= 0) || !(wide ? clear(next) : passable(next)))
                    continue;
                parent[next] = cur;
                queue[tail++] = next;
            }
        }
        for (int id = found; id >= 0 && id != start; id = parent[id]) result.add(id);
        Collections.reverse(result);
        return result;
    }

    boolean visualStartReady() {
        return visualStartReady(evidence, cellAt(x, y));
    }

    static boolean visualStartReady(byte[] cells, int start) {
        if (start < 0 || start >= cells.length || cells[start] >= 0) return false;
        return (start >= N && cells[start - N] < 0)
            || (start + N < cells.length && cells[start + N] < 0)
            || (start % N > 0 && cells[start - 1] < 0)
            || (start % N < N - 1 && cells[start + 1] < 0);
    }

    int temporaryBlock = -1;
    boolean passable(int id) {
        return id >= 0 && id < evidence.length && id != temporaryBlock
            && evidence[id] < (fixed() ? 0 : 2);
    }

    boolean clear(int id) {
        if (!passable(id))
            return false;
        int row = id / N, col = id % N;
        if (row < 1 || col < 1 || row >= N - 1 || col >= N - 1)
            return false;
        for (int a = -1; a <= 1; a++)
            for (int b = -1; b <= 1; b++)
                if (evidence[id + a * N + b] >= 2)
                    return false;
        return true;
    }
    private boolean nearUnknown(int id) {
        return evidence[id + 1] == 0 || evidence[id - 1] == 0 || evidence[id + N] == 0
            || evidence[id - N] == 0;
    }
}
