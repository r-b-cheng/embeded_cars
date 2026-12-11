package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.PriorityQueue;

/** Plans one upload at a time on confirmed ground. Each user goal ends a separate leg. */
final class BoardPlanner {
    private static final int PREFERRED_MM = 250;
    // Equivalent travel cost for an extra board waypoint (braking and turning).
    private static final int WAYPOINT_COST_MM = 40;
    private final Grid grid;
    private final float[] weights;
    private double[] best;
    private int[] parent;

    BoardPlanner(Grid grid) {
        this.grid = grid;
        weights = new float[grid.evidence.length];
    }

    // Distance from a cell centre to the nearest non-white cell's square, capped
    // at the preference radius. Cache only cells touched by this planning request.
    private float weight(int row, int col) {
        if (row < 0 || col < 0 || row >= grid.size || col >= grid.size) return 4;
        int id = row * grid.size + col;
        if (weights[id] != 0) return weights[id];
        double nearestSq = PREFERRED_MM * PREFERRED_MM;
        int rings = (int)Math.ceil(PREFERRED_MM / (double)grid.cellMm);
        for (int dr = -rings; dr <= rings; dr++) {
            for (int dc = -rings; dc <= rings; dc++) {
                int r = row + dr, c = col + dc;
                if (r >= 0 && c >= 0 && r < grid.size && c < grid.size && grid.boardFree(r * grid.size + c)) continue;
                double dx = Math.max(0, Math.abs(dr) - 0.5) * grid.cellMm;
                double dy = Math.max(0, Math.abs(dc) - 0.5) * grid.cellMm;
                nearestSq = Math.min(nearestSq, dx * dx + dy * dy);
            }
        }
        double deficit = 1 - Math.sqrt(nearestSq) / PREFERRED_MM;
        return weights[id] = (float)(1 + 3 * deficit * deficit);
    }

    // Integrate the interpolated cost along the actual segment. Hard clearance
    // is always checked separately, including for diagonal and smoothed edges.
    private double cost(double x, double y, int target) {
        double dx = grid.worldX(target) - x, dy = grid.worldY(target) - y;
        double length = Math.hypot(dx, dy);
        int steps = Math.max(1, (int)Math.ceil(2 * length / grid.cellMm));
        double sum = 0;
        for (int i = 0; i < steps; i++) {
            double t = (i + 0.5) / steps;
            double r = grid.mid + (x + t * dx - grid.centerX) / grid.cellMm;
            double c = grid.mid + (y + t * dy - grid.centerY) / grid.cellMm;
            int row = (int)Math.floor(r), col = (int)Math.floor(c);
            double a = r - row, b = c - col;
            sum += (1-a) * ((1-b)*weight(row,col) + b*weight(row,col+1))
                 + a * ((1-b)*weight(row+1,col) + b*weight(row+1,col+1));
        }
        return length * (sum / steps);
    }

    private static final class Node implements Comparable<Node> {
        final int id;
        final double cost, estimate;
        Node(int id, double cost, double remaining) {
            this.id = id;
            this.cost = cost;
            this.estimate = cost + remaining;
        }
        public int compareTo(Node other) {
            int order = Double.compare(estimate, other.estimate);
            return order == 0 ? Double.compare(other.cost, cost) : order;
        }
    }

    ArrayList<Integer> leg(double x, double y, int goal) {
        ArrayList<Integer> route = new ArrayList<>();
        int start = grid.cellAt(x, y);
        if (!grid.boardFree(start) || !grid.boardFree(goal) || !grid.clearBoardPoint(x, y)
                || !grid.clearBoardPoint(grid.worldX(goal), grid.worldY(goal))) return route;
        double direct = Double.POSITIVE_INFINITY;
        int gx = grid.worldX(goal), gy = grid.worldY(goal);
        double distance = Math.hypot(gx-x, gy-y);
        if (grid.clearBoardLeg(x, y, goal)) {
            direct = cost(x, y, goal);
            route.add(goal);
            if (direct <= distance + 1e-6 || start == goal) return route;
        }
        if (best == null) {
            best = new double[weights.length];
            parent = new int[weights.length];
        }
        Arrays.fill(best, Double.POSITIVE_INFINITY);
        PriorityQueue<Node> open = new PriorityQueue<>();
        best[start] = 0;
        open.add(new Node(start, 0, distance));
        while (!open.isEmpty()) {
            Node cur = open.remove();
            if (cur.cost != best[cur.id]) continue;
            if (cur.id == goal) {
                ArrayList<Integer> path = new ArrayList<>();
                for (int id = goal; id != start; id = parent[id]) path.add(id);
                Collections.reverse(path);
                return smooth(x, y, path, route, direct);
            }
            // The direct line remains a candidate even when it grazes a wall.
            if (cur.estimate >= direct) break;
            double cx = cur.id == start ? x : grid.worldX(cur.id);
            double cy = cur.id == start ? y : grid.worldY(cur.id);
            int row = cur.id / grid.size, col = cur.id % grid.size;
            for (int dr = -1; dr <= 1; dr++) {
                for (int dc = -1; dc <= 1; dc++) {
                    int r = row + dr, c = col + dc;
                    if (r < 0 || c < 0 || r >= grid.size || c >= grid.size || (dr == 0 && dc == 0)) continue;
                    int next = r * grid.size + c;
                    if (!grid.boardFree(next) || best[next] <= cur.cost || !grid.clearBoardLeg(cx, cy, next)) continue;
                    double candidate = cur.cost + cost(cx, cy, next);
                    if (candidate >= best[next]) continue;
                    best[next] = candidate;
                    parent[next] = cur.id;
                    open.add(new Node(next, candidate, Math.hypot(grid.worldX(next)-gx, grid.worldY(next)-gy)));
                }
            }
        }
        return route;
    }

    private ArrayList<Integer> smooth(double x, double y, ArrayList<Integer> path,
                                      ArrayList<Integer> directRoute, double directCost) {
        ArrayList<Integer> result = new ArrayList<>();
        double total = 0;
        int first = 0;
        while (first < path.size()) {
            int last = first;
            double before = first == 0 ? 0 : best[path.get(first-1)];
            double accepted = best[path.get(first)] - before;
            for (int i = first+1; i < path.size(); i++) {
                int target = path.get(i);
                if (!grid.clearBoardLeg(x, y, target)) break;
                double shortcut = cost(x, y, target);
                if (shortcut > best[target] - before + WAYPOINT_COST_MM) break;
                accepted = shortcut;
                last = i;
            }
            int target = path.get(last);
            result.add(target);
            x = grid.worldX(target);
            y = grid.worldY(target);
            total += accepted;
            first = last + 1;
        }
        return directCost <= total + (result.size() - 1) * WAYPOINT_COST_MM ? directRoute : result;
    }
}
