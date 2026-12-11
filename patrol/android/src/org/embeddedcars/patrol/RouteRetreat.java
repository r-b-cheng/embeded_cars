package org.embeddedcars.patrol;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Iterator;

/** A single, leased reverse task on the last observed straight approach. Coordinates in mm. */
final class RouteRetreat {
    private final ArrayDeque<Frame> approach = new ArrayDeque<>();
    private Frame stopped;
    private long stoppedAt, startedAt;
    private int taskId, distance;
    private boolean parking;
    String command;

    void clear() {
        approach.clear();
        stopped = null;
        command = null;
        parking = false;
    }

    void remember(Frame f) {
        if (!f.imuFresh() || !"G".equals(f.applied) || f.pwmL <= 0 || f.pwmR <= 0) {
            approach.clear();
            return;
        }
        Frame previous = approach.peekLast();
        if (previous != null && ((int)(f.boardMs-previous.boardMs) > 450 ||
                (int)(f.boardMs-previous.boardMs) <= 0 || previous.routeIndex != f.routeIndex)) approach.clear();
        while (!approach.isEmpty() && (int)(f.boardMs-approach.peekFirst().boardMs) > 3000) approach.removeFirst();
        approach.addLast(f);
    }

    void blocked(Frame f, long now) {
        stopped = f;
        stoppedAt = now;
        Frame last = approach.peekLast();
        if (last == null || (int)(f.boardMs-last.boardMs) < 0 || (int)(f.boardMs-last.boardMs) > 450 ||
                last.routeIndex != f.routeIndex) approach.clear();
    }

    private int retraceDistance(Frame f) {
        double angle = Math.toRadians(f.angle), behind = 0;
        for (Iterator<Frame> it = approach.descendingIterator(); it.hasNext();) {
            Frame p = it.next();
            double dx = f.x-p.x, dy = f.y-p.y;
            double along = dx*Math.cos(angle) + dy*Math.sin(angle);
            if (Math.abs(Grid.wrap(f.angle-p.angle)) > 8 || Math.abs(dx*Math.sin(angle)-dy*Math.cos(angle)) > 15 ||
                    along < behind-5 || along-behind > 65) break;
            behind = Math.max(behind, along);
        }
        // Leave braking room inside the part of the track actually observed.
        return Math.min(120, (int)behind-30);
    }

    boolean prepare(Grid grid, Frame f, Frame sonar, long now, int duty, List<Integer> goals,
                    ArrayList<Integer> avoided) {
        if (stopped == null || command != null || now-stoppedAt > 6000 ||
                Math.hypot(stopped.x-f.x, stopped.y-f.y) > 15 || Math.abs(Grid.wrap(stopped.angle-f.angle)) > 5 ||
                sonar == null || !sonar.parked() || !sonar.rawSonar ||
                sonar.leftRpm10 != 0 || sonar.rightRpm10 != 0 || !sonar.imuFresh() ||
                Math.hypot(sonar.x-f.x, sonar.y-f.y) > 10 || Math.abs(Grid.wrap(sonar.angle-f.angle)) > 5 ||
                (int)(sonar.boardMs-f.boardMs) < 0 || (int)(sonar.boardMs-f.boardMs) > 200)
            return false;
        int mask = (sonar.sonarFlags >> 3) & 7;
        if (mask == 0) return false;
        int back = retraceDistance(f);
        if (back < 80) return false;
        ArrayList<Integer> hits = new ArrayList<>();
        for (int i = 0; i < 3; i++) {
            if ((mask & (1 << i)) == 0) continue;
            Frame.Ray ray = sonar.rays[i];
            int age = (int)(sonar.boardMs-ray.stamp);
            if ((sonar.sonarFlags & (1 << (6+i))) != 0 || ray.mm < 20 || ray.mm > 4000 ||
                    age < -9 || age > (i == 0 ? 450 : 850) || Math.hypot(f.x-ray.x, f.y-ray.y) > 20 ||
                    Math.abs(Grid.wrap(ray.angle-f.angle-f.bearing[i])) > 8) return false;
            double beam = Math.toRadians(ray.angle);
            double dx = ray.x + ray.mm*Math.cos(beam) - f.x;
            double dy = ray.y + ray.mm*Math.sin(beam) - f.y;
            double angle = Math.toRadians(f.angle);
            double gap = i == 0 ? dx*Math.cos(angle) + dy*Math.sin(angle) :
                (i == 1 ? 1 : -1)*(dy*Math.cos(angle)-dx*Math.sin(angle))-75;
            if (gap > 70) return false; // A latch awaiting release is not a new obstacle location.
            int cell = grid.cellAt(grid.tx(f.x+dx, f.y+dy), grid.ty(f.x+dx, f.y+dy));
            if (cell < 0 || avoided.contains(cell)) return false;
            if (!hits.contains(cell)) hits.add(cell);
        }
        double heading = Math.toRadians(grid.heading);
        double x = grid.x-back*Math.cos(heading), y = grid.y-back*Math.sin(heading);
        if (!grid.clearBoardSegment(grid.x, grid.y, x, y)) return false;
        ArrayList<Integer> blocks = new ArrayList<>(avoided);
        blocks.addAll(hits);
        ArrayList<Integer> detour = plan(grid, x, y, goals, blocks);
        if (detour.isEmpty() || detour.size() > 48) return false;
        avoided.addAll(hits);
        taskId = f.taskId % 65535 + 1;
        distance = back;
        startedAt = now;
        stopped = f;
        command = "D " + taskId + " " + (-back) + " " + Math.min(duty, 45) + " 1";
        return true;
    }

    static ArrayList<Integer> plan(Grid grid, double x, double y, List<Integer> goals, List<Integer> avoided) {
        if (avoided.isEmpty()) return Pilot.boardPath(grid, new ArrayList<>(goals));
        Grid planning = grid.restarted();
        for (int cell : avoided) planning.evidence[cell] = 8;
        planning.temporaryBlock = grid.temporaryBlock;
        planning.x = x;
        planning.y = y;
        return Pilot.boardPath(planning, new ArrayList<>(goals));
    }

    // Returns false on an unexpected acknowledgement. S must be acknowledged before upload.
    boolean acknowledge(Frame f, long now) {
        if (parking) {
            if (f.parked()) { clear(); return true; }
            return now-startedAt <= 4500;
        }
        double a = Math.toRadians(stopped.angle), dx = stopped.x-f.x, dy = stopped.y-f.y;
        double progress = dx*Math.cos(a)+dy*Math.sin(a);
        if (!f.imuFresh() || f.state == 2 || f.fault != 0 || f.taskId != taskId ||
                !"D".equals(f.applied) || f.target != -distance || now-startedAt > 4000 ||
                Math.abs(Grid.wrap(f.angle-stopped.angle)) > 10 ||
                Math.abs(dx*Math.sin(a)-dy*Math.cos(a)) > 20 || progress < -10 || progress > distance+30)
            return false;
        if (f.state == 6) {
            if (Math.abs(progress-distance) > 30) return false;
            parking = true;
            command = "S";
        }
        return true;
    }
}
