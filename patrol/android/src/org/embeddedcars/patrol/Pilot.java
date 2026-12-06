package org.embeddedcars.patrol;

import java.util.ArrayList;

final class Pilot {
    private static final int BODY_HALF_WIDTH_MM = 75, SIDE_STOP_MM = 50, TURN_CLEAR_RADIUS_MM = 200;
    private static final int FRONT_DETOUR_MM = 480, DETOUR_SIDE_GAP_MM = 75, DETOUR_FORWARD_MARGIN_MM = 125;
    private static final int STRAIGHT_LOOKAHEAD_MM = 800;
    enum Mode { IDLE, ROUTE, SURVEY, EXPLORE }
    Mode mode = Mode.IDLE;
    final ArrayList<Integer> goals = new ArrayList<>(), path = new ArrayList<>();
    String status = "待命";
    private long progressAt, noEchoSince, blockUntil;
    private double progressX, progressY, scanTurn, lastHeading;
    private boolean searching, detouring, waitingForStop;

    void stop(String why) {
        mode = Mode.IDLE;
        path.clear();
        status = why;
    }
    void start(Mode m, Grid g, long now) {
        path.clear();
        if (g.visionReference && !g.visualStartReady()) {
            stop("起点周围还没有连通的已确认地面");
            return;
        }
        if (m != Mode.EXPLORE && goals.isEmpty()) {
            stop("先点地图添加途经点");
            return;
        }
        mode = m;
        searching = detouring = waitingForStop = false;
        blockUntil = noEchoSince = 0;
        g.temporaryBlock = -1;
        progressAt = now;
        progressX = g.x;
        progressY = g.y;
    }

    char step(Grid g, Frame f, long now) {
        if (mode == Mode.IDLE)
            return 'S';
        if (f.state == 5 || f.state == 4 || f.state >= 7) {
            stop("车端已停止，请重新启动任务");
            return 'S';
        }
        if (waitingForStop && !f.parked()) return 'S';
        waitingForStop = false;
        if (Math.hypot(g.x - progressX, g.y - progressY) > 180) {
            progressAt = now;
            progressX = g.x;
            progressY = g.y;
        }
        if (now - progressAt > 24000) {
            stop("未能继续推进，任务已暂停");
            return 'S';
        }
        int here = Grid.cell(g.x, g.y);
        if (here < 0) {
            stop("已到地图边界");
            return 'S';
        }

        if (now >= blockUntil)
            g.temporaryBlock = -1;
        // Invalidate a route when new sonar evidence blocks any remaining cell.
        for (int id : path)
            if (!(detouring ? g.clear(id) : g.passable(id))) {
                path.clear();
                break;
            }
        while (!path.isEmpty() && distanceTo(g, path.get(0)) < (detouring ? 55 : 85))
            path.remove(0);
        if (mode != Mode.EXPLORE) {
            while (!goals.isEmpty() && near(g, goals.get(0))) {
                goals.remove(0);
                path.clear();
                detouring = false;
            }
            if (goals.isEmpty()) {
                stop("路线已完成");
                return 'S';
            }
        }
        if (path.isEmpty()) {
            int target = mode == Mode.EXPLORE ? -1 : goals.get(0);
            if (target == here && target >= 0)
                path.add(target);
            else {
                path.addAll(g.plan(here, target, mode == Mode.EXPLORE, mode == Mode.SURVEY));
                if (path.isEmpty() && !detouring && mode != Mode.EXPLORE)
                    path.addAll(g.plan(here, target, false, mode == Mode.SURVEY, false));
            }
            if (path.isEmpty() && detouring) {
                stop("未找到有净空的绕行路线");
                return 'S';
            }
            if (path.isEmpty() && g.visionReference) {
                stop("没有连通的已扫描路线 · 请补扫地面");
                return 'S';
            }
            if (path.isEmpty())
                return search(g, f, now);
        }
        searching = false;
        int next = path.get(0);
        int aim = steeringTarget(g);
        double desired = Math.toDegrees(Math.atan2(Grid.yOf(aim) - g.y, Grid.xOf(aim) - g.x));
        double error = Grid.wrap(desired - g.heading);
        char cmd = Math.abs(error) > 17 ? (error > 0 ? 'L' : 'R') : 'F';
        double left = sideGap(f, 1), right = sideGap(f, 2);
        double side = Math.min(left, right);
        if (!currentRay(f, 0) || (!Double.isFinite(side)) ||
            ((cmd != 'F' || detouring) && !Double.isFinite(Math.max(left, right))))
            return waitForEcho(now);
        noEchoSince = 0;
        if (side < SIDE_STOP_MM) {
            status = "侧面净距小于 5 cm，已停车";
            return 'S';
        }
        if (cmd != 'F' && !canTurn(g, f, side)) {
            if (detouring) stop("绕行转向空间不足，已停车");
            else status = "转向空间不足，已停车";
            return 'S';
        }

        double nextDistance = distanceTo(g, next);
        double ahead = frontGap(f);
        if (cmd == 'F' && ahead <= FRONT_DETOUR_MM &&
            ahead <= nextDistance + TURN_CLEAR_RADIUS_MM + Grid.CELL / 2 + BODY_HALF_WIDTH_MM) {
            g.confirmedObstacle(f.rays[0]);
            if (g.clear(next)) {
                g.temporaryBlock = next;
                blockUntil = now + 4000;
            }
            path.clear();
            detouring = waitingForStop = true;
            status = "前方受阻，停车后绕行";
            return 'S';
        }

        if (detouring) {
            if (!g.clearApproach(next) || side < DETOUR_SIDE_GAP_MM) {
                stop("绕行净空不足，已停车");
                return 'S';
            }
            if (cmd == 'F') {
                if (ahead < nextDistance + DETOUR_FORWARD_MARGIN_MM) {
                    stop("绕行方向的前方净空不足");
                    return 'S';
                }
                if (g.evidence[next] >= 0) {
                    status = "停车确认绕行方向的空地";
                    return 'S';
                }
            }
        }

        status = detouring ? "执行绕行路线" : mode == Mode.EXPLORE ? "自主探索" : "执行路线";
        return cmd;
    }

    private char waitForEcho(long now) {
        if (noEchoSince == 0) noEchoSince = now;
        status = "等待有效回波";
        if (now - noEchoSince > 3500)
            stop("回波持续缺失，任务已暂停");
        return 'S';
    }

    private int bearing(Frame f, int sector) {
        return f.full ? f.bearing[sector] : sector == 0 ? 0 : sector == 1 ? 35 : -35;
    }

    private boolean currentRay(Frame f, int sector) {
        Frame.Ray r = f.rays[sector];
        return r.mm >= 20 && r.mm <= 4000 && (!f.extended ||
            ((f.boardMs - r.stamp) & 0xffffffffL) <= (sector == 0 ? 450 : 850) &&
            Math.abs(Grid.wrap(f.angle + bearing(f, sector) - r.angle)) <= (sector == 0 ? 14 : 25) &&
            Math.abs(f.x - r.x) <= 100 && Math.abs(f.y - r.y) <= 100);
    }

    private double sideGap(Frame f, int sector) {
        if (!currentRay(f, sector)) return Double.POSITIVE_INFINITY;
        Frame.Ray r = f.rays[sector];
        double beam = Math.toRadians(bearing(f, sector));
        double angle = Math.toRadians(r.angle) - beam;
        double hit = (r.y - f.y) * Math.cos(angle) - (r.x - f.x) * Math.sin(angle) + r.mm * Math.sin(beam);
        return (sector == 1 ? hit : -hit) - BODY_HALF_WIDTH_MM;
    }

    private double frontGap(Frame f) {
        Frame.Ray r = f.rays[0];
        double angle = Math.toRadians(r.angle);
        return r.mm + (r.x - f.x) * Math.cos(angle) + (r.y - f.y) * Math.sin(angle);
    }

    private boolean canTurn(Grid g, Frame f, double side) {
        return frontGap(f) >= TURN_CLEAR_RADIUS_MM && side >= TURN_CLEAR_RADIUS_MM - BODY_HALF_WIDTH_MM
            && g.clearTurn(TURN_CLEAR_RADIUS_MM);
    }

    // Share the end of the current straight leg with the board. Keep checking
    // obstacles against the nearest waypoint and never look through a corner.
    private int steeringTarget(Grid g) {
        int first = path.get(0);
        if (detouring || path.size() == 1) return first;
        int dx = Grid.xOf(path.get(1)) - Grid.xOf(first), dy = Grid.yOf(path.get(1)) - Grid.yOf(first);
        double crossTrack = dx == 0 ? g.x - Grid.xOf(first) : g.y - Grid.yOf(first);
        if (Math.abs(crossTrack) > 55) return first;
        int last = first;
        for (int i = 1; i < path.size(); i++) {
            int next = path.get(i);
            if (Grid.xOf(next) - Grid.xOf(last) != dx || Grid.yOf(next) - Grid.yOf(last) != dy ||
                Math.hypot(Grid.xOf(next) - g.x, Grid.yOf(next) - g.y) > STRAIGHT_LOOKAHEAD_MM)
                break;
            last = next;
        }
        return last;
    }

    String wireCommand(Grid g, char motion) {
        if (mode != Mode.IDLE && motion != 'S' && !searching && !path.isEmpty())
            return g.waypoint(steeringTarget(g));
        return Character.toString(motion);
    }

    private char search(Grid g, Frame f, long now) {
        double left = sideGap(f, 1), right = sideGap(f, 2);
        if (!currentRay(f, 0) || !Double.isFinite(left) || !Double.isFinite(right))
            return waitForEcho(now);
        noEchoSince = 0;
        if (!canTurn(g, f, Math.min(left, right))) {
            status = "原地扫描空间不足，已停车";
            return 'S';
        }
        if (!searching) {
            searching = true;
            scanTurn = 0;
            lastHeading = g.heading;
        }
        scanTurn += Math.abs(Grid.wrap(g.heading - lastHeading));
        lastHeading = g.heading;
        if (scanTurn > 350) {
            stop("扫描完成，未找到可达路径");
            return 'S';
        }
        status = "原地扫描可通行方向";
        return left >= right ? 'L' : 'R';
    }
    private boolean near(Grid g, int id) {
        return distanceTo(g, id) < 85;
    }

    private double distanceTo(Grid g, int id) {
        return Math.hypot(Grid.xOf(id) - g.x, Grid.yOf(id) - g.y);
    }
}
