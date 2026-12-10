package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;

final class Pilot {
    private static final int BODY_HALF_WIDTH_MM = 75, SIDE_STOP_MM = 50, TURN_CLEAR_RADIUS_MM = 200;
    private static final int FRONT_DETOUR_MM = 480, DETOUR_SIDE_GAP_MM = 75, DETOUR_FORWARD_MARGIN_MM = 125;
    private static final int STRAIGHT_LOOKAHEAD_MM = 800;
    private static final int MANUAL_ARRIVAL_MM = 55, MANUAL_DRIVE_RADIUS_MM = 100;
    private static final int BOARD_DRIVE_RADIUS_MM = 50, BOARD_PREFERRED_TURN_MM = 125;
    private static final int[] DIRECTIONS = {Grid.N, 1, -Grid.N, -1};
    enum Mode { IDLE, ROUTE, SURVEY, EXPLORE }
    Mode mode = Mode.IDLE;
    final ArrayList<Integer> goals = new ArrayList<>(), path = new ArrayList<>();
    String status = "待命";
    private boolean waitingForImu;
    private long imuStableSince, lastImuStamp, lastRecoveryFrameAt, lastRecoveryBoardMs;
    private char scanDirection;
    private long lastFrontAt = -1;
    private int lastFrontMm, lastFrontHeading, lastFrontX, lastFrontY;
    private final long[] recoveryScan = new long[3];
    private boolean recoveringEcho;
    private long progressAt, noEchoSince, blockUntil;
    private double progressX, progressY, scanTurn, lastHeading;
    private boolean searching, detouring, waitingForStop;

    void stop(String why) {
        mode = Mode.IDLE;
        waitingForImu = false;
        recoveringEcho = false;
        path.clear();
        status = why;
    }
    void start(Mode m, Grid g, long now) {
        path.clear();
        if (g.fixed() && !g.visualStartReady()) {
            stop(g.manual() ? "小车不在连通的通行格内" : "起点周围还没有连通的已确认地面");
            return;
        }
        if (m != Mode.EXPLORE && goals.isEmpty()) {
            stop("先点地图添加途经点");
            return;
        }
        mode = m;
        scanDirection = 'L';
        waitingForImu = false;
        lastFrontAt = -1;
        recoveringEcho = false;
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
        if (f.sonarStopOnly && f.state == 2) {
            stop("5 cm 超声保护停车");
            return 'S';
        }
        boolean nearStopExplore = mode == Mode.EXPLORE && f.sonarStopOnly;
        if (f.state == 5 || f.state == 4 || (f.state >= 7 && !(nearStopExplore && f.imuFeedbackFault()))) {
            stop("车端已停止，请重新启动任务");
            return 'S';
        }
        if (nearStopExplore) return exploreWithNearStop(g, f, now);
        if (waitingForImu) {
            stop("探索保护模式已改变，请重新启动任务");
            return 'S';
        }
        if (waitingForStop && !f.parked()) return 'S';
        waitingForStop = false;
        if (Math.hypot(g.x - progressX, g.y - progressY) > 180) {
            progressAt = now;
            progressX = g.x;
            progressY = g.y;
        }
        if (!recoveringEcho && now - progressAt > 24000) {
            stop("未能继续推进，任务已暂停");
            return 'S';
        }
        int here = g.cellAt(g.x, g.y);
        if (here < 0 || (g.manual() && g.evidence[here] >= 0)) {
            stop("已到地图边界");
            return 'S';
        }

        if (now >= blockUntil)
            g.temporaryBlock = -1;
        // Invalidate a route when new sonar evidence blocks any remaining cell.
        for (int id : path)
            if (!(detouring && !g.manual() ? g.clear(id) : g.passable(id))) {
                path.clear();
                break;
            }
        while (!path.isEmpty() && distanceTo(g, path.get(0)) < (detouring || g.manual() ? MANUAL_ARRIVAL_MM : 85))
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
            if (g.manual())
                path.addAll(manualPath(g, target));
            else if (target == here && target >= 0)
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
            if (path.isEmpty() && (g.fixed() || f.sonarStopOnly)) {
                stop(g.manual() ? "没有净空足够的路线" : "没有连通的已知路线");
                return 'S';
            }
            if (path.isEmpty() && mode == Mode.EXPLORE) {
                int ahead = shortForwardFrontier(g, f);
                if (ahead >= 0) path.add(ahead);
            }
            if (path.isEmpty())
                return search(g, f, now);
        }
        searching = false;
        int next = path.get(0);
        int aim = steeringTarget(g);
        double desired = Math.toDegrees(Math.atan2(g.worldY(aim) - g.y, g.worldX(aim) - g.x));
        double error = Grid.wrap(desired - g.heading);
        char cmd = Math.abs(error) > 17 ? (error > 0 ? 'L' : 'R') : 'F';
        if (g.manual() && !clearApproach(g, g.x, g.y, aim, MANUAL_DRIVE_RADIUS_MM)) {
            stop("车身离障碍或地图边界太近，已停车");
            return 'S';
        }
        if (f.sonarStopOnly) {
            if (cmd != 'F' && !g.clearTurn(TURN_CLEAR_RADIUS_MM)) {
                stop("地图转向净空不足，已停车");
                return 'S';
            }
            status = "执行路线 · 超声仅 5 cm 停车";
            return cmd;
        }
        double left = sideGap(f, 1), right = sideGap(f, 2);
        double side = Math.min(left, right);
        if (!echoReady(f, now, cmd != 'F' || detouring, left, right)) return 'S';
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
        double obstacleLookahead = g.manual() ? distanceTo(g, aim) + MANUAL_DRIVE_RADIUS_MM
            : nextDistance + TURN_CLEAR_RADIUS_MM + g.cellMm / 2 + BODY_HALF_WIDTH_MM;
        if (cmd == 'F' && ahead <= FRONT_DETOUR_MM &&
            ahead <= obstacleLookahead) {
            g.confirmedObstacle(f.rays[0]);
            if (g.manual() ? g.passable(next) : g.clear(next)) {
                g.temporaryBlock = next;
                blockUntil = now + 4000;
            }
            path.clear();
            detouring = waitingForStop = true;
            status = "前方受阻，停车后绕行";
            return 'S';
        }

        if (detouring) {
            if ((!g.manual() && !g.clearApproach(next)) || side < DETOUR_SIDE_GAP_MM) {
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

    boolean waitingForImu() { return waitingForImu; }

    private boolean imuReadyForExplore(Frame f, long now) {
        if (!waitingForImu && f.imuFresh() && !f.imuFeedbackFault()) return true;
        if (!waitingForImu) {
            waitingForImu = true;
            imuStableSince = lastImuStamp = -1;
            lastFrontAt = -1;
            path.clear();
        } else if (!Frame.continuesUptime(lastRecoveryBoardMs, f.boardMs, now - lastRecoveryFrameAt)) {
            stop("车端时钟已改变，请确认位置并重新启动探索");
            return false;
        } else if (now - lastRecoveryFrameAt > 500) {
            imuStableSince = -1;
        }
        lastRecoveryBoardMs = f.boardMs;
        lastRecoveryFrameAt = now;
        if (!f.imuFresh() || !f.parked() || f.leftRpm10 != 0 || f.rightRpm10 != 0) {
            imuStableSince = -1;
            lastImuStamp = -1;
            status = "自主探索已暂停 · 等待 IMU 恢复和车轮停稳";
            return false;
        }
        // Require advancing sensor timestamps on an uninterrupted second of parked telemetry.
        if (lastImuStamp < 0 || (int)(f.imuMs - lastImuStamp) <= 0 || imuStableSince < 0)
            imuStableSince = now;
        lastImuStamp = f.imuMs;
        status = "自主探索已暂停 · 正在确认 IMU 持续更新";
        if (now - imuStableSince < 1000) return false;
        waitingForImu = false;
        return true;
    }

    private char exploreWithNearStop(Grid g, Frame f, long now) {
        if (!f.sonarEnabled || f.servoMode != 0 || (f.fault != 0 && !f.imuFeedbackFault())) {
            stop("探索已停止 · 请检查扫描、IMU 和驱动反馈");
            return 'S';
        }
        boolean front = currentRay(f, 0);
        double left = sideGap(f, 1), right = sideGap(f, 2);
        if ((front && frontGap(f) <= Frame.FRONT_STOP_MM) || Math.min(left, right) < SIDE_STOP_MM) {
            stop("5 cm 超声保护停车");
            return 'S';
        }
        if (!imuReadyForExplore(f, now)) return 'S';
        if (front) {
            lastFrontAt = now - (f.extended ? Math.max(0, (int)(f.boardMs - f.rays[0].stamp)) : 0);
            lastFrontMm = (int)frontGap(f);
            lastFrontHeading = f.angle;
            lastFrontX = f.x;
            lastFrontY = f.y;
        }
        // Bridge a missed ping only inside the recently observed forward corridor.
        double travel = Math.hypot(f.x - lastFrontX, f.y - lastFrontY);
        boolean recentFront = lastFrontAt >= 0 && now - lastFrontAt <= 800 && travel <= 100
            && Math.abs(Grid.wrap(f.angle - lastFrontHeading)) <= 10;
        double ahead = recentFront ? lastFrontMm - travel : 0;
        int here = g.cellAt(g.x, g.y);
        if (here < 0) {
            status = "自主探索 · 已到地图边界，等待确认位置";
            return 'S';
        }
        while (!path.isEmpty() && distanceTo(g, path.get(0)) < 85) path.remove(0);
        for (int id : path) {
            if (!g.clear(id) || g.evidence[id] >= 0) { path.clear(); break; }
        }
        if (path.isEmpty()) path.addAll(g.plan(here, -1, true, false));
        if (!path.isEmpty() && front) {
            int aim = steeringTarget(g);
            double turn = Grid.wrap(Math.toDegrees(Math.atan2(g.worldY(aim) - g.y, g.worldX(aim) - g.x)) - g.heading);
            if (Math.abs(turn) <= 17 && ahead > TURN_CLEAR_RADIUS_MM) {
                status = "自主探索 · 沿已测路线前进";
                return 'F';
            }
            if (Math.abs(turn) > 17 && canTurn(g, f, Math.min(sideGapIfKnown(f, 1), sideGapIfKnown(f, 2)))) {
                status = "自主探索 · 转向已测路线";
                return turn > 0 ? 'L' : 'R';
            }
        }
        path.clear(); // F or L/R below are direct commands, never the preceding waypoint.
        double h = Math.toRadians(g.heading);
        int next = g.cellAt(g.x + g.cellMm * Math.cos(h), g.y + g.cellMm * Math.sin(h));
        if (ahead > g.cellMm + BODY_HALF_WIDTH_MM && g.clear(next) && g.evidence[next] < 0 && g.clearApproach(next)) {
            status = front ? "自主探索 · 沿前方有效测距前进" : "自主探索 · 复用最近前向测距";
            return 'F';
        }
        // Keep sweeping in the same direction between pings. Missing echoes give no clearance evidence.
        boolean leftKnown = Double.isFinite(left), rightKnown = Double.isFinite(right);
        if (leftKnown && rightKnown) {
            if (left != right) scanDirection = left > right ? 'L' : 'R';
        } else if (leftKnown) {
            scanDirection = left >= TURN_CLEAR_RADIUS_MM - BODY_HALF_WIDTH_MM ? 'L' : 'R';
        } else if (rightKnown) {
            scanDirection = right >= TURN_CLEAR_RADIUS_MM - BODY_HALF_WIDTH_MM ? 'R' : 'L';
        }
        status = scanDirection == 'L' ? "自主探索 · 向左转动扫描" : "自主探索 · 向右转动扫描";
        return scanDirection;
    }

    private double sideGapIfKnown(Frame f, int sector) {
        double gap = sideGap(f, sector);
        return Double.isFinite(gap) ? gap : Double.NEGATIVE_INFINITY;
    }

    private boolean echoReady(Frame f, long now, boolean needBothSides, double leftGap, double rightGap) {
        boolean front = currentRay(f, 0);
        boolean left = Double.isFinite(leftGap), right = Double.isFinite(rightGap);
        boolean available = front && (needBothSides ? left && right : left || right);
        if (!available) {
            if (noEchoSince == 0) noEchoSince = now;
            String missing = (!front ? "前 " : "") + (!left ? "左 " : "") + (!right ? "右" : "");
            status = "等待有效回波 · " + missing.trim();
            if (now - noEchoSince > 3500) {
                if (mode != Mode.EXPLORE) {
                    stop("回波持续缺失，任务已暂停");
                    return false;
                }
                recoveringEcho = true;
                status += " · 已停车，测距恢复后继续";
            }
            Arrays.fill(recoveryScan, -1);
            return false;
        }
        if (recoveringEcho) {
            if (!f.parked()) {
                Arrays.fill(recoveryScan, -1);
                return false;
            }
            boolean frontUpdated = newRecoverySample(f, 0, front);
            boolean leftUpdated = newRecoverySample(f, 1, left);
            boolean rightUpdated = newRecoverySample(f, 2, right);
            if (!frontUpdated || !(needBothSides ? leftUpdated && rightUpdated : leftUpdated || rightUpdated)) {
                status = "自主探索已停车 · 正在确认第二轮有效回波";
                return false;
            }
            // Stationary sensor recovery does not count as time spent trying to advance.
            progressAt = Math.min(now, progressAt + now - noEchoSince);
            recoveringEcho = false;
        }
        noEchoSince = 0;
        return true;
    }

    private boolean newRecoverySample(Frame f, int sector, boolean valid) {
        if (!valid) {
            recoveryScan[sector] = -1;
            return false;
        }
        long stamp = f.rays[sector].stamp;
        if (recoveryScan[sector] == -1) recoveryScan[sector] = stamp;
        return stamp != recoveryScan[sector];
    }

    boolean waitingForScan() { return recoveringEcho; }

    private int bearing(Frame f, int sector) {
        return f.full ? f.bearing[sector] : sector == 0 ? 0 : sector == 1 ? 35 : -35;
    }

    private boolean currentRay(Frame f, int sector) {
        Frame.Ray r = f.rays[sector];
        // boardMs is the last 10 ms control tick. A ping can finish later in the same tick.
        int ageMs = (int)(f.boardMs - r.stamp);
        return r.mm >= 20 && r.mm <= 4000 && (!f.extended ||
            (ageMs >= -9 && ageMs <= (sector == 0 ? 450 : 850)) &&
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

    static ArrayList<Integer> manualPath(Grid g, int target) {
        return clearancePath(g, target, TURN_CLEAR_RADIUS_MM, MANUAL_DRIVE_RADIUS_MM);
    }

    static ArrayList<Integer> boardPath(Grid grid, ArrayList<Integer> goals) {
        ArrayList<Integer> route = new ArrayList<>();
        Grid pose = grid.restarted();
        if (!pose.manual()) pose.visionReference = true;
        pose.x = grid.x;
        pose.y = grid.y;
        pose.heading = grid.heading;
        for (int goal : goals) {
            if (!pose.passable(goal)) return new ArrayList<>();
            if (Math.hypot(pose.worldX(goal) - pose.x, pose.worldY(goal) - pose.y) < 50) continue;
            ArrayList<Integer> leg = clearancePath(pose, goal, BOARD_PREFERRED_TURN_MM, BOARD_DRIVE_RADIUS_MM);
            if (leg.isEmpty())
                leg = clearancePath(pose, goal, BOARD_DRIVE_RADIUS_MM, BOARD_DRIVE_RADIUS_MM);
            if (leg.isEmpty()) return leg;
            for (int i = 0; i < leg.size(); i++) {
                int id = leg.get(i);
                double x = pose.worldX(id), y = pose.worldY(id);
                double heading = Math.toDegrees(Math.atan2(y - pose.y, x - pose.x));
                pose.x = x;
                pose.y = y;
                pose.heading = heading;
                // Keep corners and each requested stop. The board tracks straight legs itself.
                if (i + 1 < leg.size()) {
                    int next = leg.get(i + 1);
                    double nextHeading = Math.toDegrees(Math.atan2(pose.worldY(next) - y, pose.worldX(next) - x));
                    if (Math.abs(Grid.wrap(nextHeading - heading)) < 1e-6) continue;
                }
                route.add(id);
            }
        }
        // The board acknowledges an already reached destination using its own 5 cm tolerance.
        if (route.isEmpty() && !goals.isEmpty()) route.add(goals.get(goals.size() - 1));
        return route;
    }

    private static ArrayList<Integer> clearancePath(Grid g, int target, int turnRadius, int driveRadius) {
        ArrayList<Integer> route = new ArrayList<>();
        int start = g.cellAt(g.x, g.y);
        if (!g.passable(start) || !g.passable(target)) return route;
        if (start == target && clearApproach(g, g.x, g.y, target, driveRadius)) {
            double angle = Math.toDegrees(Math.atan2(g.worldY(target) - g.y, g.worldX(target) - g.x));
            if (Math.abs(Grid.wrap(angle - g.heading)) <= 17 || g.clearTurn(turnRadius))
                route.add(target);
            return route;
        }
        // Each arrival direction has different clearance requirements at the next corner.
        int first = g.evidence.length * DIRECTIONS.length;
        int[] parent = new int[first + 1], queue = new int[first + 1];
        Arrays.fill(parent, -1);
        int head = 0, tail = 1;
        parent[first] = queue[0] = first;
        while (head < tail) {
            int state = queue[head++];
            boolean initial = state == first;
            int cell = initial ? start : state / DIRECTIONS.length;
            if (cell == target) {
                for (int step = state; step != first; step = parent[step]) route.add(step / DIRECTIONS.length);
                Collections.reverse(route);
                break;
            }
            double x = initial ? g.x : g.worldX(cell), y = initial ? g.y : g.worldY(cell);
            for (int dir = 0; dir < DIRECTIONS.length; dir++) {
                int next = cell + DIRECTIONS[dir];
                if (!g.passable(next) || Math.abs(next % Grid.N - cell % Grid.N) > 1) continue;
                int candidate = next * DIRECTIONS.length + dir;
                if (parent[candidate] >= 0) continue;
                double angle = Math.toDegrees(Math.atan2(g.worldY(next) - y, g.worldX(next) - x));
                boolean turn = initial ? Math.abs(Grid.wrap(angle - g.heading)) > 17 : state % DIRECTIONS.length != dir;
                if (turn && !g.clearFootprint(x, y, turnRadius)) continue;
                if (!clearApproach(g, x, y, next, driveRadius)) continue;
                queue[tail++] = candidate;
                parent[candidate] = state;
            }
        }
        return route;
    }

    private static boolean clearApproach(Grid g, double x, double y, int target, int radius) {
        double dx = g.worldX(target) - x, dy = g.worldY(target) - y;
        int steps = Math.max(1, (int)Math.ceil(Math.hypot(dx, dy) / 25));
        for (int i = 0; i <= steps; i++)
            if (!g.clearFootprint(x + dx * i / steps, y + dy * i / steps, radius)) return false;
        return true;
    }

    // Share the end of the current straight leg with the board. Keep checking
    // obstacles against the nearest waypoint and never look through a corner.
    private int steeringTarget(Grid g) {
        int first = path.get(0);
        if (detouring || path.size() == 1) return first;
        int dx = g.worldX(path.get(1)) - g.worldX(first), dy = g.worldY(path.get(1)) - g.worldY(first);
        double crossTrack = dx == 0 ? g.x - g.worldX(first) : g.y - g.worldY(first);
        if (Math.abs(crossTrack) > 55) return first;
        int last = first;
        for (int i = 1; i < path.size(); i++) {
            int next = path.get(i);
            if (g.worldX(next) - g.worldX(last) != dx || g.worldY(next) - g.worldY(last) != dy ||
                Math.hypot(g.worldX(next) - g.x, g.worldY(next) - g.y) > STRAIGHT_LOOKAHEAD_MM)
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

    // A nearby observed cell can be reachable even when the usual 60 cm frontier is not.
    private int shortForwardFrontier(Grid g, Frame f) {
        if (!currentRay(f, 0) || currentRay(f, 1) == currentRay(f, 2)) return -1;
        double heading = Math.toRadians(g.heading);
        int next = g.cellAt(g.x + g.cellMm * Math.cos(heading), g.y + g.cellMm * Math.sin(heading));
        if (!g.clear(next) || g.visited[next] || g.evidence[next] >= 0 || !g.clearApproach(next)) return -1;
        double dx = g.worldX(next) - g.x, dy = g.worldY(next) - g.y;
        double turn = Grid.wrap(Math.toDegrees(Math.atan2(dy, dx)) - g.heading);
        if (Math.abs(turn) > 17 || frontGap(f) <= Math.hypot(dx, dy) + TURN_CLEAR_RADIUS_MM + BODY_HALF_WIDTH_MM)
            return -1;
        return next;
    }

    private char search(Grid g, Frame f, long now) {
        double left = sideGap(f, 1), right = sideGap(f, 2);
        if (!echoReady(f, now, true, left, right)) return 'S';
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
        return distanceTo(g, id) < (g.manual() ? MANUAL_ARRIVAL_MM : 85);
    }

    private double distanceTo(Grid g, int id) {
        return Math.hypot(g.worldX(id) - g.x, g.worldY(id) - g.y);
    }
}
