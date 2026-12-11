package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.List;

/** Tracks only a route acknowledged by this phone. The board's index is the next unfinished waypoint. */
final class BoardRouteRecovery {
    enum Action { NONE, WAIT, RESUME, CANCEL }
    private final ArrayList<Integer> cells = new ArrayList<>();
    private int id, index;
    private long lastBoardMs, lastPhoneMs, stableSince, lastImuMs;
    boolean waiting, obstacle;
    int pwm;

    void track(Frame frame, List<Integer> path, int duty, long now) {
        clear();
        cells.addAll(path);
        id = frame.routeId;
        pwm = duty;
        lastBoardMs = frame.boardMs;
        lastPhoneMs = now;
    }

    boolean owns(Frame f) {
        return !cells.isEmpty() && f.routeId == id && f.routeCount == cells.size();
    }

    ArrayList<Integer> remaining() {
        return new ArrayList<>(cells.subList(index, cells.size()));
    }

    void clear() {
        cells.clear();
        index = 0;
        waiting = obstacle = false;
        lastImuMs = stableSince = -1;
    }

    Action observe(Frame f, long now, boolean closeStopsReleased) {
        if (cells.isEmpty()) return Action.NONE;
        boolean gap = now - lastPhoneMs > 500;
        boolean sameBoard = Frame.continuesUptime(lastBoardMs, f.boardMs, now - lastPhoneMs);
        lastBoardMs = f.boardMs;
        lastPhoneMs = now;
        if (!owns(f) || !sameBoard || !f.sonarStopOnly || !f.sonarEnabled || f.servoMode != 0 ||
                f.state == 4 || f.state == 5 || f.state == 8 || (f.fault != 0 && !f.imuFeedbackFault())) {
            boolean wasWaiting = waiting;
            clear();
            return wasWaiting ? Action.CANCEL : Action.NONE;
        }
        if (f.routeStatus == Frame.ROUTE_ACTIVE && !waiting) {
            index = f.routeIndex;
            return Action.NONE;
        }
        boolean blocked = f.routeStatus == Frame.ROUTE_BLOCKED;
        boolean aborted = f.routeStatus == Frame.ROUTE_ABORTED;
        if (!waiting) {
            if (!blocked && !(aborted && f.imuFeedbackFault())) {
                clear();
                return Action.NONE;
            }
            index = f.routeIndex;
            obstacle = blocked;
            waiting = true;
        }
        if (index < 0 || index >= cells.size() || index != f.routeIndex || (obstacle ? !blocked : !aborted)) {
            clear();
            return Action.CANCEL;
        }
        if (!f.parked() || !f.imuFresh() || f.leftRpm10 != 0 || f.rightRpm10 != 0 ||
                (obstacle && !closeStopsReleased)) {
            stableSince = lastImuMs = -1;
            return Action.WAIT;
        }
        if (gap || stableSince < 0 || (int)(f.imuMs - lastImuMs) <= 0) stableSince = now;
        lastImuMs = f.imuMs;
        return now - stableSince >= 1000 ? Action.RESUME : Action.WAIT;
    }
}
