package org.embeddedcars.patrol;

import java.util.ArrayList;
import java.util.List;

/** Tracks only a route acknowledged by this phone. The board's index is the next unfinished waypoint. */
final class BoardRouteRecovery {
    enum Action { NONE, WAIT, RESUME, CANCEL }
    private final ArrayList<Integer> cells = new ArrayList<>();
    final RouteRetreat retreat = new RouteRetreat();
    private final ArrayList<Integer> goalIndices = new ArrayList<>();
    private int id, index;
    private long blockedStableSince = -1;
    boolean canRetreat;
    ArrayList<Integer> remainingGoals() {
        ArrayList<Integer> result = new ArrayList<>();
        for (int i : goalIndices) if (i >= index) result.add(cells.get(i));
        return result;
    }
    private long lastBoardMs, lastPhoneMs, stableSince, lastImuMs;
    boolean waiting, obstacle;
    int pwm;

    void track(Frame frame, List<Integer> path, int duty, long now) {
        track(frame, path, path, duty, now);
    }

    void track(Frame frame, List<Integer> path, List<Integer> goals, int duty, long now) {
        clear();
        int goal = 0;
        for (int i = 0; i < path.size() && goal < goals.size(); i++) {
            if (path.get(i).equals(goals.get(goal))) { goalIndices.add(i); goal++; }
        }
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
        goalIndices.clear();
        retreat.clear();
        canRetreat = false;
        blockedStableSince = -1;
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
            retreat.remember(f);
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
            if (blocked) retreat.blocked(f, now);
            waiting = true;
        }
        if (index < 0 || index >= cells.size() || index != f.routeIndex || (obstacle ? !blocked : !aborted)) {
            clear();
            return Action.CANCEL;
        }
        boolean still = f.parked() && f.imuFresh() && f.leftRpm10 == 0 && f.rightRpm10 == 0;
        boolean advancing = (int)(f.imuMs-lastImuMs) > 0;
        canRetreat = false;
        if (obstacle && !closeStopsReleased && still) {
            if (gap || !advancing || blockedStableSince < 0) blockedStableSince = now;
            canRetreat = now-blockedStableSince >= 1000;
        } else blockedStableSince = -1;
        if (!still || (obstacle && !closeStopsReleased)) {
            stableSince = -1;
            lastImuMs = f.imuMs;
            return Action.WAIT;
        }
        if (gap || stableSince < 0 || (int)(f.imuMs - lastImuMs) <= 0) stableSince = now;
        lastImuMs = f.imuMs;
        return now - stableSince >= 1000 ? Action.RESUME : Action.WAIT;
    }
}
