package org.embeddedcars.patrol;

final class Frame {
    static final int FRONT_STOP_MM = 50, MAX_SERVO_ANGLE = 35;

    static final class Ray {
        long stamp;
        int mm, x, y, angle;
    }
    final Ray[] rays = new Ray[3];
    int state, x, y, angle;
    double preciseHeading;
    int proximityMask = -1;
    int[] mapRows;
    int mapStatus, mapTiles, dirtyTiles, mapLegs;
    static boolean warningReply(String command) {
        return command.equals("K Q 3") || (command.startsWith("K ") && command.endsWith(" 2") &&
            command.length()>4 && "FLRBDA".indexOf(command.charAt(2))>=0);
    }
    boolean hasPreciseHeading;
    double headingDegrees() { return hasPreciseHeading ? preciseHeading : angle; }

    boolean full, peripherals, sonarEnabled, diagnostics, rawSonar;
    int servoMode, imuDiag, sonarFlags;
    long scanEpoch, imuReconfigs, imuBusResets;
    long boardMs, imuMs, rightPulses, rightTravel, centerTravel, uartErrors, resets, badRequests, maxTick;
    long eventId, eventMs, traceId, traceMs, skipped;
    int rightSpeed, leftRpm10, rightRpm10, centerSpeed, pwmL, pwmR, target, servo, fault;
    int eventCode, traceKind, traceA, traceB;
    int[] imu = new int[6], bearing = new int[3];
    String applied;
    static final String[] STATES = {"待命","行驶","障碍停车","回波无效","指令超时","SW1停车","目标完成","反馈异常","驱动线异常"};
    static final String[] FAULTS = {"正常","IMU未就绪","左轮无脉冲","右轮无脉冲","任务超时或无反馈","转向相反","停车电平异常"};
    static final String[] SERVO_MODES = {"自动扫描", "固定正前", "固定左侧", "固定右侧", "关闭舵机信号"};
    boolean extended, imuReady, logFailed, sonarStopOnly;
    static final int ROUTE_LOADING = 1, ROUTE_ACTIVE = 2, ROUTE_DONE = 3, ROUTE_ABORTED = 4, ROUTE_BLOCKED = 5;
    int routeId, routeStatus, routeIndex, routeCount;
    int speed, taskId;
    long pulses, travel;

    boolean imuFresh() {
        int ageMs = (int)(boardMs - imuMs);
        return imuReady && (!full || (ageMs >= -9 && ageMs <= 100));
    }

    boolean imuFeedbackFault() {
        return full && state == 7 && fault == 1;
    }

    boolean parked() {
        return state == 0 && (!full || ("S".equals(applied) && pwmL == 0 && pwmR == 0 && fault == 0));
    }

    static boolean continuesUptime(long previous, long current, long elapsed) {
        if (previous < 0 || elapsed < 0) return false;
        long boardElapsed = (current - previous) & 0xffffffffL;
        return Math.abs(boardElapsed - elapsed) <= 1500;
    }

    boolean fixedSonarAt(int degrees) {
        return parked() && peripherals && servoMode == 1 && sonarEnabled && servo == degrees;
    }

    static Frame parse(String line, int seq) {
        return parse(line, seq, "");
    }

    static Frame parse(String line, int seq, String command) {
        String[] t = line.split(" ", -1);
        boolean rawSonar = "P O".equals(command);
        boolean routeProtocol = command.startsWith("K ");
        boolean compact = command.startsWith("K V ");
        boolean validLength = compact ? t.length == (command.startsWith("K V R ") ? 86 : 78) : warningReply(command) ? t.length == 75 : rawSonar || routeProtocol ? t.length == 74 :
            t.length == 21 || t.length == 37 || t.length == 64 || t.length == 67 || t.length == 70;
        if (!validLength || !t[0].equals("T") || Integer.parseInt(t[1]) != seq)
            throw new IllegalArgumentException("响应序号或格式错误");
        Frame f = new Frame();
        f.state = Integer.parseInt(t[2]);
        f.x = Integer.parseInt(t[3]);
        f.y = Integer.parseInt(t[4]);
        int heading = Integer.parseInt(t[5]);
        f.hasPreciseHeading = command.startsWith("P ");
        f.preciseHeading = f.hasPreciseHeading ? heading / 1000.0 : heading;
        f.angle = (int)Math.round(f.preciseHeading);
        f.rawSonar = rawSonar;
        if (rawSonar) f.sonarFlags = Integer.parseInt(t[73]);
        f.diagnostics = t.length >= 70;
        f.peripherals = t.length >= 67;
        f.full = t.length >= 64;
        f.extended = t.length >= 37;
        if (f.extended) {
            f.boardMs = Long.parseLong(t[21]);
            f.pulses = Long.parseLong(t[22]);
            f.travel = Long.parseLong(t[23]);
            f.speed = Integer.parseInt(t[24]);
            f.imuReady = Integer.parseInt(t[25]) == 1;
            f.taskId = Integer.parseInt(t[26]);
            for (int i = 0; i < 6; i++) f.imu[i] = Integer.parseInt(t[27+i]);
            f.eventId = Long.parseLong(t[33]);
            f.eventMs = Long.parseLong(t[34]);
            f.eventCode = Integer.parseInt(t[35]);
            f.logFailed = Integer.parseInt(t[36]) != 0;
        }
        if (f.peripherals) {
            f.servoMode = Integer.parseInt(t[64]);
            int sonar = Integer.parseInt(t[65]);
            f.scanEpoch = Long.parseLong(t[66]);
            if (f.servoMode < 0 || f.servoMode >= SERVO_MODES.length || sonar < 0 ||
                    sonar > (routeProtocol ? 2 : 1) ||
                    (f.servoMode == SERVO_MODES.length - 1 && sonar != 0) || (sonar == 2 && f.servoMode != 0))
                throw new IllegalArgumentException("外设状态");
            f.sonarEnabled = sonar != 0;
            f.sonarStopOnly = sonar == 2;
        }
        if (f.diagnostics) {
            f.imuDiag = Integer.parseInt(t[67]);
            f.imuReconfigs = Long.parseLong(t[68]);
            f.imuBusResets = Long.parseLong(t[69]);
        }
        if (warningReply(command)) {
            f.proximityMask = Integer.parseInt(t[74]);
            if (f.proximityMask < 0 || f.proximityMask > 7) throw new IllegalArgumentException("近障提示位无效");
        }
        if (routeProtocol) {
            f.routeId = Integer.parseInt(t[70]);
            f.routeStatus = Integer.parseInt(t[71]);
            f.routeIndex = Integer.parseInt(t[72]);
            f.routeCount = Integer.parseInt(t[73]);
            if (f.routeStatus < 0 || f.routeStatus > ROUTE_BLOCKED || f.routeCount < 0 || f.routeCount > 48 ||
                    f.routeIndex < 0 || f.routeIndex > f.routeCount)
                throw new IllegalArgumentException("路线状态");
        }
        if (compact) {
            if (command.startsWith("K V R ")) {
                f.mapRows=new int[8];
                for (int i=0;i<8;++i) {
                    f.mapRows[i]=Integer.parseInt(t[78+i]);
                    if (f.mapRows[i]<0 || f.mapRows[i]>65535) throw new IllegalArgumentException("地图格块数据无效");
                }
            }
            f.mapStatus = Integer.parseInt(t[74]);
            f.mapTiles = Integer.parseInt(t[75]);
            f.dirtyTiles = Integer.parseInt(t[76]);
            f.mapLegs = Integer.parseInt(t[77]);
            if (f.mapStatus < 0 || f.mapStatus > 10 || f.mapTiles < 0 || f.mapTiles > 16 ||
                f.dirtyTiles < 0 || f.dirtyTiles > f.mapTiles || f.mapLegs < 0 || f.mapLegs > 48)
                throw new IllegalArgumentException("板端地图状态无效");
        }
        if (f.full) {
            f.rightPulses = Long.parseLong(t[37]);
            f.rightTravel = Long.parseLong(t[38]);
            f.rightSpeed = Integer.parseInt(t[39]);
            f.leftRpm10 = Integer.parseInt(t[40]);
            f.rightRpm10 = Integer.parseInt(t[41]);
            f.centerSpeed = Integer.parseInt(t[42]);
            f.centerTravel = Long.parseLong(t[43]);
            f.pwmL = Integer.parseInt(t[44]);
            f.pwmR = Integer.parseInt(t[45]);
            f.applied = t[46];
            f.target = Integer.parseInt(t[47]);
            f.imuMs = Long.parseLong(t[48]);
            for (int i = 0; i < 3; i++) f.bearing[i] = Integer.parseInt(t[49+i]);
            f.servo = Integer.parseInt(t[52]);
            f.fault = Integer.parseInt(t[53]);
            if (f.fault < 0 || f.fault >= FAULTS.length) throw new IllegalArgumentException("故障码");
            f.uartErrors = Long.parseLong(t[54]);
            f.resets = Long.parseLong(t[55]);
            f.badRequests = Long.parseLong(t[56]);
            f.maxTick = Long.parseLong(t[57]);
            f.traceId = Long.parseLong(t[58]);
            f.traceMs = Long.parseLong(t[59]);
            f.traceKind = Integer.parseInt(t[60]);
            f.traceA = Integer.parseInt(t[61]);
            f.traceB = Integer.parseInt(t[62]);
            f.skipped = Long.parseLong(t[63]);
        }
        if (f.state < 0 || f.state > (f.extended ? 8 : 5))
            throw new IllegalArgumentException("未知车端状态");
        for (int i = 0; i < 3; i++) {
            int j = 6 + 5 * i;
            Ray r = new Ray();
            r.stamp = Long.parseLong(t[j]);
            r.mm = Integer.parseInt(t[j + 1]);
            r.x = Integer.parseInt(t[j + 2]);
            r.y = Integer.parseInt(t[j + 3]);
            r.angle = Integer.parseInt(t[j + 4]);
            f.rays[i] = r;
        }
        return f;
    }
}
