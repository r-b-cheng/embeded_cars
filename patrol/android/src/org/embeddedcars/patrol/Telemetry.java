package org.embeddedcars.patrol;

import org.json.*;

final class Telemetry {
    private static final String[] IMU_ISSUES = {"暂无异常", "无新数据帧", "I²C 传输失败",
        "I²C 控制器忙", "SCL 或 SDA 为低", "I²C 总线已释放", "I²C 总线清除失败"};

    static JSONObject imuDiagnostic(int packed) throws JSONException {
        int reason = packed & 255;
        JSONObject result = object("reason",reason < IMU_ISSUES.length ? IMU_ISSUES[reason] : "未知", "code",packed);
        if (reason != 0) result.put("i2c_error_bits",(packed >> 8) & 255)
            .put("scl_high",(packed & (1 << 16)) != 0).put("sda_high",(packed & (1 << 17)) != 0);
        return result;
    }

    static JSONObject imuEvent(Frame f) throws JSONException {
        return object("id",f.eventId,"board_ms",f.eventMs,"event",(f.eventCode & 255) == 8 ? "IMU 掉线" : "IMU 恢复",
            "diagnostic",imuDiagnostic(f.eventCode >>> 8));
    }
    static JSONObject object(Object... pairs) throws JSONException {
        JSONObject result = new JSONObject();
        for (int i = 0; i < pairs.length; i += 2) result.put((String)pairs[i], pairs[i+1]);
        return result;
    }
    static JSONArray array(Object... values) {
        JSONArray a = new JSONArray();
        for (Object v : values) a.put(v);
        return a;
    }
    static JSONObject snapshot(Frame f, Grid g, String command) throws JSONException {
        JSONArray rays = new JSONArray(), accel = new JSONArray(), gyro = new JSONArray();
        for (int i = 0; i < 3; i++) {
            Frame.Ray r = f.rays[i];
            rays.put(object("sector", new String[]{"front","left","right"}[i], "stamp_ms",r.stamp,
                "range_mm",r.mm,"bearing_deg",f.bearing[i],"world_deg",r.angle,"origin_mm",array(r.x,r.y)));
            accel.put(f.imu[i] / 16384.0);
            gyro.put(f.imu[3+i] / 131.0);
        }
        JSONArray rows = new JSONArray();
        int cx = (int)Math.round((g.x - g.centerX) / g.cellMm), cy = (int)Math.round((g.y - g.centerY) / g.cellMm);
        for (int x = cx-5; x <= cx+5; x++) {
            StringBuilder row = new StringBuilder();
            for (int y = cy-5; y <= cy+5; y++) {
                int id = g.cellAt(g.centerX + x*g.cellMm, g.centerY + y*g.cellMm);
                int e = id < 0 ? 0 : g.evidence[id];
                row.append(x == cx && y == cy ? '@' : e >= 3 ? '#' : e < 0 ? '.' : '?');
            }
            rows.put(row.toString());
        }
        JSONObject snapshot = object("board_ms",f.boardMs,"state",Frame.STATES[f.state],"error",Frame.FAULTS[f.fault],
            "request",command,"applied",f.applied,"task_id",f.taskId,"task_target",f.target,
            "pwm_pct",array(f.pwmL,f.pwmR),"sonar",rays,"servo_target_deg",f.servo,
            "imu_ready",f.imuReady,"imu_ms",f.imuMs,"accel_g",accel,"gyro_deg_s",gyro,
            "pose_mm_deg",array(f.x,f.y,f.angle),"wheel_rpm",array(f.leftRpm10/10.0,f.rightRpm10/10.0),
            "wheel_mm_s",array(f.speed,f.rightSpeed),"wheel_counts",array(f.pulses,f.rightPulses),
            "wheel_mm",array(f.travel,f.rightTravel),"center_mm_s",f.centerSpeed,"center_mm",f.centerTravel,
            "uart_errors",f.uartErrors,"radio_resets",f.resets,"invalid_requests",f.badRequests,
            "max_control_interval_ms",f.maxTick,"flash_write_failed",f.logFailed,
            "flash_event_id_ms_code",array(f.eventId,f.eventMs,f.eventCode),
            "trace_id_ms_kind_a_b",array(f.traceId,f.traceMs,f.traceKind,f.traceA,f.traceB),"trace_skipped",f.skipped,
            "map_pose_mm_deg",array(Math.round(g.x),Math.round(g.y),Math.round(g.heading)),
            "cell_mm",g.cellMm,"map_origin_mm",array(g.centerX + (cx-5)*g.cellMm,g.centerY + (cy-5)*g.cellMm),"map_rows",rows);
        snapshot.put("map_wheel_yaw_updates",g.wheelYawUpdates).put("map_wall_yaw_updates",g.wallYawUpdates)
            .put("map_manual_alignments",g.manualAlignments);
        if (f.peripherals) snapshot.put("servo_mode",Frame.SERVO_MODES[f.servoMode])
            .put("sonar_enabled",f.sonarEnabled).put("sonar_stop_only",f.sonarStopOnly);
        if (f.diagnostics) snapshot.put("imu_last_issue",imuDiagnostic(f.imuDiag))
            .put("imu_reconfigurations",f.imuReconfigs).put("i2c_controller_resets",f.imuBusResets);
        return snapshot;
    }
}
