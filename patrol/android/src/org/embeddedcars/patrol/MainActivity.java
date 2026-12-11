package org.embeddedcars.patrol;

import android.app.*;
import android.graphics.Color;
import android.content.Intent;
import android.text.InputType;
import android.net.*;
import android.os.*;
import android.view.*;
import android.widget.*;
import android.util.AtomicFile;
import java.io.*;
import java.net.*;
import java.util.Locale;
import java.util.Objects;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public final class MainActivity extends Activity {
    MapRules mapRules=MapRules.DEFAULT;
    Grid grid = new Grid();
    Pilot pilot = new Pilot();
    ActiveSonar localSonar;
    AtomicFile localSonarFile;
    boolean localActive() { return localSonar != null && localSonar.running; }
    HybridSonar hybrid;
    boolean hybridActive() { return hybrid != null && hybrid.running; }
    boolean mappingBusy() { return localActive() || hybridActive(); }
    MapView map;
    TextView info, ranges;
    VoiceInput voiceInput;
    AlertDialog voiceDialog;
    private static final int MAX_REVERSE_PWM = 60;
    private static final String ROUTE_UPLOAD_STATUS = "正在上传整条路线";
    int voicePwm;
    boolean warningProbeDone, manualWarningSupported;
    long proximityUntil;
    int proximityMask;

    private static final String ACTIVE_LOCKED_MAP = "active_locked_map";
    File lockedMapsDir;
    Button lockMap, explore, localMapping, hybridMapping;
    Button link, pwmControl, reverseHold, reverseDistance, peripheralControl;
    final Handler ui = new Handler(Looper.getMainLooper());
    final Runnable reconnect = this::openConnection;
    final ExecutorService worker = Executors.newSingleThreadExecutor();
    static final ThreadPoolExecutor mapWrites = new ThreadPoolExecutor(1,1,0,TimeUnit.SECONDS,
        new ArrayBlockingQueue<>(1),new ThreadPoolExecutor.DiscardOldestPolicy());
    volatile Socket socket;
    volatile ServerSocket listener;
    volatile int session;
    int seq, taskId;
    String task, pendingPeripheral;
    boolean preparingExploreScan;
    String restoreScanCommand, scanPreferenceKey;
    final java.util.ArrayList<Integer> boardRoute = new java.util.ArrayList<>();
    final java.util.ArrayList<Integer> routeGoals = new java.util.ArrayList<>(), avoidedCells = new java.util.ArrayList<>();
    final BoardRouteRecovery recovery = new BoardRouteRecovery();
    int boardRouteId, uploadedWaypoints, observedRouteId, routePwm;
    long nextRecoveryPlan;
    boolean boardRouteStop, needsMapOrigin, reportRouteAfterReconnect;
    Integer diagnosticAngle;
    DriveLog log;
    SmartPilot smart;
    TextView details;
    long received;
    String sent = "S", wirePrefix = "";
    static final int EXPORT_LOG = 7, VISION_MAP = 8, MANUAL_MAP = 9;
    boolean online, connecting, foreground, autoConnect = true;
    int motionPwm;
    char manual = 'S', desired = 'S';
    String address, connectHost, anchorHost;
    long anchorBoardMs = -1, anchorReceived;
    Frame last, latestImuEvent;
    AtomicFile file, manualFile;
    long saved, noRangeSince, initialStopSince;
    int dp(int n) {
        return Math.round(getResources().getDisplayMetrics().density * n);
    }

    public void onCreate(Bundle b) {
        super.onCreate(b);
        file = new AtomicFile(new File(getFilesDir(), "survey-v1"));
        localSonarFile = new AtomicFile(new File(getFilesDir(), "local-sonar-v1"));
        manualFile = new AtomicFile(new File(getFilesDir(), "manual-map-v1.json"));
        address = getPreferences(0).getString("host", "192.168.4.1");
        if (getPreferences(0).getBoolean("connect_by_ip", false)) connectHost = address;
        motionPwm = getPreferences(0).getInt("motion_pwm", 60);
        log = new DriveLog(getFilesDir());
        smart = new SmartPilot(this);
        mapRules=MapSettingsDialog.load(getPreferences(0));
        grid=Grid.patrol(mapRules);
        lockedMapsDir = getDir("locked-maps", MODE_PRIVATE);
        load();
        LinearLayout page = new LinearLayout(this);
        page.setOrientation(1);
        page.setBackgroundColor(0xfff8faf7);
        page.setOnApplyWindowInsetsListener((v, in) -> {
            page.setPadding(dp(10), in.getSystemWindowInsetTop(), dp(10), in.getSystemWindowInsetBottom());
            return in;
        });
        setContentView(page);
        LinearLayout head = row(page);
        TextView title = new TextView(this);
        title.setText("巡逻地图");
        title.setTextSize(23);
        title.setTextColor(0xff173e42);
        head.addView(title, new LinearLayout.LayoutParams(0, -2, 1));
        link = button(head, "连接", () -> {
            if (online) {
                autoConnect = false;
                disconnect("已断开",false,true);
            } else connectDialog();
        });
        button(head, "遥测", this::detailsDialog);
        button(head, "语音", () -> beginVoice(false));
        Button easter = button(head, "彩蛋", () -> beginVoice(true));
        easter.setTextColor(0xff00645a);
        info = new TextView(this);
        page.addView(info);
        map = new MapView(this);
        map.grid = grid;
        map.pilot = pilot;
        page.addView(map, new LinearLayout.LayoutParams(-1, 0, 1));
        map.tap = id -> {
            if (!mappingBusy() && !boardRouteRunning() && boardRoute.isEmpty() && pilot.mode == Pilot.Mode.IDLE && pilot.goals.size() < 48) {
                if ((grid.manual() || grid.lockedSurvey) && !grid.free(id)) {
                    pilot.status = "请选择白色通行格";
                    render();
                    return;
                }
                pilot.goals.add(id);
                pilot.status = grid.manual() ? "目标 " + grid.rowOf(id) + " 行 " + grid.columnOf(id) + " 列 · 已选 " + pilot.goals.size() + " 点"
                    : "已选 " + pilot.goals.size() + " 个途经点";
                if (stopOnly()) {
                    pilot.path.clear();
                    pilot.path.addAll(Pilot.boardPath(grid, pilot.goals));
                    if (pilot.path.isEmpty()) pilot.status += " · 暂无可行路线";
                    else if (pilot.path.size() > 48) pilot.status += " · 路线太长，请分段选择目标";
                    else pilot.status += " · 路线可行";
                } else if (grid.manual() && pilot.goals.size() == 1) {
                    pilot.path.clear();
                    pilot.path.addAll(stopOnly() ? Pilot.boardPath(grid, pilot.goals) : Pilot.manualPath(grid, id));
                    if (pilot.path.isEmpty() && id != grid.cellAt(grid.x, grid.y)) pilot.status += " · 暂无可行路线";
                }
                render();
            }
        };
        ranges = new TextView(this);
        page.addView(ranges);
        LinearLayout routes = row(page);
        button(routes, "走路线", () -> start(Pilot.Mode.SURVEY));
        button(routes, "图上导航", () -> start(Pilot.Mode.ROUTE));
        explore = button(routes, "自主探索", () -> {
            if (hybrid!=null && hybrid.open) HybridPanel.startAutoDialog(this);
            else start(Pilot.Mode.EXPLORE);
        });
        LinearLayout maps = row(page);
        button(maps, "地图", this::mapDialog);
        localMapping = button(maps, "建图", this::localSonarDialog);
        hybridMapping = button(maps, "混合图", () -> HybridPanel.dialog(this));
        lockMap = button(maps, "保存并锁定", this::saveLockedMap);
        button(row(page), "板端地图", this::compactDialog);
        LinearLayout drive = row(page);
        hold(drive, "左转", 'L');
        hold(drive, "前进", 'F');
        hold(drive, "右转", 'R');
        reverseHold = hold(drive, "按住倒车", 'B');
        reverseHold.setContentDescription("按住倒车，松手停车。操作前确认车尾空旷");
        pwmControl = button(drive, "PWM", this::pwmDialog);
        LinearLayout moves = row(page);
        button(moves, "持续前进", () -> {
            if (mappingBusy()) { halt("已取消局部建图 · 停稳后重新操作"); return; }
            if (last == null) { halt("请先连接小车"); return; }
            if (last.extended && !last.imuReady) { halt("保持车身静止，等待 IMU 就绪"); return; }
            halt("持续前进中 · 点停车结束");
            desired = manual = 'F';
        });
        button(moves, "定距前进", () -> targetDialog('F'));
        reverseDistance = button(moves, "定距倒车", () -> targetDialog('B'));
        button(moves, "定角转弯", () -> targetDialog('A'));
        button(moves, "导出日志", this::exportLog);
        LinearLayout actions = row(page);
        button(actions, "清路线", () -> {
            halt("路线已清空");
            pilot.goals.clear();
            render();
        });
        button(actions, "回到车位", () -> {
            map.panX += (map.getWidth() / 2f - map.sx(grid.y));
            map.panY += (map.getHeight() / 2f - map.sy(grid.x));
            map.invalidate();
        });
        button(actions, "智能", this::smartDialog);
        peripheralControl = button(actions, "外设", this::peripheralDialog);
        Button stop = button(actions, "停车", () -> {
            if (!online) {
                halt("当前离线 · 用车上 SW1 停车");
                return;
            }
            boardRouteStop = true;
            halt("已请求停车");
        });
        stop.setTextColor(Color.rgb(156, 47, 38));
        render();
    }
    LinearLayout row(LinearLayout p) {
        LinearLayout r = new LinearLayout(this);
        r.setGravity(Gravity.CENTER_VERTICAL);
        p.addView(r, new LinearLayout.LayoutParams(-1, -2));
        return r;
    }
    Button button(LinearLayout row, String name, Runnable action) {
        Button b = new Button(this);
        b.setText(name);
        b.setTextSize(14);
        b.setPadding(0, 0, 0, 0);
        row.addView(b, new LinearLayout.LayoutParams(0, dp(44), 1));
        b.setOnClickListener(v -> action.run());
        return b;
    }
    Button hold(LinearLayout row, String name, char motion) {
        Button b = button(row, name, () -> {});
        b.setOnTouchListener((v, e) -> {
            int action = e.getActionMasked();
            if (action == MotionEvent.ACTION_DOWN && mappingBusy()) {
                halt("已取消局部建图 · 停稳后重新操作"); return true;
            }
            if (action == MotionEvent.ACTION_DOWN && online && last != null) {
                if (motion == 'B' && (!reverseMotion() || !last.imuReady)) return true;
                if (motion == 'F' && last.extended && !last.imuReady) {
                    halt("保持车身静止，等待 IMU 就绪");
                    return true;
                }
                halt(motion == 'B' ? "倒车 · 留意车尾 · 松手停车" : "手动 · 松手停车");
                manual = desired = motion;
                render();
                return true;
            }
            if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL ||
                action == MotionEvent.ACTION_POINTER_DOWN ||
                (action == MotionEvent.ACTION_MOVE &&
                 (e.getX() < 0 || e.getX() >= v.getWidth() || e.getY() < 0 || e.getY() >= v.getHeight()))) {
                if (manual == motion) manual = desired = 'S';
            }
            return true;
        });
        return b;
    }
    boolean motionProfiles() {
        return reverseMotion() || "Y ".equals(wirePrefix);
    }
    boolean reverseMotion() {
        return "K ".equals(wirePrefix) || "I ".equals(wirePrefix) || "H ".equals(wirePrefix) || "U ".equals(wirePrefix);
    }
    boolean stopOnly() {
        return last != null && last.sonarStopOnly;
    }
    boolean manualDrive() {
        return manual != 'S' || (task != null && smart.mode == SmartPilot.Mode.OFF);
    }
    boolean manualNearStop() {
        return "K ".equals(wirePrefix) && manualDrive() && diagnosticAngle == null;
    }
    boolean boardRouteRunning() {
        return recovery.waiting || (last != null && last.routeStatus == Frame.ROUTE_ACTIVE);
    }
    boolean angleSupported() {
        return !stopOnly() && ("K ".equals(wirePrefix) || "I ".equals(wirePrefix));
    }
    int activePwm() {
        int pwm = voicePwm > 0 ? Math.min(motionPwm, voicePwm) : motionPwm;
        return stopOnly() ? Math.min(pwm, 60) : pwm;
    }

    void peripheralDialog() {
        if (mappingBusy()) { halt("已取消局部建图 · 停稳后重新操作"); return; }
        if (!online || last == null || !last.peripherals) return;
        halt("停车设置外设");
        LinearLayout form = new LinearLayout(this);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(dp(20), 0, dp(20), 0);
        Spinner servoMode = new Spinner(this);
        servoMode.setContentDescription("舵机模式");
        ArrayAdapter<String> modes = new ArrayAdapter<>(this, android.R.layout.simple_spinner_item, Frame.SERVO_MODES);
        modes.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        servoMode.setAdapter(modes);
        servoMode.setSelection(last.servoMode);
        form.addView(servoMode);
        CheckBox sonar = new CheckBox(this);
        sonar.setText("开启超声测距");
        sonar.setChecked(last.sonarEnabled);
        form.addView(sonar);
        CheckBox stopOnly = new CheckBox(this);
        stopOnly.setText(manualWarningSupported ? "近障扫描（手动 3 cm 仅警告，自动 5 cm 停车）" : "仅保留 5 cm 停车保护");
        stopOnly.setChecked(stopOnly());
        if ("K ".equals(wirePrefix)) form.addView(stopOnly);
        Button custom = new Button(this);
        custom.setText("自定义角度");
        form.addView(custom);
        Runnable updateControls = () -> {
            servoMode.setEnabled(!stopOnly.isChecked());
            sonar.setEnabled(!stopOnly.isChecked() && servoMode.getSelectedItemPosition() != Frame.SERVO_MODES.length - 1);
            custom.setEnabled(!stopOnly.isChecked() && angleSupported());
        };
        stopOnly.setOnCheckedChangeListener((view, checked) -> updateControls.run());
        servoMode.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                if (position == Frame.SERVO_MODES.length - 1) sonar.setChecked(false);
                updateControls.run();
            }
            public void onNothingSelected(AdapterView<?> parent) {}
        });
        updateControls.run();
        AlertDialog dialog = new AlertDialog.Builder(this).setTitle("舵机和超声测距")
            .setMessage(manualWarningSupported ? "扫描车前和两侧。按键遥控在 3 cm 内提示，自动任务保留近障停车。" : "5 cm 停车保护会扫描车前和两侧。普通超声模式可用来测距、建图和绕行。")
            .setView(form).setNegativeButton("取消", null)
            .setNeutralButton("坐标归零", (d,w) -> new AlertDialog.Builder(this)
                .setTitle("从当前位置开始新测区？")
                .setMessage("小车相对坐标和航向会归零，当前地图和途经点将清空。累计轮程和日志会保留。")
                .setNegativeButton("取消", null)
                .setPositiveButton("开始新测区", (a,b) -> queuePeripheral("Z")).show())
            .setPositiveButton("应用", (d,w) -> {
                int mode = servoMode.getSelectedItemPosition();
                queuePeripheral(stopOnly.isChecked() ? "C 0 2"
                    : "C " + mode + " " + (mode != Frame.SERVO_MODES.length - 1 && sonar.isChecked() ? 1 : 0));
            }).create();
        custom.setOnClickListener(v -> {
            dialog.dismiss();
            servoAngleDialog();
        });
        dialog.show();
    }

    static String servoAngleLabel(int angle) {
        if (angle == 0) return "中位 0°";
        return (angle > 0 ? "左偏 " : "右偏 ") + Math.abs(angle) + "°";
    }

    void servoAngleDialog() {
        if (!online || last == null || !angleSupported()) return;
        LinearLayout form = new LinearLayout(this);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(dp(20), dp(8), dp(20), 0);
        TextView selected = new TextView(this);
        selected.setGravity(Gravity.CENTER);
        selected.setTextSize(20);
        form.addView(selected);
        SeekBar slider = new SeekBar(this);
        slider.setContentDescription("探头目标角度");
        slider.setMax(2 * Frame.MAX_SERVO_ANGLE);
        int angle = diagnosticAngle != null ? diagnosticAngle : last.servoMode == 0 ? 0 : last.servo;
        slider.setProgress(Frame.MAX_SERVO_ANGLE - angle);
        selected.setText(servoAngleLabel(Frame.MAX_SERVO_ANGLE - slider.getProgress()));
        form.addView(slider);
        slider.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            public void onProgressChanged(SeekBar bar, int progress, boolean fromUser) {
                selected.setText(servoAngleLabel(Frame.MAX_SERVO_ANGLE - progress));
            }
            public void onStartTrackingTouch(SeekBar bar) {}
            public void onStopTrackingTouch(SeekBar bar) {}
        });
        LinearLayout adjust = row(form);
        button(adjust, "左移 1°", () -> slider.setProgress(slider.getProgress() - 1));
        button(adjust, "回中", () -> slider.setProgress(Frame.MAX_SERVO_ANGLE));
        button(adjust, "右移 1°", () -> slider.setProgress(slider.getProgress() + 1));
        new AlertDialog.Builder(this).setTitle("舵机角度")
            .setMessage("停稳后固定探头并显示原始回波。角度为舵机标称值。")
            .setView(form)
            .setNegativeButton("取消", null)
            .setNeutralButton("关闭舵机", (d,w) -> queuePeripheral("C 4 0"))
            .setPositiveButton("应用", (d,w) -> queuePeripheral("M " + (Frame.MAX_SERVO_ANGLE - slider.getProgress())))
            .show();
    }

    void compactDialog() {
        if (!online || last == null || !"K ".equals(wirePrefix) || !last.parked() ||
            boardRouteStop || boardRouteRunning() || !boardRoute.isEmpty() || mappingBusy() ||
            pilot.mode != Pilot.Mode.IDLE || smart.mode != SmartPilot.Mode.OFF || voiceInput != null) {
            Toast.makeText(this, "请先连接 compress 固件并停稳", Toast.LENGTH_SHORT).show();
            return;
        }
        String[] labels = {"确认当前位置并建图", "规划到目标格", "执行已规划路线", "继续建图",
                           "保存地图到 Flash", "查询状态", "查看坐标所在的 8×8 格块"};
        String[] ops = {"A","P","G","M","F","Q","R"};
        new AlertDialog.Builder(this).setTitle("板端地图 · compress 固件").setItems(labels,(d,i) -> {
            if (i >= 2 && i != 6) { queuePeripheral("V " + ops[i]); return; }
            LinearLayout form = new LinearLayout(this);
            form.setOrientation(LinearLayout.VERTICAL);
            EditText row = field(form,"行（0–200）","");
            EditText col = field(form,"列（0–200）","");
            new AlertDialog.Builder(this).setTitle(labels[i]).setMessage(i == 0
                ? "将车停在该格中心，车头朝地图行号增大方向，再确认。"
                : i==6 ? "输入要查看的地图行列。" : "目标必须是已知空闲格。请先启用自动扫描和 5 cm 保护。")
                .setView(form).setNegativeButton("取消",null).setPositiveButton("确认",(a,b) -> {
                    try {
                        int r=Integer.parseInt(row.getText().toString().trim());
                        int c=Integer.parseInt(col.getText().toString().trim());
                        if (r<0 || r>200 || c<0 || c>200) throw new NumberFormatException();
                        queuePeripheral("V "+ops[i]+" "+r+" "+c);
                    } catch (NumberFormatException e) {
                        Toast.makeText(this,"行列须为 0–200 的整数",Toast.LENGTH_SHORT).show();
                    }
                }).show();
        }).show();
    }

    void queuePeripheral(String command) {
        if (!online || last == null || !last.peripherals) return;
        halt("等待车端确认停车");
        pendingPeripheral = command;
    }

    void resetMap(boolean reuse) {
        taskId = taskId % 65535 + 1; // A new survey starts a fresh straight-line reference.
        if (hybrid != null && hybrid.open) hybrid.end();
        if (!reuse) {
            pilot.goals.clear();
            getPreferences(0).edit().remove(ACTIVE_LOCKED_MAP).remove("manual_map_active").apply();
        }
        grid = reuse ? grid.restarted() : Grid.patrol(mapRules);
        needsMapOrigin = false;
        anchorBoardMs = -1;
        observedRouteId = 0;
        reportRouteAfterReconnect = false;
        map.grid = grid;
        map.panX = map.panY = 0;
    }

    void confirmPeripheral(String action, Frame before, Frame after) {
        pendingPeripheral = null;
        if (action.startsWith("V ")) {
            String[] statuses={"请先确认位置","正在采集停车回波","正在搜索","路线已就绪","已知区域无可行路线",
                "搜索或航点容量不足","地图写入失败","正在保存","地图已保存","未满足停车、朝向或保护条件","正在执行路线"};
            pilot.status = statuses[after.mapStatus]+" · 活动块 "+after.mapTiles+"/16，待保存 "+
                after.dirtyTiles+"，航点 "+after.mapLegs;
            if (after.mapStatus==2 || after.mapStatus==7) pendingPeripheral="V Q";
            if (after.mapRows!=null) {
                String[] coords=action.split(" ");
                int row=Integer.parseInt(coords[2])/8*8, col=Integer.parseInt(coords[3])/8*8;
                StringBuilder cells=new StringBuilder("从行 "+row+"、列 "+col+" 开始，行向下递增，列向右递增。\n");
                String[] legend={"？","□","■","？"};
                for (int i=0;i<8 && row+i<201;++i) {
                    cells.append('\n');
                    for (int j=0;j<8 && col+j<201;++j) cells.append(legend[(after.mapRows[i]>>(2*j))&3]);
                }
                cells.append("\n\n□ 空闲　■ 障碍　？未知");
                new AlertDialog.Builder(this).setTitle("板端地图格块").setMessage(cells).setPositiveButton("关闭",null).show();
            }
            note("COMPRESS",pilot.status);
            return;
        }
        if ("Z".equals(action)) {
            if (before.scanEpoch == after.scanEpoch) {
                halt("车端未确认归零");
                return;
            }
            resetMap(false);
            save();
            halt("相对坐标已归零 · 新测区");
        } else if (action.startsWith("M ")) {
            int angle = Integer.parseInt(action.substring(2));
            if (after.fixedSonarAt(angle)) {
                diagnosticAngle = angle;
                halt("探头已固定 · " + servoAngleLabel(angle));
            } else {
                halt("车端未确认角度");
            }
        } else {
            String[] requested = action.split(" ");
            int sonarMode = Integer.parseInt(requested[2]);
            boolean accepted = after.servoMode == Integer.parseInt(requested[1]) &&
                after.sonarEnabled == (sonarMode != 0) && after.sonarStopOnly == (sonarMode == 2);
            if (accepted) diagnosticAngle = null;
            halt(accepted ? "外设设置已生效" : "车端未确认外设设置");
        }
    }
    void pwmDialog() {
        if (mappingBusy()) { halt("已取消局部建图 · 停稳后重新操作"); return; }
        if (!motionProfiles()) return;
        halt("停车设置 PWM");
        EditText input = new EditText(this);
        input.setSingleLine();
        input.setInputType(InputType.TYPE_CLASS_NUMBER);
        int limit = stopOnly() ? 60 : 100;
        input.setText(Integer.toString(activePwm()));
        input.selectAll();
        new AlertDialog.Builder(this).setTitle("运动 PWM 上限（%）")
            .setMessage("输入 1 至 " + limit + "。手动、定量和图上导航使用此设置。")
            .setView(input).setNegativeButton("取消", null).setPositiveButton("保存", (d, w) -> {
                try {
                    int value = Integer.parseInt(input.getText().toString().trim());
                    if (value < 1 || value > limit) throw new NumberFormatException();
                    motionPwm = value;
                    getPreferences(0).edit().putInt("motion_pwm", value).apply();
                    halt("PWM 已设为 " + motionPwm + "%");
                } catch (NumberFormatException e) { halt("PWM 应为 1 至 " + limit); }
                render();
            }).show();
    }
    void targetDialog(char motion) {
        if (mappingBusy()) { halt("已取消局部建图 · 停稳后重新操作"); return; }
        final boolean turn = motion == 'A';
        final boolean reverse = motion == 'B';
        halt("停车设置目标");
        if (last == null || !last.extended || !last.imuReady || (reverse && !reverseMotion())) {
            halt("定量运动需要新版固件和就绪的 IMU");
            return;
        }
        LinearLayout form = new LinearLayout(this);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(dp(20), 0, dp(20), 0);
        EditText input = new EditText(this);
        input.setSingleLine();
        input.setInputType(InputType.TYPE_CLASS_NUMBER | (turn ? InputType.TYPE_NUMBER_FLAG_SIGNED : 0));
        input.setText(turn ? "90" : reverse ? "30" : "50");
        input.selectAll();
        form.addView(input);
        new AlertDialog.Builder(this).setTitle(turn ? "相对转角（度）" : reverse ? "倒车距离（厘米）" : "前进距离（厘米）")
            .setMessage(turn ? "左转为正，右转为负，最多一圈。" : reverse ?
                "车尾没有测距。确认后方空旷，输入 1 至 30 厘米，PWM 最高 60%。" : "输入 1 至 1000 厘米。")
            .setView(form).setNegativeButton("取消", null).setPositiveButton("开始", (d, w) -> {
                try {
                    int value = Integer.parseInt(input.getText().toString().trim());
                    if (value == 0 || value < (turn ? -360 : 1) || value > (turn ? 360 : reverse ? 30 : 1000))
                        throw new NumberFormatException();
                    if (!online || last == null || !last.imuReady || (reverse && !reverseMotion())) {
                        halt("需要连接小车并等待 IMU 就绪");
                        return;
                    }
                    taskId = taskId % 65535 + 1;
                    task = (turn ? "A " : "D ") + taskId + " " + (turn ? value : value * (reverse ? -10 : 10));
                    // Only user-entered distance/angle tasks opt into warning-only sonar.
                    task += " " + Math.min(motionPwm, 60) + (manualWarningSupported ? " 2" : reverse ? " 1" : " 0");
                    pilot.status = (turn ? "转动 " + value + "°" : (reverse ? "倒车 " : "前进 ") + value + " cm")
                        + (manualWarningSupported ? " · 3 cm 仅警告" : " · 5 cm 近障保护");
                    render();
                } catch (NumberFormatException e) { halt("数值超出范围"); }
            }).show();
    }
    void note(String kind, String text) { log.append(seq, "#"+kind, text); }
    void detailsDialog() {
        details = new TextView(this); details.setPadding(dp(14),dp(8),dp(14),dp(8));
        ScrollView scroll = new ScrollView(this); scroll.addView(details);
        AlertDialog d = new AlertDialog.Builder(this).setTitle("实时遥测").setView(scroll)
            .setPositiveButton("关闭",null).create();
        d.setOnDismissListener(v -> details = null); d.show(); render();
    }
    EditText field(LinearLayout form, String label, String value) {
        TextView name = new TextView(this); name.setText(label); form.addView(name);
        EditText input = new EditText(this); input.setSingleLine(); input.setText(value); form.addView(input);
        return input;
    }
    void smartDialog() {
        if (mappingBusy()) { halt("已取消局部建图 · 停稳后重新操作"); return; }
        if (stopOnly()) {
            halt("超声仅用于停车，请使用图上导航或手动控制");
            return;
        }
        halt("设置智能任务");
        LinearLayout form = new LinearLayout(this); form.setOrientation(1);
        form.setPadding(dp(16),0,dp(16),0);
        EditText mission = field(form,"任务",getPreferences(0).getString("mission","勘察前方可通行区域并建图"));
        EditText endpoint = field(form,"完整 Chat Completions URL",getPreferences(0).getString("endpoint",""));
        EditText model = field(form,"模型名称",getPreferences(0).getString("model",""));
        EditText key = field(form,"API Key（仅本次会话）","");
        key.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
        ScrollView scroll = new ScrollView(this); scroll.addView(form);
        java.util.function.Consumer<SmartPilot.Mode> begin = mode -> {
            String url = endpoint.getText().toString().trim(), engine = model.getText().toString().trim();
            String goal = mission.getText().toString().trim();
            smart.start(mode,goal,url,engine,key.getText().toString().trim());
            if (smart.mode != SmartPilot.Mode.OFF) {
                android.content.SharedPreferences.Editor prefs = getPreferences(0).edit().putString("mission",goal);
                if (mode == SmartPilot.Mode.API || (url.isEmpty() && engine.isEmpty()))
                    prefs.putString("endpoint",url).putString("model",engine);
                prefs.apply();
            }
        };
        new AlertDialog.Builder(this).setTitle("智能控制").setView(scroll)
            .setMessage("手机 API 将任务、实时遥测和局部地图发至所填服务。电脑 ADB 在本机读取。每步结束重新观测。")
            .setPositiveButton("手机 API",(d,w)->begin.accept(SmartPilot.Mode.API))
            .setNeutralButton("电脑 ADB",(d,w)->begin.accept(SmartPilot.Mode.ADB))
            .setNegativeButton("取消",null).show();
    }
    void exportLog() {
        halt("正在导出日志");
        Intent intent = new Intent(Intent.ACTION_CREATE_DOCUMENT).setType("text/tab-separated-values")
            .addCategory(Intent.CATEGORY_OPENABLE).putExtra(Intent.EXTRA_TITLE, "patrol-drive.tsv");
        startActivityForResult(intent, EXPORT_LOG);
    }
    void localSonarDialog() {
        if (hybridActive()) { HybridPanel.dialog(this); return; }
        if (localActive()) {
            new AlertDialog.Builder(this).setTitle("局部建图正在运行")
                .setMessage(localSonar.summary()).setNegativeButton("继续", null)
                .setPositiveButton("取消并停车", (d,w)->halt("用户取消局部建图")).show();
            return;
        }
        new AlertDialog.Builder(this).setTitle("主动超声局部建图（试验版）")
            .setMessage("仅在平整地面、无人和宠物进入的区域测试。请用尺确认初始车身中心周围半径 40 cm 内全高及地面无遮挡，包括后方；保持目视监护，手边可按 SW1 或停车。\n"
                +"活动中心半径上限 50 cm，90 秒含返程，直行 55% / 转向 70% PWM 上限，使用完整超声保护。回波或定位异常时停车，可能需要人工取回。")
            .setNegativeButton("取消", null).setNeutralButton("查看上次局部图",(d,w)->showLocalSonar())
            .setPositiveButton("确认净空并开始",(d,w)->startLocalSonar()).show();
    }
    void startLocalSonar() {
        long now=SystemClock.elapsedRealtime();
        if (!online || last==null || now-received>500 || !ActiveSonar.ready(last) ||
            !("K ".equals(wirePrefix)||"I ".equals(wirePrefix)) || needsMapOrigin ||
            diagnosticAngle!=null || task!=null || pendingPeripheral!=null || manual!='S' ||
            pilot.mode!=Pilot.Mode.IDLE || smart.mode!=SmartPilot.Mode.OFF ||
            boardRouteRunning() || !boardRoute.isEmpty() || boardRouteStop) {
            halt("请停稳、确认起点与 IMU，并在外设中恢复完整自动扫描后重试");
            return;
        }
        halt("准备局部建图");
        localSonar=new ActiveSonar(last, now, taskId);
        pilot.status=localSonar.status;
        note("LOCAL_SONAR", "start bounded mapping radius 500 mm");
        render();
    }
    void saveLocalSonar() {
        if (localSonar==null) return;
        final ActiveSonar m=localSonar;
        final float[] ev=m.map.evidence.clone();
        final java.util.ArrayList<double[]> trace=new java.util.ArrayList<>(m.trace);
        final String summary=m.summary();
        new Thread(()->{
            synchronized(localSonarFile) {
                FileOutputStream out=null;
                try {
                    out=localSonarFile.startWrite();
                    DataOutputStream data=new DataOutputStream(out);
                    data.writeInt(ActiveSonar.N);data.writeUTF(summary);
                    for(float e:ev)data.writeFloat(e);
                    data.writeInt(trace.size());
                    for(double[] p:trace){data.writeDouble(p[0]);data.writeDouble(p[1]);}
                    data.flush();localSonarFile.finishWrite(out);
                } catch(IOException ex) { if(out!=null)localSonarFile.failWrite(out); }
            }
        },"local-sonar-save").start();
    }
    void showLocalSonar() {
        if (localActive()) return;
        float[] ev; java.util.ArrayList<double[]> trace=new java.util.ArrayList<>();
        String summary;
        if(localSonar!=null){
            ev=localSonar.map.evidence;trace.addAll(localSonar.trace);summary=localSonar.summary();
        } else {
            synchronized(localSonarFile) {
                try(DataInputStream in=new DataInputStream(localSonarFile.openRead())){
                    if(in.readInt()!=ActiveSonar.N)throw new IOException("size");
                    summary=in.readUTF();ev=new float[ActiveSonar.N*ActiveSonar.N];
                    for(int i=0;i<ev.length;i++)ev[i]=in.readFloat();
                    int n=in.readInt();if(n<0||n>100)throw new IOException("trace");
                    for(int i=0;i<n;i++)trace.add(new double[]{in.readDouble(),in.readDouble()});
                }catch(IOException e){
                    new AlertDialog.Builder(this).setTitle("局部超声地图")
                        .setMessage("暂无局部建图记录").setPositiveButton("关闭",null).show();return;
                }
            }
        }
        int n=ActiveSonar.N;
        android.graphics.Bitmap bmp=android.graphics.Bitmap.createBitmap(n,n,android.graphics.Bitmap.Config.ARGB_8888);
        for(int i=0;i<ev.length;i++) {
            float e=ev[i];
            int color=e>=ActiveSonar.OCC?0xffb64235:e<=ActiveSonar.FREE?0xfff6f8f5:
                e>0?0xffe4bb77:0xffa7adb2;
            bmp.setPixel(n-1-i%n,n-1-i/n,color);
        }
        android.graphics.Canvas canvas=new android.graphics.Canvas(bmp);
        android.graphics.Paint pen=new android.graphics.Paint();
        pen.setColor(0xff167c4a);pen.setStrokeWidth(1.5f);
        for(int i=1;i<trace.size();i++){
            double[] a=trace.get(i-1),b=trace.get(i);
            canvas.drawLine((float)(ActiveSonar.MID-a[1]/ActiveSonar.CELL),(float)(ActiveSonar.MID-a[0]/ActiveSonar.CELL),
                (float)(ActiveSonar.MID-b[1]/ActiveSonar.CELL),(float)(ActiveSonar.MID-b[0]/ActiveSonar.CELL),pen);
        }
        pen.setColor(0xff1e4a96);canvas.drawCircle(ActiveSonar.MID,ActiveSonar.MID,2.5f,pen);
        ImageView image=new ImageView(this);image.setImageBitmap(bmp);image.setAdjustViewBounds(true);
        image.setScaleType(ImageView.ScaleType.FIT_CENTER);
        LinearLayout body=new LinearLayout(this);body.setOrientation(1);body.setPadding(dp(12),dp(8),dp(12),dp(8));
        TextView text=new TextView(this);text.setText(summary+"\n5 cm/格 · 红 障碍 · 黄 候选 · 白 空闲 · 灰 未知 · 绿 轨迹 · 蓝 起点");
        body.addView(text);body.addView(image,new LinearLayout.LayoutParams(-1,dp(310)));
        new AlertDialog.Builder(this).setTitle("局部超声地图（独立图层）").setView(body)
            .setPositiveButton("关闭",null).show();
    }

    boolean applyMapRules(MapRules next) {
        boolean resizing=!grid.fixed() && grid.cellMm!=next.cellMm();
        if (resizing && (pilot.mode!=Pilot.Mode.IDLE || boardRouteRunning() || !boardRoute.isEmpty() || mappingBusy())) {
            Toast.makeText(this,"请结束当前导航或自主任务后再切换格距",Toast.LENGTH_LONG).show();
            return false;
        }
        Grid previous=grid;
        grid=grid.configured(next);
        if (resizing) {
            for (int i=0;i<pilot.goals.size();i++) {
                int id=pilot.goals.get(i);
                pilot.goals.set(i,grid.cellAt(previous.worldX(id),previous.worldY(id)));
            }
            pilot.path.clear();
            map.grid=grid;
        }
        mapRules=next;
        MapSettingsDialog.store(getPreferences(0),next);
        save();
        note("MAP_SETTINGS","cell_mm="+next.cellMm()+" "+next.valuesForLog());
        render();
        return true;
    }

    void cellSizeDialog() {
        int[] sizes={5,10,20};
        int current=mapRules.get(MapRules.Option.CELL);
        new AlertDialog.Builder(this).setTitle("巡逻图格子大小")
            .setSingleChoiceItems(new String[]{"5 厘米","10 厘米","20 厘米"},
                current==5 ? 0 : current==10 ? 1 : 2,null)
            .setNegativeButton("取消",null).setPositiveButton("应用",(d,w)->{
                int selected=sizes[((AlertDialog)d).getListView().getCheckedItemPosition()];
                if (selected==current) return;
                MapRules next=mapRules.withCellCm(selected);
                MapSettingsDialog.confirmResize(this,next,()->applyMapRules(next));
            }).show();
    }

    void saveLockedMap() {
        if (grid.fixed() || boardRouteRunning() || !boardRoute.isEmpty()) return;
        long stamp = System.currentTimeMillis();
        while (new File(lockedMapsDir, Long.toString(stamp)).exists()) stamp++;
        String name = Long.toString(stamp);
        byte[] cells = grid.snapshotCells();
        if (!saveMap(new AtomicFile(new File(lockedMapsDir, name)), grid.x, grid.y, grid.heading,
                cells, java.util.Collections.emptyMap(), grid.centerX, grid.centerY, grid.cellMm)) {
            Toast.makeText(this, "保存失败，请重试", Toast.LENGTH_LONG).show();
            return;
        }
        save(); // Keep the last editable survey separate from the navigation snapshot.
        halt("已保存并锁定地图");
        if (hybrid != null && hybrid.open) hybrid.end();
        System.arraycopy(cells, 0, grid.evidence, 0, cells.length);
        grid.lockSurvey();
        getPreferences(0).edit().putString(ACTIVE_LOCKED_MAP, name).apply();
        render();
    }

    void chooseLockedMap(String[] names) {
        java.util.Arrays.sort(names, java.util.Collections.reverseOrder());
        String[] labels = new String[names.length];
        java.text.DateFormat format = java.text.DateFormat.getDateTimeInstance();
        for (int i = 0; i < names.length; i++)
            labels[i] = format.format(new java.util.Date(Long.parseLong(names[i])));
        new AlertDialog.Builder(this).setTitle("已锁定地图").setItems(labels, (dialog, i) -> {
            disconnect("切换已锁定地图");
            boolean ok = loadMap(new AtomicFile(new File(lockedMapsDir, names[i])), false);
            halt(ok ? "已打开锁定地图" : "读取锁定地图失败");
            scheduleReconnect(0);
        }).setNegativeButton("取消", null).show();
    }

    void mapDialog() {
        if (mappingBusy() || boardRouteRunning()) return;
        java.util.ArrayList<String> names = new java.util.ArrayList<>();
        java.util.ArrayList<Runnable> actions = new java.util.ArrayList<>();
        names.add("校正车头方向 / 车位");
        actions.add(this::alignMapDialog);
        String[] locked = lockedMapsDir.list((dir, name) -> name.matches("[0-9]{13}"));
        if (locked != null && locked.length > 0) {
            names.add("打开已锁定地图");
            actions.add(() -> chooseLockedMap(locked));
        }
        names.add("巡逻图格子大小 · "+mapRules.get(MapRules.Option.CELL)+" 厘米");
        actions.add(this::cellSizeDialog);
        names.add("建图设置");
        actions.add(() -> MapSettingsDialog.show(this));
        names.add("局部超声地图");
        actions.add(this::showLocalSonar);
        if (online) {
            names.add("确认地图起点");
            actions.add(this::confirmOriginDialog);
            names.add("开始新测区");
            actions.add(() -> new AlertDialog.Builder(this).setTitle("开始新测区")
                .setMessage("停稳后以当前位置建立空白地图。")
                .setPositiveButton("开始", (d, w) -> setOrigin(false)).setNegativeButton("取消", null).show());
        }
        if (manualFile.getBaseFile().isFile()) {
            names.add("打开手动地图");
            actions.add(this::openManualMap);
        }
        names.add("导入手动地图");
        actions.add(this::importManualMap);
        names.add("开始新视觉扫描");
        actions.add(() -> startVisionScan(null));
        for (VisionActivity.SavedMap source : VisionActivity.SavedMap.values()) {
            if (!source.file(this).getBaseFile().exists()) continue;
            names.add(source == VisionActivity.SavedMap.UPDATED ? "继续补扫" : "补扫" + source.title);
            actions.add(() -> startVisionScan(source));
            names.add("打开" + source.title);
            actions.add(() -> openVisionMap(source));
        }
        if (grid.fixed()) {
            names.add("打开超声地图");
            actions.add(() -> {
                disconnect("已切换地图");
                if (loadMap(file, false)) halt("已打开超声地图");
                else {
                    resetMap(false);
                    halt("已打开空白超声地图");
                }
                scheduleReconnect(0);
            });
        }
        String diagnostics = VisionActivity.lastScan(this);
        if (diagnostics != null) {
            names.add("上次扫描诊断");
            actions.add(() -> new AlertDialog.Builder(this).setTitle("上次扫描诊断")
                .setMessage(diagnostics).setPositiveButton("确定", null).show());
        }
        new AlertDialog.Builder(this).setTitle("地图")
            .setItems(names.toArray(new String[0]), (dialog, selected) -> actions.get(selected).run())
            .setNegativeButton("取消", null).show();
    }

    void importManualMap() {
        disconnect("选择手动地图");
        Intent intent = new Intent(Intent.ACTION_OPEN_DOCUMENT).setType("*/*")
            .addCategory(Intent.CATEGORY_OPENABLE);
        startActivityForResult(intent, MANUAL_MAP);
    }

    void openManualMap() {
        disconnect("已切换地图");
        try (InputStream in = manualFile.openRead()) {
            setManualMap(ManualMap.parse(ManualMap.read(in)));
        } catch (IOException | org.json.JSONException e) {
            halt("无法读取手动地图");
        }
        scheduleReconnect(0);
    }

    void setManualMap(Grid loaded) {
        grid = loaded;
        observedRouteId = 0;
        needsMapOrigin = true;
        anchorBoardMs = -1;
        reportRouteAfterReconnect = false;
        getPreferences(0).edit().remove(ACTIVE_LOCKED_MAP).putBoolean("manual_map_active", true).apply();
        if (map != null) {
            map.grid = grid;
            map.panX = map.panY = 0;
            map.zoom = 1;
            pilot.goals.clear();
        }
        halt("已载入 " + grid.manualColumns + " × " + grid.manualRows + " 手动地图");
    }

    void startVisionScan(VisionActivity.SavedMap source) {
        Intent intent = new Intent(this, VisionActivity.class);
        if (source != null) {
            try {
                intent.putExtra(VisionActivity.BASE_MAP, readMap(source.file(this)).evidence);
            } catch (IOException e) {
                halt("无法读取待补扫的地图");
                return;
            }
        }
        disconnect("视觉建图 · 已停止控制");
        startActivityForResult(intent, VISION_MAP);
    }

    void openVisionMap(VisionActivity.SavedMap source) {
        disconnect("已停止控制");
        if (loadMap(source.file(this), true))
            halt(grid.visualStartReady() ? source.title + "已载入 · 将车放回标记起点"
                : source.title + "已载入 · 起点周围还不能导航");
        else
            halt("无法读取视觉地图");
        scheduleReconnect(0);
    }

    @Override protected void onActivityResult(int request, int result, Intent data) {
        super.onActivityResult(request, result, data);
        if (request == HybridPanel.EXPORT && result == RESULT_OK && data != null && data.getData() != null) {
            HybridPanel.write(this, data.getData()); return;
        }
        if (request == MANUAL_MAP && result == RESULT_OK && data != null && data.getData() != null) {
            try (InputStream in = getContentResolver().openInputStream(data.getData())) {
                byte[] mapData = ManualMap.read(in);
                Grid loaded = ManualMap.parse(mapData);
                ManualMap.write(manualFile, mapData);
                setManualMap(loaded);
            } catch (IOException | org.json.JSONException e) {
                halt("导入失败，请选择有效的手动地图 JSON");
            }
        }
        if (request == VISION_MAP && result == RESULT_OK && data != null)
            openVisionMap(VisionActivity.SavedMap.valueOf(data.getStringExtra(VisionActivity.MAP_RESULT)));
        if (request == EXPORT_LOG && result == RESULT_OK && data != null && data.getData() != null) {
            new Thread(() -> {
                try (OutputStream out = getContentResolver().openOutputStream(data.getData(), "wt")) {
                    if (out == null) throw new IOException();
                    log.export(out);
                    ui.post(() -> halt("日志已导出"));
                } catch (IOException e) { ui.post(() -> halt("日志导出失败")); }
            },"patrol-export").start();
        }
    }
    void beginVoice(boolean easter) {
        if (!online || last == null) { Toast.makeText(this, "请先连接小车", Toast.LENGTH_SHORT).show(); return; }
        if (boardRouteRunning() || !boardRoute.isEmpty() || diagnosticAngle != null) {
            Toast.makeText(this, "请先停止路线或退出固定测距", Toast.LENGTH_SHORT).show(); return;
        }
        if (checkSelfPermission(android.Manifest.permission.RECORD_AUDIO) !=
                android.content.pm.PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{android.Manifest.permission.RECORD_AUDIO}, 17);
            return;
        }
        halt("等待停车后录音");
        voiceInput = new VoiceInput(easter);
        voiceDialog = new AlertDialog.Builder(this).setTitle(easter ? "彩蛋" : "语音遥控")
            .setMessage("等待车端确认停车…")
            .setPositiveButton("结束并发送", null)
            .setNegativeButton("取消并停车", (d,w) -> halt("语音已取消"))
            .setOnCancelListener(d -> halt("语音已取消")).show();
        Button finish = voiceDialog.getButton(AlertDialog.BUTTON_POSITIVE);
        finish.setEnabled(false);
        finish.setOnClickListener(v -> {
            if (voiceInput != null) voiceInput.finished = true;
            finish.setEnabled(false);
            voiceDialog.setMessage("正在识别…");
        });
    }

    void clearVoice() {
        if (voiceInput != null) voiceInput.cancelled = true;
        voiceInput = null;
        if (voiceDialog != null) voiceDialog.dismiss();
        voiceDialog = null;
        voicePwm = 0;
    }

    void applyVoice(String label) {
        clearVoice();
        if (label.equals("STOP") || label.equals("UNKNOWN")) {
            halt(label.equals("STOP") ? "语音停车" : "未识别口令，已停车");
            return;
        }
        if (!last.imuReady || !last.parked()) { halt("车辆未就绪，语音动作已取消"); return; }
        if (label.equals("STRAIGHT") || label.equals("REVERSE")) {
            boolean reverse = label.equals("REVERSE");
            voicePwm = reverse ? MAX_REVERSE_PWM : 55;
            desired = manual = reverse ? 'B' : 'F';
            pilot.status = reverse ? "语音倒车" : "语音直行";
        } else {
            boolean left = label.equals("LEFT90");
            taskId = taskId % 65535 + 1;
            task = "A " + taskId + (left ? " 90 " : " -90 ") + Math.min(motionPwm, 60) + " 0";
            pilot.status = left ? "语音左转 90°" : "语音右转 90°";
        }
        note("VOICE", label);
        render();
    }

    void halt(String why) {
        halt(why, false);
    }
    private void halt(String why, boolean keepRunningRoute) {
        if (!keepRunningRoute) recovery.clear();
        nextRecoveryPlan = 0;
        clearVoice();
        if (hybridActive()) { hybrid.cancel(why); note("HYBRID", hybrid.summary().replace('\n', ' ')); }
        if (localActive()) {
            localSonar.abort(why); saveLocalSonar();
            note("LOCAL_SONAR", localSonar.summary().replace('\n', ' '));
        }
        smart.cancel();
        boardRoute.clear();
        if (!why.equals(pilot.status)) note("STATUS",why);
        noRangeSince = 0;
        preparingExploreScan = false;
        task = null;
        pendingPeripheral = null;
        manual = desired = 'S';
        pilot.stop(why);
        render();
    }
    void start(Pilot.Mode m) {
        if (mappingBusy()) { halt("已取消局部建图，请停稳后再启动路线"); return; }
        if (stopOnly() && m == Pilot.Mode.SURVEY) {
            halt("超声仅用于停车，请使用图上导航");
            return;
        }
        if (grid.fixed() && m != Pilot.Mode.ROUTE) {
            halt("当前地图请使用「图上导航」");
            return;
        }
        if (!online || last == null) {
            halt("请先连接小车");
            return;
        }
        if (boardRouteRunning() || !boardRoute.isEmpty()) return;
        if (needsMapOrigin) {
            confirmOriginDialog();
            return;
        }
        if (stopOnly() && m == Pilot.Mode.ROUTE) {
            startBoardRoute();
            return;
        }
        noRangeSince = 0;
        task = null;
        pendingPeripheral = null;
        manual = desired = 'S';
        smart.cancel();
        preparingExploreScan = false;
        if (m == Pilot.Mode.EXPLORE && "K ".equals(wirePrefix)) {
            if (!last.imuReady || diagnosticAngle != null || !last.sonarEnabled || last.servoMode != 0) {
                halt("请确认 IMU 就绪、开启超声并选择自动扫描");
                return;
            }
            preparingExploreScan = !last.sonarStopOnly;
        }
        pilot.start(m, grid, SystemClock.elapsedRealtime());
        if (preparingExploreScan) pilot.status = "停车切换探索测距模式";
        if (pilot.mode == Pilot.Mode.EXPLORE) note("EXPLORE", "开始自主探索");
        render();
    }

    void startBoardRoute() {
        if (!last.parked()) {
            halt("请先停稳并确认地图起点");
            return;
        }
        if (pilot.goals.isEmpty()) { halt("先点地图添加途经点"); return; }
        java.util.ArrayList<Integer> path = Pilot.boardPath(grid, pilot.goals);
        if (path.isEmpty() || path.size() > 48) {
            halt(path.isEmpty() ? "未找到有 5 厘米净空的连续白格路线" : "路线太长，请分段选择目标");
            return;
        }
        avoidedCells.clear();
        uploadRoute(path, pilot.goals, activePwm());
    }

    void uploadRoute(java.util.ArrayList<Integer> path, java.util.ArrayList<Integer> goals, int pwm) {
        halt(ROUTE_UPLOAD_STATUS);
        routePwm = pwm;
        boardRoute.addAll(path);
        routeGoals.clear();
        routeGoals.addAll(goals);
        boardRouteId = last.routeId % 65535 + 1;
        uploadedWaypoints = -1;
        boardRouteStop = false;
        render();
    }

    void confirmBoardUpload(String action, Frame frame, long now) {
        if (boardRoute.isEmpty() || "HWT".indexOf(action.charAt(0)) < 0) return;
        char type = action.charAt(0);
        int expected = type == 'H' ? 0 : uploadedWaypoints + 1;
        boolean confirmed = frame.routeId == boardRouteId && frame.routeCount == boardRoute.size() &&
            (type == 'T' ? frame.routeStatus == Frame.ROUTE_ACTIVE || frame.routeStatus == Frame.ROUTE_DONE ||
                    frame.routeStatus == Frame.ROUTE_BLOCKED || (frame.routeStatus == Frame.ROUTE_ABORTED && frame.imuFeedbackFault())
                : frame.routeStatus == Frame.ROUTE_LOADING && frame.routeIndex == expected);
        // The IMU can drop between our last poll and T. The board still owns the fully loaded route.
        if (type == 'T' && frame.parked() && !frame.imuFresh() && frame.routeId == boardRouteId &&
                frame.routeStatus == Frame.ROUTE_LOADING && frame.routeCount == boardRoute.size() &&
                frame.routeIndex == frame.routeCount) return;
        if (!confirmed) {
            boardRouteStop = true;
            halt("车端未确认完整路线，已请求停车");
        } else if (type == 'T') {
            recovery.track(frame, boardRoute, routeGoals, routePwm, now);
            boardRoute.clear();
        } else {
            uploadedWaypoints = expected;
        }
    }
    boolean handleRouteRecovery(Frame f, long now, Frame sonar) {
        boolean wasWaiting = recovery.waiting;
        boolean movingBack = recovery.retreat.command != null;
        boolean released = sonar != null && sonar.parked() && (sonar.sonarFlags & 0x38) == 0;
        BoardRouteRecovery.Action action = recovery.observe(f, now, released);
        if (action == BoardRouteRecovery.Action.NONE) return false;
        if (action == BoardRouteRecovery.Action.CANCEL || needsMapOrigin) {
            if (movingBack && !f.parked()) boardRouteStop = true;
            halt("导航恢复已取消 · 请检查车端状态和定位");
        } else if (movingBack) {
            if (!f.imuFresh() || f.imuFeedbackFault()) {
                recovery.retreat.clear();
                boardRouteStop = true;
                pilot.status = "退让已暂停 · 等待 IMU 和近障恢复";
            } else if (!recovery.retreat.acknowledge(f, now)) {
                boardRouteStop = true;
                halt("原路退让已停止 · 请检查车位");
            }
        } else if (action == BoardRouteRecovery.Action.RESUME) {
            if (now < nextRecoveryPlan) return true;
            java.util.ArrayList<Integer> remaining = recovery.remainingGoals();
            java.util.ArrayList<Integer> path = RouteRetreat.plan(grid, grid.x, grid.y, remaining, avoidedCells);
            if (path.isEmpty() || path.size() > 48) {
                pilot.status = "导航暂停 · 等待剩余路线可通行";
                nextRecoveryPlan = now + 1000;
            } else {
                note("ROUTE_RESUME", "从未完成航点继续 · 剩余 " + remaining.size());
                uploadRoute(path, remaining, recovery.pwm);
            }
        } else if (recovery.canRetreat && now >= nextRecoveryPlan && sonar != null &&
                recovery.retreat.prepare(grid, f, sonar, now, recovery.pwm, recovery.remainingGoals(), avoidedCells)) {
            pilot.status = "近障停车 · 沿刚走过的直线退让";
            note("ROUTE_RETREAT", pilot.status + " · " + recovery.retreat.command);
        } else {
            if (recovery.canRetreat && now >= nextRecoveryPlan) nextRecoveryPlan = now + 400;
            pilot.status = recovery.obstacle ? "导航暂停 · 等待近障解除并自动续走" : "导航暂停 · 等待 IMU 稳定后自动续走";
            if (!wasWaiting) note("ROUTE_PAUSE", pilot.status + " · 航点 " + (f.routeIndex + 1) + "/" + f.routeCount);
        }
        return true;
    }

    void connectDialog() {
        EditText field = new EditText(this);
        field.setSingleLine();
        field.setText(address);
        new AlertDialog.Builder(this)
            .setTitle("连接巡逻车")
            .setMessage("先打开手机的 2.4 GHz 热点。小车上线后会主动连接。")
            .setPositiveButton("等待小车", (d, w) -> chooseConnection(null))
            .setNeutralButton("输入 IP", (d, w) -> new AlertDialog.Builder(this)
                .setTitle("小车或模拟器 IP").setView(field)
                .setPositiveButton("连接", (a, b) -> chooseConnection(field.getText().toString().trim()))
                .setNegativeButton("取消", null).show())
            .setNegativeButton(connecting ? "停止等待" : "取消", connecting ? (d, w) -> {
                autoConnect = false;
                disconnect("已停止等待");
            } : null).show();
    }
    private boolean canAlignMap() {
        return online && !needsMapOrigin && grid.hasAnchor() && last!=null && last.parked() &&
            last.imuFresh() && last.leftRpm10==0 && last.rightRpm10==0 &&
            SystemClock.elapsedRealtime()-received<=750 && manual=='S' && task==null &&
            !mappingBusy() && !boardRouteRunning() && boardRoute.isEmpty() && !boardRouteStop &&
            pilot.mode==Pilot.Mode.IDLE && smart.mode==SmartPilot.Mode.OFF && voiceInput==null &&
            pendingPeripheral==null && diagnosticAngle==null && !(hybrid!=null && hybrid.open && hybrid.calibrating());
    }

    void alignMapDialog() {
        LinearLayout form=new LinearLayout(this);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(dp(20),0,dp(20),0);
        EditText angle=field(form,"实际朝向（度，左正右负）","0");
        EditText forward=field(form,"可选：X 沿起点车头（厘米）","");
        EditText left=field(form,"可选：Y 朝起点左侧（厘米）","");
        for(EditText input:new EditText[]{angle,forward,left})
            input.setInputType(InputType.TYPE_CLASS_NUMBER|InputType.TYPE_NUMBER_FLAG_DECIMAL|InputType.TYPE_NUMBER_FLAG_SIGNED);
        AlertDialog dialog=new AlertDialog.Builder(this).setTitle("校正车头方向 / 车位")
            .setMessage("把车头摆到已知方向后停稳。与起点同向填 0°。原地摆正时留空 X、Y；如果把车搬到了已知位置，请同时填入两项。已有地图保留。")
            .setView(form).setNegativeButton("取消",null).setPositiveButton("应用校正",null).create();
        dialog.show();
        dialog.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener(v->{
            if(!canAlignMap()){
                Toast.makeText(this,"请先连接、确认地图起点，停止任务并等两轮停稳",Toast.LENGTH_LONG).show();return;
            }
            String xs=forward.getText().toString().trim(),ys=left.getText().toString().trim();
            if(xs.isEmpty()!=ys.isEmpty()){forward.setError("X、Y 需一起填写或同时留空");return;}
            try{
                double degrees=Double.parseDouble(angle.getText().toString().trim());
                if(!Double.isFinite(degrees)||Math.abs(degrees)>180){angle.setError("请输入 −180 至 180 度");return;}
                double x=xs.isEmpty()?grid.x:Double.parseDouble(xs)*10;
                double y=ys.isEmpty()?grid.y:Double.parseDouble(ys)*10;
                HybridSonar h=hybrid!=null && hybrid.open?hybrid:null;
                double[] old=h==null?null:h.aligned(grid.mapPose(last));
                if(!grid.containsWorld(x,y) || (h!=null && !xs.isEmpty() && !h.containsPosition(x/1000,y/1000))){
                    forward.setError("坐标超出地图范围");return;
                }
                double before=grid.heading;
                grid.align(last,degrees,x,y);
                if(h!=null) {
                    double[] target=h.sessionPose(grid.mapPose(last));
                    if(xs.isEmpty()){target[0]=old[0]; target[1]=old[1];}
                    h.refreshAlignment(last,target);
                }
                note("MAP_ALIGN",String.format(Locale.ROOT,"%.1f -> %.1f deg at %.0f %.0f mm",before,degrees,x,y));
                pilot.status="已人工校正朝向 · 地图保留";save();render();dialog.dismiss();
            }catch(NumberFormatException ex){angle.setError("请输入有效数字");}
        });
    }

    void confirmOriginDialog() {
        new AlertDialog.Builder(this).setTitle("确认地图起点")
            .setMessage("将两驱动轮的轴中点放回地图起点，并按起点箭头摆正车头。停稳后确认。")
            .setPositiveButton("确认起点", (d, w) -> setOrigin(true)).setNegativeButton("取消", null).show();
    }
    void setOrigin(boolean reuse) {
        if (!online || last == null || !last.parked() || boardRouteRunning() || !boardRoute.isEmpty()) {
            halt("请连接小车并确认停车后再设置起点");
            return;
        }
        resetMap(reuse);
        acceptPose(last, received);
        halt(reuse ? "地图起点已确认" : "已开始新测区");
    }
    Socket newSocket() {
        ConnectivityManager cm = (ConnectivityManager) getSystemService(CONNECTIVITY_SERVICE);
        for (Network n : cm.getAllNetworks()) {
            NetworkCapabilities c = cm.getNetworkCapabilities(n);
            if (c != null && c.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                try {
                    return n.getSocketFactory().createSocket();
                } catch (IOException ignored) {
                }
            }
        }
        return new Socket();
    }
    void chooseConnection(String host) {
        if (host != null && host.isEmpty()) {
            halt("请输入小车或模拟器的地址");
            return;
        }
        autoConnect = true;
        if (Objects.equals(host, connectHost) && (online || connecting)) return;
        disconnect("已切换连接方式");
        connectHost = host;
        android.content.SharedPreferences.Editor prefs = getPreferences(0).edit().putBoolean("connect_by_ip", host != null);
        if (host != null) {
            address = host;
            prefs.putString("host", host);
        }
        prefs.apply();
        scheduleReconnect(0);
    }

    void scheduleReconnect(long delay) {
        ui.removeCallbacks(reconnect);
        if (foreground && autoConnect && !online && !connecting) ui.postDelayed(reconnect, delay);
    }

    void openConnection() {
        if (!foreground || !autoConnect || online || connecting) return;
        String host = connectHost;
        connecting = true;
        final ServerSocket server;
        try { server = host == null ? new ServerSocket() : null; }
        catch (IOException e) { retryAfterDrop("无法监听"); return; }
        listener = server;
        final int generation = ++session;
        pilot.status = host == null ? "自动等待热点内的小车" : "正在连接 " + host;
        render();
        worker.execute(() -> {
            Socket candidate = null;
            try {
                if (server != null) {
                    server.setReuseAddress(true);
                    server.bind(new InetSocketAddress(7071));
                    candidate = server.accept();
                    server.close();
                } else {
                    candidate = new Socket();
                    registerSocket(generation, candidate);
                    try {
                        candidate.connect(new InetSocketAddress(host, 7070), 1500);
                    } catch (IOException first) {
                        close(candidate);
                        candidate = newSocket();
                        registerSocket(generation, candidate);
                        candidate.connect(new InetSocketAddress(host, 7070), 1800);
                    }
                }
                final Socket s = candidate;
                registerSocket(generation, s);
                s.setSoTimeout(550);
                s.setTcpNoDelay(true);
                InputStream in = new BufferedInputStream(s.getInputStream());
                OutputStream out = s.getOutputStream();
                ui.post(() -> {
                    if (generation != session) {
                        close(s);
                        return;
                    }
                    exchange(generation, in, out, true);
                });
            } catch (Exception e) {
                close(candidate);
                failed(generation);
            }
        });
    }

    synchronized void registerSocket(int generation, Socket candidate) throws IOException {
        if (generation != session) throw new IOException("连接已切换");
        socket = candidate;
    }

    void acceptPose(Frame frame, long now) {
        if (needsMapOrigin || frame.rawSonar) return;
        boolean exploring = pilot.mode == Pilot.Mode.EXPLORE;
        boolean imuUnavailable = exploring && frame.sonarStopOnly &&
            (pilot.waitingForImu() || !frame.imuFresh() || frame.imuFeedbackFault());
        boolean manualMapping = !mappingBusy() && !boardRouteRunning() && boardRoute.isEmpty() &&
            smart.mode==SmartPilot.Mode.OFF && pilot.mode==Pilot.Mode.IDLE &&
            !(hybrid!=null && hybrid.open && hybrid.calibrating());
        boolean routeImuUnavailable = recovery.owns(frame) && (!frame.imuFresh() || frame.imuFeedbackFault());
        grid.accept(frame, !mappingBusy() && !imuUnavailable && !routeImuUnavailable, exploring || manualNearStop(), manualMapping);
        anchorBoardMs = frame.extended ? frame.boardMs : -1;
        anchorHost = connectHost;
        anchorReceived = now;
    }
    String nextCommand() {
        if (boardRouteStop) return "S";
        if (recovery.retreat.command != null) return recovery.retreat.command;
        if (recovery.waiting) return last.imuFeedbackFault() ? "S" : "Q";
        if (boardRouteRunning()) return "Q";
        if (!boardRoute.isEmpty()) {
            if (uploadedWaypoints < 0) return "H " + boardRouteId + " " + boardRoute.size() + " " + routePwm;
            if (uploadedWaypoints == boardRoute.size()) {
                if (!last.imuFresh()) {
                    pilot.status = "导航等待 IMU 恢复";
                    return "Q";
                }
                return "T " + boardRouteId;
            }
            return "W " + boardRouteId + " " + uploadedWaypoints + " " +
                grid.waypoint(boardRoute.get(uploadedWaypoints)).substring(2);
        }
        if (hybridActive()) {
            if (last == null) return "S";
            if (!last.sonarStopOnly) {
                if (!last.parked()) return "S";
                // Use the existing manual/explore mode and restoration ownership.
                if (restoreScanCommand == null) {
                    restoreScanCommand = "C " + last.servoMode + " " + (last.sonarEnabled ? 1 : 0);
                    getPreferences(0).edit().putString(scanPreferenceKey, restoreScanCommand).apply();
                }
                return "C 0 2";
            }
            return hybrid.imuPaused && last.parked() ? "Q" : hybrid.command;
        }
        // Once S is acknowledged, poll without clearing a later SW1 or fault latch.
        if (pilot.waitingForImu()) return last.parked() ? "Q" : "S";
        if (manualDrive() && !"K ".equals(wirePrefix)) {
            halt("当前车端协议不支持手动 5 cm 保护");
            return "S";
        }
        boolean manualNear = manualNearStop();
        if ((manualNear && !last.sonarStopOnly) || (preparingExploreScan && pilot.mode == Pilot.Mode.EXPLORE)) {
            if (!last.parked()) return "S";
            // Record ownership before sending, so a lost acknowledgement is recoverable.
            if (restoreScanCommand == null) {
                restoreScanCommand = "C " + last.servoMode + " " + (last.sonarEnabled ? 1 : 0);
                getPreferences(0).edit().putString(scanPreferenceKey, restoreScanCommand).apply();
            }
            return "C 0 2";
        }
        if (restoreScanCommand != null && !manualNear && pilot.mode != Pilot.Mode.EXPLORE) {
            if (last.sonarStopOnly) return last.parked() ? restoreScanCommand : "S";
            getPreferences(0).edit().remove(scanPreferenceKey).apply();
            restoreScanCommand = null;
        }
        if (localActive()) return localSonar.command;
        if (pendingPeripheral != null) {
            boolean parked = last != null && last.parked();
            return parked ? pendingPeripheral : "S";
        }
        if (diagnosticAngle != null) {
            if (task != null || manual != 'S' || pilot.mode != Pilot.Mode.IDLE ||
                smart.mode != SmartPilot.Mode.OFF)
                halt("探头固定测距中 · 请先恢复自动扫描");
            return "O";
        }
        if (task != null) return task;
        if (manual != 'S' && manualWarningSupported && voicePwm == 0)
            return manual + " " + Math.min(activePwm(), MAX_REVERSE_PWM) + " 2";
        if (manual == 'B' && reverseMotion()) return "B " + Math.min(activePwm(), MAX_REVERSE_PWM) + " 1";
        if (manual != 'S' && motionProfiles()) return manual + " " + activePwm() + " 0";
        String navigation = pilot.wireCommand(grid, desired);
        return motionProfiles() && !"S".equals(navigation) ? navigation + " " + activePwm() + " 0" : navigation;
    }

    void exchange(int generation, InputStream in, OutputStream out, boolean first) {
        if (generation != session || (!online && !first))
            return;
        if (!first && voiceInput != null && last.parked() && !boardRouteStop) {
            VoiceInput recording = voiceInput;
            voiceDialog.setMessage(recording.easter
                ? "请说完整问句：Who is the best teacher in the world? 或 Who is the best teaching assistant in the world? 录音超过 2 秒，满 5 秒自动发送。"
                : "请说 go straight、turn left、turn right、reversing 或 stop。最多 2 秒，可提前发送。");
            voiceDialog.getButton(AlertDialog.BUTTON_POSITIVE).setEnabled(true);
            worker.execute(() -> {
                try {
                    String label = recording.recognize(in, out);
                    ui.post(() -> {
                        if (session != generation) return;
                        if (voiceInput == recording) {
                            if (recording.easter) {
                                String answer = label.equals("BEST_TEACHER") ? "那还用问？当然是任小蕾老师"
                                        : label.equals("BEST_TEACHING_ASSISTANT") ? "那还用问，当然是好猫猫"
                                        : "未识别彩蛋问句";
                                note("EASTER", label);
                                halt(answer);
                            } else applyVoice(label);
                        }
                        exchange(generation, in, out, false);
                    });
                } catch (Exception e) {
                    ui.post(() -> {
                        if (session == generation) retryAfterDrop("语音通信失败，请确认车端固件和麦克风权限");
                    });
                }
            });
            return;
        }
        final boolean negotiate = first && initialStopSince == 0;
        final Frame before = last;
        final String action = negotiate ? "Q" : first ? "S" : nextCommand();
        final boolean checkObstacle = recovery.waiting && recovery.obstacle && "Q".equals(action);
        final boolean canProbe = !warningProbeDone;
        final boolean settingAngle = action.startsWith("M ");
        final String prefix = negotiate ? "K " : localActive() ? "P " : settingAngle || "O".equals(action) ? "P " : wirePrefix;
        final int id = seq = (seq + 1) & 65535;
        worker.execute(() -> {
            try {
                String command = prefix + action;
                String line;
                for (;;) {
                    log.append(id,"#TX",command);
                    try {
                        line = request(in, out, id, command);
                        break;
                    } catch (SocketTimeoutException e) {
                        if (!negotiate) throw e;
                        switch (command) {
                            case "K Q": command = "I S"; break;
                            case "I S": command = "H S"; break;
                            case "H S": command = "U S"; break;
                            case "U S": command = "Y S"; break;
                            case "Y S": command = "X S"; break;
                            case "X S": command = "W S"; break;
                            case "W S": command = "V S"; break;
                            case "V S": command = "S"; break;
                            default: throw e;
                        }
                    }
                }
                final String accepted = command;
                Frame f = Frame.parse(line, id, accepted);
                log.append(id, command, line);
                // Older boards stop and ignore unknown requests. Probe only after a
                // parked acknowledgement, never while the board owns a route.
                final boolean probed = canProbe && f.parked() && f.routeStatus != Frame.ROUTE_ACTIVE && f.routeStatus != Frame.ROUTE_LOADING &&
                    (command.equals("K Q") || command.equals("K S"));
                boolean supported = false;
                if (probed) {
                    int probeId = (id + 32768) & 65535;
                    try {
                        String caps = request(in, out, probeId, "K Q 3");
                        supported = Frame.parse(caps, probeId, "K Q 3").proximityMask >= 0;
                    } catch (SocketTimeoutException | IllegalArgumentException legacy) {
                        // Continue with the original protected commands on legacy firmware.
                    }
                }
                // P O reports the actual three latched near-stop bits. Only query it at rest.
                Frame obstacleScan = null;
                if (checkObstacle && f.routeStatus == Frame.ROUTE_BLOCKED && f.parked()) {
                    int probeId = (id + 32768) & 65535;
                    String raw = request(in, out, probeId, "P O");
                    Frame sonar = Frame.parse(raw, probeId, "P O");
                    log.append(probeId, "P O", raw);
                    obstacleScan = sonar;
                }
                final Frame obstacleFrame = obstacleScan;
                final boolean warningAvailable = supported;
                ui.post(() -> {
                    if (generation != session)
                        return;
                    final long now = SystemClock.elapsedRealtime();
                    if (probed) {
                        warningProbeDone = true;
                        manualWarningSupported = warningAvailable;
                    }
                    if (f.proximityMask > 0) {
                        proximityMask = f.proximityMask;
                        proximityUntil = now + 1000;
                    }
                    if (first) {
                        wirePrefix = accepted.substring(0, accepted.length() - 1);
                        if (f.routeStatus != Frame.ROUTE_ACTIVE && !f.parked()) {
                            if (initialStopSince == 0) initialStopSince = now;
                            if (f.state == 8 || now - initialStopSince >= 2500) {
                                retryAfterDrop("车端未确认停车");
                                return;
                            }
                            pilot.status = "等待车端确认停车";
                            render();
                            ui.postDelayed(() -> exchange(generation, in, out, true), 100);
                            return;
                        }
                        initialStopSince = 0;
                        boolean sameClock = Objects.equals(anchorHost, connectHost) && f.extended &&
                            Frame.continuesUptime(anchorBoardMs, f.boardMs, now - anchorReceived);
                        if ((grid.hasAnchor() && !sameClock) || (f.routeStatus == Frame.ROUTE_ACTIVE && !grid.hasAnchor()))
                            needsMapOrigin = true;
                        if (!sameClock || f.routeStatus != Frame.ROUTE_ACTIVE) recovery.clear();
                        if (!sameClock && f.routeStatus != Frame.ROUTE_ACTIVE) reportRouteAfterReconnect = false;
                        String host = socket.getInetAddress().getHostAddress();
                        if (hybrid!=null) hybrid.reconnect(host,f,now);
                        scanPreferenceKey = "restore_scan_command_" + host;
                        String oldKey = "restore_full_scan_" + host;
                        if (getPreferences(0).getBoolean(oldKey, false))
                            getPreferences(0).edit().putString(scanPreferenceKey, "C 0 1").remove(oldKey).apply();
                        restoreScanCommand = "K ".equals(wirePrefix) ? getPreferences(0).getString(scanPreferenceKey, null) : null;
                        latestImuEvent = null;
                        if (f.peripherals && f.servoMode == 1 && f.sonarEnabled && f.servo != f.bearing[0])
                            diagnosticAngle = f.servo;
                        pilot.status = "已连接";
                        online = true;
                        connecting = false;
                    }
                    last = f;
                    int event = f.eventCode & 255;
                    if (f.eventId != 0 && (event == 8 || event == 9)) latestImuEvent = f;
                    sent = accepted;
                    received = now;
                    confirmBoardUpload(action, f, now);
                    if (boardRouteStop && "S".equals(action) && f.parked()) boardRouteStop = false;
                    if (action.equals("C 0 2") && (preparingExploreScan || manualNearStop())) {
                        preparingExploreScan = false;
                        if (!f.sonarStopOnly || !f.sonarEnabled || f.servoMode != 0)
                            halt("车端未确认 5 cm 近障保护");
                    }
                    if (pilot.mode == Pilot.Mode.EXPLORE && "K ".equals(wirePrefix) &&
                            !preparingExploreScan && !f.sonarStopOnly)
                        halt("探索测距模式已改变，请重新启动任务");
                    if (action.equals(pendingPeripheral))
                        confirmPeripheral(action, before, f);
                    acceptPose(f, now);
                    if (hybrid != null && hybrid.open) {
                        // Hybrid sessions anchor to the board pose at creation, independently of the patrol map.
                        if (accepted.startsWith("K ") && !localActive() &&
                                 pilot.mode == Pilot.Mode.IDLE && smart.mode == SmartPilot.Mode.OFF &&
                                 !boardRouteRunning() && boardRoute.isEmpty()) hybrid.observe(f, now);
                    }
                    if (hybridActive()) {
                        hybrid.tick(f, now);
                        taskId = hybrid.id;
                        pilot.status = hybrid.status;
                        if (!hybrid.running) note("HYBRID", hybrid.summary().replace('\n', ' '));
                        render();
                        ui.postDelayed(() -> exchange(generation, in, out, false), 100);
                        return;
                    }
                    if (localActive()) {
                        localSonar.tick(f, now);
                        taskId = localSonar.id;
                        pilot.status = localSonar.status;
                        if (!localSonar.running) {
                            saveLocalSonar();
                            note("LOCAL_SONAR", localSonar.summary().replace('\n', ' '));
                        }
                        render();
                        ui.postDelayed(() -> exchange(generation, in, out, false), 100);
                        return;
                    }
                    if (!boardRouteStop && handleRouteRecovery(f, now, obstacleFrame)) {
                        reportRouteAfterReconnect = false;
                        render();
                        ui.postDelayed(() -> exchange(generation, in, out, false), 100);
                        return;
                    }
                    if (f.routeStatus == Frame.ROUTE_ACTIVE) {
                        observedRouteId = f.routeId;
                        manual = desired = 'S';
                        task = null;
                        pilot.status = "车端导航 " + f.routeIndex + "/" + f.routeCount;
                    } else if ((before != null && before.routeStatus == Frame.ROUTE_ACTIVE) ||
                            (reportRouteAfterReconnect && f.routeId != 0 && f.routeId == observedRouteId)) {
                        if (f.routeStatus == Frame.ROUTE_DONE) pilot.goals.clear();
                        halt(f.routeStatus == Frame.ROUTE_DONE ? "车端路线已完成"
                            : f.routeStatus == Frame.ROUTE_BLOCKED ? "5 cm 超声保护停车" : "车端路线已停止");
                    }
                    reportRouteAfterReconnect = false;
                    boolean exploring = pilot.mode == Pilot.Mode.EXPLORE;
                    boolean wasWaiting = pilot.waitingForScan();
                    boolean imuWasPaused = pilot.waitingForImu();
                    desired = preparingExploreScan ? 'S' : manual == 'S' ? pilot.step(grid, f, now) : manual;
                    if (exploring && pilot.mode == Pilot.Mode.EXPLORE && imuWasPaused != pilot.waitingForImu())
                        note("EXPLORE", pilot.waitingForImu() ? pilot.status : "IMU 已稳定恢复 · 重新规划探索");
                    if (exploring && (pilot.mode == Pilot.Mode.IDLE || wasWaiting != pilot.waitingForScan()))
                        note("EXPLORE", pilot.status);
                    if (f.state != 3) noRangeSince = 0;
                    else if (noRangeSince == 0) noRangeSince = now;
                    if (f.state == 8) halt("驱动线停车电平异常，请断开电机支路检查");
                    else if ((f.state == 7 && !(f.imuFeedbackFault() && pilot.waitingForImu())) || f.state == 5 || f.state == 4)
                        halt(f.state == 7 ? "反馈异常停车 · 检查 IMU 和码盘" : "车端已停车，需重新操作");
                    else if (task != null && f.taskId == taskId && f.state == 6)
                        { if (smart.mode == SmartPilot.Mode.OFF) halt("目标已完成"); else smart.completed(); }
                    else if (manual == 'B' && "B".equals(f.applied) && f.state == 6)
                        halt("已到单次倒车距离上限");
                    else if ((task != null || manual != 'S') && (manualNearStop()
                            ? f.sonarStopOnly && f.state == 2
                            : f.state == 2 || (f.state == 3 && now - noRangeSince > 1800)))
                        halt(f.state == 2 ? (f.sonarStopOnly ? "5 cm 超声保护停车" : "遇障停车") : "回波无效，已停车");
                    smart.tick();
                    render();
                    if (now - saved > 5000) {
                        save();
                        saved = now;
                    }
                    ui.postDelayed(() -> exchange(generation, in, out, false), 100);
                });
            } catch (Exception e) {
                if (settingAngle && e instanceof SocketTimeoutException) {
                    ui.post(() -> {
                        if (generation == session) retryAfterDrop("角度指令未确认");
                    });
                } else {
                    failed(generation);
                }
            }
        });
    }
    static String request(InputStream in, OutputStream out, int id, String command) throws IOException {
        out.write((id + " " + command + "\n").getBytes(StandardCharsets.US_ASCII));
        out.flush();
        StringBuilder line = new StringBuilder();
        long deadline = SystemClock.elapsedRealtime()+550;
        int c;
        while ((c = in.read()) != '\n') {
            if (SystemClock.elapsedRealtime() > deadline || c < 32 || c > 126 || line.length() >= 895) throw new IOException("遥测中断");
            line.append((char)c);
        }
        if (SystemClock.elapsedRealtime() > deadline) throw new IOException("遥测超时");
        return line.toString();
    }
    void failed(int generation) {
        ui.post(() -> {
            if (generation == session)
                retryAfterDrop(online ? "连接中断" : "连接未建立");
        });
    }

    void retryAfterDrop(String why) {
        boolean keepRunningRoute = !recovery.waiting && (last == null ||
            (last.routeStatus == Frame.ROUTE_ACTIVE && recovery.owns(last)));
        disconnect(why + (foreground && autoConnect ? " · 将自动重连" : ""), keepRunningRoute, true);
        scheduleReconnect(1500);
    }
    static void close(Socket s) {
        if (s != null)
            try {
                s.close();
            } catch (IOException ignored) {
            }
    }
    void disconnect(String why) {
        disconnect(why, false, false);
    }
    private void disconnect(String why, boolean keepRunningRoute, boolean keepHybrid) {
        ui.removeCallbacks(reconnect);
        if (boardRouteRunning()) reportRouteAfterReconnect = true;
        if (!boardRoute.isEmpty() && uploadedWaypoints == boardRoute.size()) {
            reportRouteAfterReconnect = true;
            observedRouteId = boardRouteId;
        }
        if (hybrid!=null && hybrid.open) {
            if (!keepHybrid) hybrid.end();
            else if (online && last!=null && socket!=null && socket.getInetAddress()!=null)
                hybrid.suspend(socket.getInetAddress().getHostAddress(),last,received);
        }
        synchronized (this) {
            ++session;
            close(socket);
            socket = null;
        }
        online = connecting = false;
        java.util.Arrays.fill(grid.nearReturns, null);
        warningProbeDone = manualWarningSupported = false;
        proximityUntil = 0;
        if (listener != null) try { listener.close(); } catch (IOException ignored) {}
        listener = null;
        if (last != null)
            save();
        last = null;
        wirePrefix = "";
        diagnosticAngle = null;
        initialStopSince = 0;
        boardRouteStop = false;
        halt(why, keepRunningRoute);
    }
    void render() {
        if (lockMap == null)
            return;
        lockMap.setText(grid.lockedSurvey ? "地图已锁定" : "保存并锁定");
        lockMap.setEnabled(!grid.fixed() && !boardRouteRunning() && boardRoute.isEmpty());
        explore.setText(hybrid!=null && hybrid.open ? "自主补图" : "自主探索");
        explore.setEnabled(!grid.fixed() || (hybrid!=null && hybrid.open));
        localMapping.setEnabled(!grid.lockedSurvey);
        hybridMapping.setEnabled(!grid.lockedSurvey);
        map.setKeepScreenOn(pilot.mode == Pilot.Mode.EXPLORE || hybridActive());
        link.setText(online ? "断开" : connecting ? "连接设置" : "连接");
        pwmControl.setEnabled(online && last != null && motionProfiles());
        pwmControl.setText("PWM " + activePwm() + "%");
        final boolean allowReverse = online && last != null && last.imuReady && reverseMotion();
        reverseHold.setEnabled(allowReverse);
        reverseDistance.setEnabled(allowReverse);
        peripheralControl.setEnabled(online && last != null && last.peripherals);
        String headerStatus = ROUTE_UPLOAD_STATUS.equals(pilot.status) ? "" : "  ·  " + pilot.status;
        info.setText((online ? "在线" : "离线") + headerStatus + "  ·  " + grid.fix
            + (online && needsMapOrigin && !boardRouteRunning() ? "  ·  待确认巡逻图起点" : ""));
        String text = grid.manual() ? "白格 可选　深色 障碍　箭头 小车朝向"
            : grid.visionReference ? "白色 已确认　浅黄 预览　灰色 未知　深色 障碍"
            : "灰色 未知　白色 可通行　深色 障碍";
        if (last != null) {
            String[] names = {"待命", "行驶", "障碍停车", "回波无效", "失联停车", "按键停车", "目标完成", "反馈异常", "驱动线异常"};
            text = names[last.state] + "   前 " + distance(0) + "   左 " + distance(1) + "   右 "
                + distance(2);
            if (last.extended)
                text += "\n左轮 " + last.speed + " mm/s　累计 " + last.travel + " mm　"
                    + (last.imuReady ? "相对航向 " + last.angle + "°" : "IMU 未就绪")
                    + (last.logFailed ? "　车端日志写入异常" : "");
        }
        if (last != null && last.full) {
            text = Frame.STATES[last.state]+"  前 "+distance(0)+"  左 "+distance(1)+"  右 "+distance(2)
                +String.format(Locale.ROOT,"\n左/右 %.1f / %.1f RPM　车速 %d mm/s　累计 %d mm",
                    last.leftRpm10/10.0,last.rightRpm10/10.0,last.centerSpeed,last.centerTravel);
            if (last.fault != 0) text += "　"+Frame.FAULTS[last.fault];
            if (diagnosticAngle != null) {
                String rawDistance = last.rawSonar && last.rays[0].mm >= 0
                    ? String.format(Locale.ROOT, "%.1f cm", last.rays[0].mm / 10.0) : "—";
                text = servoAngleLabel(diagnosticAngle) + " · 原始回波 " + rawDistance;
                if ((last.sonarFlags & 64) != 0) text += " · 回波跳变";
                else if ((last.sonarFlags & 1) != 0) text += " · 待确认";
                text += "\n小车停车 · 固定角度测距";
            } else if (last.sonarStopOnly) {
                text += manualWarningSupported && (manual != 'S' && voicePwm==0 || task!=null && task.endsWith(" 2"))
                    ? "\n手动 3 cm 仅警告" : manualWarningSupported ? "\n手动 3 cm 仅警告 · 自动 5 cm 停车" : "\n超声仅 5 cm 停车";
            } else if (last.peripherals && (last.servoMode != 0 || !last.sonarEnabled)) {
                text += "\n" + Frame.SERVO_MODES[last.servoMode] + (last.sonarEnabled ? " · 测距开启" : " · 测距关闭");
            }
        }
        if (log.diskError || log.dropped.get() > 0) text += "　日志缺口 "+log.dropped.get();
        if (online && SystemClock.elapsedRealtime() < proximityUntil) {
            String sides = ((proximityMask & 1) != 0 ? "前 " : "") +
                ((proximityMask & 2) != 0 ? "左 " : "") + ((proximityMask & 4) != 0 ? "右 " : "");
            text += "\n⚠ " + sides.trim() + " 净距 ≤ 3 cm · 可点停车";
        }
        ranges.setText(text);
        if (details != null) {
            if (last == null || !last.full) details.setText("连接双轮固件后显示全部字段");
            else try {
                org.json.JSONObject snapshot = Telemetry.snapshot(last,grid,sent);
                if (latestImuEvent != null) snapshot.put("latest_received_imu_event",Telemetry.imuEvent(latestImuEvent));
                details.setText(snapshot.toString(2));
            }
                catch (org.json.JSONException e) { details.setText("遥测字段无效"); }
        }
        if (!boardRoute.isEmpty()) map.routeLine = boardRoute;
        else if (last != null && recovery.owns(last)) map.routeLine = recovery.remaining();
        else map.routeLine = pilot.path;
        map.invalidate();
    }
    String distance(int i) {
        int mm = last.rays[i].mm;
        return mm < 0 ? "—" : (mm / 10) + " cm";
    }
    void save() {
        if (grid.fixed()) return;
        final byte[] evidence = grid.evidence.clone();
        final double x = grid.x, y = grid.y, heading = grid.heading;
        final AtomicFile destination = file;
        java.util.Map<Integer,Grid.Witness> views = new java.util.HashMap<>(grid.obstacleViews);
        final int cx=grid.centerX, cy=grid.centerY, mm=grid.cellMm;
        mapWrites.execute(() -> saveMap(destination,x,y,heading,evidence,views,cx,cy,mm));
    }
    static boolean saveMap(AtomicFile file,double x,double y,double heading,byte[] evidence) {
        return saveMap(file,x,y,heading,evidence,null,0,0,Grid.REFERENCE_CELL);
    }
    private static boolean saveMap(AtomicFile file,double x,double y,double heading,byte[] evidence,
                                   java.util.Map<Integer,Grid.Witness> views,int cx,int cy,int mm) {
        FileOutputStream fos = null;
        try {
            fos = file.startWrite();
            DataOutputStream out = new DataOutputStream(fos);
            Grid.writeSaved(out,x,y,heading,evidence,views,cx,cy,mm);
            out.flush();
            file.finishWrite(fos);
            return true;
        } catch (IOException e) {
            if (fos != null)
                file.failWrite(fos);
            return false;
        }
    }
    void load() {
        String locked = getPreferences(0).getString(ACTIVE_LOCKED_MAP, null);
        if (locked != null) {
            if (loadMap(new AtomicFile(new File(lockedMapsDir, locked)), false)) return;
            Toast.makeText(this, "无法读取上次锁定的地图", Toast.LENGTH_LONG).show();
            getPreferences(0).edit().remove(ACTIVE_LOCKED_MAP).apply();
        }
        if (getPreferences(0).getBoolean("manual_map_active", false)) {
            try (InputStream in = manualFile.openRead()) {
                grid = ManualMap.parse(ManualMap.read(in));
                needsMapOrigin = true;
                return;
            } catch (IOException | org.json.JSONException ignored) {
                getPreferences(0).edit().remove("manual_map_active").apply();
            }
        }
        loadMap(file, false);
    }

    static Grid readMap(AtomicFile source) throws IOException {
        return readMap(source,true);
    }

    private static Grid readMap(AtomicFile source,boolean vision) throws IOException {
        try (DataInputStream in = new DataInputStream(source.openRead())) {
            return Grid.readSaved(in,vision);
        }
    }

    boolean loadMap(AtomicFile source, boolean vision) {
        try {
            Grid loaded = readMap(source,vision);
            loaded.visionReference = vision;
            if (vision) loaded.fix = "视觉地图 · 里程定位";
            boolean locked = lockedMapsDir.equals(source.getBaseFile().getParentFile());
            if (locked) loaded.lockSurvey();
            grid = loaded.fixed() ? loaded : loaded.configured(mapRules);
            needsMapOrigin = true;
            anchorBoardMs = -1;
            observedRouteId = 0;
            reportRouteAfterReconnect = false;
            getPreferences(0).edit().remove("manual_map_active")
                .putString(ACTIVE_LOCKED_MAP, locked ? source.getBaseFile().getName() : null).apply();
            if (map != null) {
                map.grid = grid;
                map.panX = map.panY = 0;
                pilot.goals.clear();
            }
            return true;
        } catch (IOException ignored) {
            return false;
        }
    }
    @Override protected void onResume() {
        super.onResume();
        foreground = true;
        scheduleReconnect(0);
    }
    @Override protected void onPause() {
        foreground = false;
        disconnect("已停止控制",false,true);
        super.onPause();
    }
    @Override protected void onDestroy() {
        smart.cancel();
        smart.network.shutdownNow();
        log.closing = true;
        worker.shutdownNow();
        super.onDestroy();
    }
}
