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
import java.nio.charset.StandardCharsets;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public final class MainActivity extends Activity {
    Grid grid = new Grid();
    Pilot pilot = new Pilot();
    MapView map;
    TextView info, ranges;
    Button link, pwmControl, reverseHold, reverseDistance, peripheralControl;
    final Handler ui = new Handler(Looper.getMainLooper());
    final ExecutorService worker = Executors.newSingleThreadExecutor();
    static final ThreadPoolExecutor mapWrites = new ThreadPoolExecutor(1,1,0,TimeUnit.SECONDS,
        new ArrayBlockingQueue<>(1),new ThreadPoolExecutor.DiscardOldestPolicy());
    volatile Socket socket;
    volatile ServerSocket listener;
    volatile int session;
    int seq, taskId;
    String task, pendingPeripheral;
    final java.util.ArrayList<Integer> boardRoute = new java.util.ArrayList<>();
    int boardRouteId, uploadedWaypoints, observedRouteId;
    boolean boardRouteStop, skipReconnectAnchor;
    Integer diagnosticAngle;
    DriveLog log;
    SmartPilot smart;
    TextView details;
    long received;
    String sent = "S", wirePrefix = "";
    static final int EXPORT_LOG = 7, VISION_MAP = 8, MANUAL_MAP = 9;
    boolean online, connecting;
    int motionPwm;
    char manual = 'S', desired = 'S';
    String address;
    Frame last, latestImuEvent;
    AtomicFile file, manualFile;
    long saved, noRangeSince, initialStopSince;
    int dp(int n) {
        return Math.round(getResources().getDisplayMetrics().density * n);
    }

    public void onCreate(Bundle b) {
        super.onCreate(b);
        file = new AtomicFile(new File(getFilesDir(), "survey-v1"));
        manualFile = new AtomicFile(new File(getFilesDir(), "manual-map-v1.json"));
        address = getPreferences(0).getString("host", "192.168.4.1");
        motionPwm = getPreferences(0).getInt("motion_pwm", 60);
        log = new DriveLog(getFilesDir());
        smart = new SmartPilot(this);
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
            if (online || connecting)
                disconnect("已断开");
            else
                connectDialog();
        });
        button(head, "遥测", this::detailsDialog);
        button(head, "智能", this::smartDialog);
        info = new TextView(this);
        page.addView(info);
        map = new MapView(this);
        map.grid = grid;
        map.pilot = pilot;
        page.addView(map, new LinearLayout.LayoutParams(-1, 0, 1));
        map.tap = id -> {
            if (!boardRouteRunning() && boardRoute.isEmpty() && pilot.mode == Pilot.Mode.IDLE && pilot.goals.size() < 48) {
                if (grid.manual() && grid.evidence[id] >= 0) {
                    pilot.status = "请选择白色通行格";
                    render();
                    return;
                }
                pilot.goals.add(id);
                pilot.status = grid.manual() ? "目标 " + grid.rowOf(id) + " 行 " + grid.columnOf(id) + " 列 · 已选 " + pilot.goals.size() + " 点"
                    : "已选 " + pilot.goals.size() + " 个途经点";
                if (grid.manual() && pilot.goals.size() == 1) {
                    pilot.path.clear();
                    pilot.path.addAll(Pilot.manualPath(grid, id));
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
        button(routes, "自主探索", () -> start(Pilot.Mode.EXPLORE));
        button(routes, "地图", this::mapDialog);
        LinearLayout drive = row(page);
        hold(drive, "左转", 'L');
        hold(drive, "前进", 'F');
        hold(drive, "右转", 'R');
        reverseHold = hold(drive, "按住倒车", 'B');
        reverseHold.setContentDescription("按住倒车，松手停车。操作前确认车尾空旷");
        pwmControl = button(drive, "PWM", this::pwmDialog);
        LinearLayout moves = row(page);
        button(moves, "持续前进", () -> {
            if (last == null) { halt("请先连接小车"); return; }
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
        peripheralControl = button(actions, "外设", this::peripheralDialog);
        Button stop = button(actions, "停车", () -> {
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
            if (action == MotionEvent.ACTION_DOWN && online && last != null) {
                if (motion == 'B' && (!reverseMotion() || !last.imuReady)) return true;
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
    boolean boardRouteRunning() {
        return last != null && last.routeStatus == Frame.ROUTE_ACTIVE;
    }
    boolean angleSupported() {
        return !stopOnly() && ("K ".equals(wirePrefix) || "I ".equals(wirePrefix));
    }
    int activePwm() {
        return stopOnly() ? Math.min(motionPwm, 60) : motionPwm;
    }

    void peripheralDialog() {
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
        stopOnly.setText("仅保留 5 cm 停车保护");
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
            .setMessage("5 cm 停车保护会扫描车前和两侧。普通超声模式可用来测距、建图和绕行。")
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

    void queuePeripheral(String command) {
        if (!online || last == null || !last.peripherals) return;
        halt("等待车端确认停车");
        pendingPeripheral = command;
    }

    void resetMap(boolean reuse) {
        if (!reuse) {
            pilot.goals.clear();
            getPreferences(0).edit().remove("manual_map_active").apply();
        }
        grid = reuse ? grid.restarted() : new Grid();
        map.grid = grid;
        map.panX = map.panY = 0;
    }

    void confirmPeripheral(String action, Frame before, Frame after) {
        pendingPeripheral = null;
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
        CheckBox bypass = new CheckBox(this);
        bypass.setText("本次旁路超声波，保留 IMU");
        if (motionProfiles() && !reverse && !stopOnly()) form.addView(bypass);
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
                    boolean profile = motionProfiles();
                    boolean skip = reverse || (profile && !stopOnly() && bypass.isChecked());
                    if (!reverse && skip && (motionPwm > 60 || Math.abs(value) > (turn ? 90 : 30))) {
                        halt(turn ? "旁路时最多转 90°，PWM 不超过 60%" : "旁路时最多前进 30 cm，PWM 不超过 60%");
                        return;
                    }
                    taskId = taskId % 65535 + 1;
                    task = (turn ? "A " : "D ") + taskId + " " + (turn ? value : value * (reverse ? -10 : 10));
                    if (profile) task += " " + (reverse ? Math.min(activePwm(),60) : activePwm()) + " " + (skip ? 1 : 0);
                    pilot.status = (turn ? "转动 " + value + "°" : (reverse ? "倒车 " : "前进 ") + value + " cm")
                        + (skip && !stopOnly() ? " · 本次旁路超声波" : "");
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
    void mapDialog() {
        if (boardRouteRunning()) return;
        java.util.ArrayList<String> names = new java.util.ArrayList<>();
        java.util.ArrayList<Runnable> actions = new java.util.ArrayList<>();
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
    }

    void setManualMap(Grid loaded) {
        grid = loaded;
        observedRouteId = 0;
        skipReconnectAnchor = false;
        getPreferences(0).edit().putBoolean("manual_map_active", true).apply();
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
    }

    @Override protected void onActivityResult(int request, int result, Intent data) {
        super.onActivityResult(request, result, data);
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
    void halt(String why) {
        smart.cancel();
        boardRoute.clear();
        if (!why.equals(pilot.status)) note("STATUS",why);
        noRangeSince = 0;
        task = null;
        pendingPeripheral = null;
        manual = desired = 'S';
        pilot.stop(why);
        render();
    }
    void start(Pilot.Mode m) {
        if (stopOnly() && m != Pilot.Mode.ROUTE) {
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
        if (stopOnly() && m == Pilot.Mode.ROUTE) {
            startBoardRoute();
            return;
        }
        noRangeSince = 0;
        task = null;
        pendingPeripheral = null;
        manual = desired = 'S';
        smart.cancel();
        pilot.start(m, grid, SystemClock.elapsedRealtime());
        render();
    }

    void startBoardRoute() {
        if (!last.parked() || !last.imuReady || skipReconnectAnchor) {
            halt("请先停稳并确认地图起点和 IMU");
            return;
        }
        if (pilot.goals.isEmpty()) { halt("先点地图添加途经点"); return; }
        java.util.ArrayList<Integer> path = Pilot.boardPath(grid, pilot.goals);
        if (path.isEmpty() || path.size() > 48) {
            halt(path.isEmpty() ? "没有净空足够的路线" : "路线太长，请分段选择目标");
            return;
        }
        halt("正在上传整条路线");
        boardRoute.addAll(path);
        pilot.path.addAll(path);
        boardRouteId = last.routeId % 65535 + 1;
        uploadedWaypoints = -1;
        boardRouteStop = false;
        render();
    }

    void confirmBoardUpload(String action, Frame frame) {
        if (boardRoute.isEmpty() || "HWT".indexOf(action.charAt(0)) < 0) return;
        char type = action.charAt(0);
        int expected = type == 'H' ? 0 : uploadedWaypoints + 1;
        boolean confirmed = frame.routeId == boardRouteId && frame.routeCount == boardRoute.size() &&
            (type == 'T' ? frame.routeStatus == Frame.ROUTE_ACTIVE || frame.routeStatus == Frame.ROUTE_DONE
                : frame.routeStatus == Frame.ROUTE_LOADING && frame.routeIndex == expected);
        if (!confirmed) {
            boardRouteStop = true;
            halt("车端未确认完整路线，已请求停车");
        } else if (type == 'T') {
            boardRoute.clear();
        } else {
            uploadedWaypoints = expected;
        }
    }
    void connectDialog() {
        EditText field = new EditText(this);
        field.setSingleLine();
        field.setText(address);
        new AlertDialog.Builder(this)
            .setTitle("连接巡逻车")
            .setMessage("先打开手机的 2.4 GHz 热点。小车上线后会主动连接。")
            .setPositiveButton("等待小车", (d, w) -> mapChoice(null))
            .setNeutralButton("输入 IP", (d, w) -> new AlertDialog.Builder(this)
                .setTitle("小车或模拟器 IP").setView(field)
                .setPositiveButton("下一步", (a, b) -> mapChoice(field.getText().toString().trim()))
                .setNegativeButton("取消", null).show())
            .setNegativeButton("取消", null).show();
    }
    void mapChoice(String host) {
        new AlertDialog.Builder(this).setTitle("巡逻地图")
            .setMessage(grid.manual()
                ? "把车轴中点放回手动地图标记的位置，车头按地图起点箭头摆正，再选择「复用原图」。"
                : grid.visionReference ? "将车轴中点放在扫描起点，车头对准前方标记，再复用原图。"
                : "复用原图时，将车放回原起点并朝原方向。")
            .setPositiveButton("新测区", (d, w) -> connect(host, false))
            .setNeutralButton("复用原图", (d, w) -> connect(host, true))
            .setNegativeButton("取消", null).show();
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
    void connect(String host, boolean reuse) {
        if (host != null && host.isEmpty()) {
            halt("请输入小车或模拟器的地址");
            return;
        }
        disconnect(host == null ? "等待热点内的小车" : "正在连接");
        connecting = true;
        final ServerSocket server;
        try { server = host == null ? new ServerSocket() : null; }
        catch (IOException e) { disconnect("无法监听"); return; }
        listener = server;
        if (host != null) {
            address = host;
            getPreferences(0).edit().putString("host", address).apply();
        }
        final int generation = session;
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
                    try {
                        candidate.connect(new InetSocketAddress(host, 7070), 1500);
                    } catch (IOException first) {
                        close(candidate);
                        candidate = newSocket();
                        candidate.connect(new InetSocketAddress(host, 7070), 1800);
                    }
                }
                final Socket s = candidate;
                s.setSoTimeout(550);
                s.setTcpNoDelay(true);
                InputStream in = new BufferedInputStream(s.getInputStream());
                OutputStream out = s.getOutputStream();
                ui.post(() -> {
                    if (generation != session) {
                        close(s);
                        return;
                    }
                    socket = s;
                    online = true;
                    connecting = false;
                    // Wait for the first valid stopped response before replacing a saved map.
                    exchange(generation, in, out, true, reuse);
                });
            } catch (Exception e) {
                close(candidate);
                failed(generation, e);
            }
        });
    }
    String nextCommand() {
        if (boardRouteStop) return "S";
        if (boardRouteRunning()) return "Q";
        if (!boardRoute.isEmpty()) {
            if (uploadedWaypoints < 0) return "H " + boardRouteId + " " + boardRoute.size() + " " + activePwm();
            if (uploadedWaypoints == boardRoute.size()) return "T " + boardRouteId;
            return "W " + boardRouteId + " " + uploadedWaypoints + " " +
                grid.waypoint(boardRoute.get(uploadedWaypoints)).substring(2);
        }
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
        if (manual == 'B' && reverseMotion()) return "B " + Math.min(activePwm(),60) + " 1";
        if (manual != 'S' && motionProfiles()) return manual + " " + activePwm() + " 0";
        String navigation = pilot.wireCommand(grid, desired);
        return motionProfiles() && !"S".equals(navigation) ? navigation + " " + activePwm() + " 0" : navigation;
    }

    void exchange(int generation, InputStream in, OutputStream out, boolean first, boolean reuse) {
        if (generation != session || !online)
            return;
        final boolean negotiate = first && initialStopSince == 0;
        final Frame before = last;
        final String action = negotiate ? "Q" : first ? "S" : nextCommand();
        final boolean settingAngle = action.startsWith("M ");
        final String prefix = negotiate ? "K " : settingAngle || "O".equals(action) ? "P " : wirePrefix;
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
                ui.post(() -> {
                    if (generation != session)
                        return;
                    if (first) {
                        wirePrefix = accepted.substring(0, accepted.length() - 1);
                        boolean continueRoutePose = f.routeId != 0 && observedRouteId == f.routeId && reuse;
                        if (f.routeStatus == Frame.ROUTE_ACTIVE || continueRoutePose) {
                            skipReconnectAnchor = skipReconnectAnchor || !grid.hasAnchor();
                        } else if (!f.parked()) {
                            long now = SystemClock.elapsedRealtime();
                            if (initialStopSince == 0) initialStopSince = now;
                            if (f.state == 8 || now - initialStopSince >= 2500) {
                                disconnect("车端未确认停车 · 地图已保留");
                                return;
                            }
                            pilot.status = "等待车端确认停车";
                            render();
                            ui.postDelayed(() -> exchange(generation, in, out, true, reuse), 100);
                            return;
                        }
                        initialStopSince = 0;
                        if (f.routeStatus != Frame.ROUTE_ACTIVE && !continueRoutePose) {
                            resetMap(reuse);
                            skipReconnectAnchor = false;
                            observedRouteId = 0;
                        }
                        latestImuEvent = null;
                        if (f.peripherals && f.servoMode == 1 && f.sonarEnabled && f.servo != f.bearing[0])
                            diagnosticAngle = f.servo;
                        pilot.status = "已连接";
                    }
                    last = f;
                    int event = f.eventCode & 255;
                    if (f.eventId != 0 && (event == 8 || event == 9)) latestImuEvent = f;
                    sent = accepted;
                    received = SystemClock.elapsedRealtime();
                    confirmBoardUpload(action, f);
                    if (boardRouteStop && "S".equals(action) && f.parked()) boardRouteStop = false;
                    if (action.equals(pendingPeripheral))
                        confirmPeripheral(action, before, f);
                    if (!f.rawSonar && !skipReconnectAnchor) grid.accept(f);
                    if (f.routeStatus == Frame.ROUTE_ACTIVE) {
                        observedRouteId = f.routeId;
                        manual = desired = 'S';
                        task = null;
                        pilot.status = "车端导航 " + f.routeIndex + "/" + f.routeCount;
                    } else if (before != null && before.routeStatus == Frame.ROUTE_ACTIVE) {
                        if (f.routeStatus == Frame.ROUTE_DONE) pilot.goals.clear();
                        halt(f.routeStatus == Frame.ROUTE_DONE ? "车端路线已完成"
                            : f.routeStatus == Frame.ROUTE_BLOCKED ? "5 cm 超声保护停车" : "车端路线已停止");
                    }
                    long now = SystemClock.elapsedRealtime();
                    desired = manual == 'S' ? pilot.step(grid, f, now) : manual;
                    if (f.state != 3) noRangeSince = 0;
                    else if (noRangeSince == 0) noRangeSince = now;
                    if (f.state == 8) halt("驱动线停车电平异常，请断开电机支路检查");
                    else if (f.state == 7 || f.state == 5 || f.state == 4)
                        halt(f.state == 7 ? "反馈异常停车 · 检查 IMU 和码盘" : "车端已停车，需重新操作");
                    else if (task != null && f.taskId == taskId && f.state == 6)
                        { if (smart.mode == SmartPilot.Mode.OFF) halt("目标已完成"); else smart.completed(); }
                    else if (manual == 'B' && "B".equals(f.applied) && f.state == 6)
                        halt("已到单次倒车距离上限");
                    else if ((task != null || manual != 'S') && (f.state == 2 || (f.state == 3 && now - noRangeSince > 1800)))
                        halt(f.state == 2 ? (f.sonarStopOnly ? "5 cm 超声保护停车" : "遇障停车") : "回波无效，已停车");
                    smart.tick();
                    render();
                    if (now - saved > 5000) {
                        save();
                        saved = now;
                    }
                    ui.postDelayed(() -> exchange(generation, in, out, false, false), 100);
                });
            } catch (Exception e) {
                if (settingAngle && e instanceof SocketTimeoutException) {
                    ui.post(() -> {
                        if (generation == session) disconnect("角度指令未确认 · 请检查固件是否支持自定义角度");
                    });
                } else {
                    failed(generation, e);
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
    void failed(int generation, Exception e) {
        ui.post(() -> {
            if (generation == session)
                disconnect(boardRouteRunning() || (!boardRoute.isEmpty() && uploadedWaypoints == boardRoute.size())
                    ? "连接中断 · 请重连查看车端路线" : "连接中断 · " + e.getClass().getSimpleName());
        });
    }
    static void close(Socket s) {
        if (s != null)
            try {
                s.close();
            } catch (IOException ignored) {
            }
    }
    void disconnect(String why) {
        ++session;
        online = connecting = false;
        if (listener != null) try { listener.close(); } catch (IOException ignored) {}
        listener = null;
        close(socket);
        socket = null;
        if (last != null)
            save();
        last = null;
        wirePrefix = "";
        diagnosticAngle = null;
        initialStopSince = 0;
        boardRouteStop = false;
        halt(why);
    }
    void render() {
        if (info == null)
            return;
        link.setText(online ? "断开" : connecting ? "取消" : "连接");
        pwmControl.setEnabled(online && last != null && motionProfiles());
        pwmControl.setText("PWM " + activePwm() + "%");
        final boolean allowReverse = online && last != null && last.imuReady && reverseMotion();
        reverseHold.setEnabled(allowReverse);
        reverseDistance.setEnabled(allowReverse);
        peripheralControl.setEnabled(online && last != null && last.peripherals);
        info.setText((online ? "在线" : "离线") + "  ·  " + pilot.status + "  ·  " + grid.fix);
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
                text += "\n超声仅 5 cm 停车";
            } else if (last.peripherals && (last.servoMode != 0 || !last.sonarEnabled)) {
                text += "\n" + Frame.SERVO_MODES[last.servoMode] + (last.sonarEnabled ? " · 测距开启" : " · 测距关闭");
            }
        }
        if (log.diskError || log.dropped.get() > 0) text += "　日志缺口 "+log.dropped.get();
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
        mapWrites.execute(() -> saveMap(destination,x,y,heading,evidence));
    }
    static boolean saveMap(AtomicFile file,double x,double y,double heading,byte[] evidence) {
        FileOutputStream fos = null;
        try {
            fos = file.startWrite();
            DataOutputStream out = new DataOutputStream(fos);
            out.writeInt(Grid.N);
            out.writeDouble(x);
            out.writeDouble(y);
            out.writeDouble(heading);
            out.write(evidence);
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
        if (getPreferences(0).getBoolean("manual_map_active", false)) {
            try (InputStream in = manualFile.openRead()) {
                grid = ManualMap.parse(ManualMap.read(in));
                return;
            } catch (IOException | org.json.JSONException ignored) {
                getPreferences(0).edit().remove("manual_map_active").apply();
            }
        }
        loadMap(file, false);
    }

    static Grid readMap(AtomicFile source) throws IOException {
        try (DataInputStream in = new DataInputStream(source.openRead())) {
            if (in.readInt() != Grid.N) throw new IOException("Map grid size mismatch");
            Grid loaded = new Grid();
            loaded.x = in.readDouble();
            loaded.y = in.readDouble();
            loaded.heading = in.readDouble();
            in.readFully(loaded.evidence);
            return loaded;
        }
    }

    boolean loadMap(AtomicFile source, boolean vision) {
        try {
            Grid loaded = readMap(source);
            loaded.visionReference = vision;
            if (vision) loaded.fix = "视觉地图 · 里程定位";
            grid = loaded;
            getPreferences(0).edit().remove("manual_map_active").apply();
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
    protected void onPause() {
        disconnect("已停止控制");
        super.onPause();
    }
    protected void onDestroy() {
        smart.cancel();
        smart.network.shutdownNow();
        log.closing = true;
        worker.shutdownNow();
        super.onDestroy();
    }
}
