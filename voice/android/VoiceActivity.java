package org.embeddedcars.voice;

import android.Manifest;
import android.app.Activity;
import android.content.pm.PackageManager;
import android.media.AudioFormat;
import android.media.AudioRecord;
import android.media.MediaRecorder;
import android.net.ConnectivityManager;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.os.Bundle;
import android.view.MotionEvent;
import android.widget.*;
import java.io.*;
import java.net.*;
import java.util.concurrent.atomic.AtomicBoolean;

public final class VoiceActivity extends Activity {
    private TextView status;
    private Button connect, talk;
    private EditText host;
    private volatile Socket socket;
    private volatile boolean held;
    private final AtomicBoolean capture = new AtomicBoolean();
    private int session;

    @Override
    public void onCreate(Bundle state) {
        super.onCreate(state);
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        int pad = (int)(20 * getResources().getDisplayMetrics().density);
        box.setPadding(pad, pad, pad, pad);
        host = new EditText(this);
        host.setSingleLine();
        host.setText("192.168.4.1");
        host.setHint("ESP 地址");
        box.addView(host);
        connect = new Button(this);
        connect.setText("连接小车");
        box.addView(connect);
        talk = new Button(this);
        talk.setEnabled(false);
        talk.setText("按住说话，松开发送");
        box.addView(talk);
        Button stop = new Button(this);
        stop.setText("停车并断开");
        box.addView(stop);
        status = new TextView(this);
        status.setText("连接小车 Wi-Fi 后，点“连接小车”。");
        box.addView(status);
        setContentView(box);
        connect.setOnClickListener(v -> {
            if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) !=
                PackageManager.PERMISSION_GRANTED)
                requestPermissions(new String[] {Manifest.permission.RECORD_AUDIO}, 1);
            else
                open();
        });
        talk.setOnTouchListener((v, e) -> {
            switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                held = true;
                capture.set(true);
                return true;
            case MotionEvent.ACTION_UP:
                held = false;
                v.performClick();
                return true;
            case MotionEvent.ACTION_CANCEL:
                disconnect("录音已取消，小车连接已断开");
                return true;
            default:
                return true;
            }
        });
        stop.setOnClickListener(v -> disconnect("已断开，停止续约"));
    }
    @Override
    public void onRequestPermissionsResult(int request, String[] perms, int[] grant) {
        super.onRequestPermissionsResult(request, perms, grant);
        if (request == 1 && grant.length > 0 && grant[0] == PackageManager.PERMISSION_GRANTED)
            open();
        else
            status.setText("语音遥控需要麦克风权限");
    }
    private void disconnect(String message) {
        session++;
        held = false;
        capture.set(false);
        Socket s = socket;
        socket = null;
        if (s != null)
            try {
                s.close();
            } catch (IOException ignored) {
            }
        talk.setEnabled(false);
        connect.setEnabled(true);
        status.setText(message);
    }
    @Override
    public void onPause() {
        super.onPause();
        disconnect("连接已断开");
    }
    private void update(int id, String text, boolean ready) {
        runOnUiThread(() -> {
            if (session == id) {
                status.setText(text);
                talk.setEnabled(ready);
            }
        });
    }
    private Socket wifiSocket() throws IOException {
        ConnectivityManager cm = (ConnectivityManager)getSystemService(CONNECTIVITY_SERVICE);
        for (Network network : cm.getAllNetworks()) {
            NetworkCapabilities caps = cm.getNetworkCapabilities(network);
            if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI))
                return network.getSocketFactory().createSocket();
        }
        throw new IOException("请先连接小车 Wi-Fi");
    }
    private void open() {
        String address = host.getText().toString().trim();
        disconnect("连接中…");
        connect.setEnabled(false);
        int id = session;
        Socket s;
        try {
            s = wifiSocket();
        } catch (IOException e) {
            disconnect(e.getMessage());
            return;
        }
        socket = s;
        new Thread(() -> {
            try (Socket owned = s) {
                s.connect(new InetSocketAddress(address, 7070), 3000);
                s.setSoTimeout(2200);
                s.setTcpNoDelay(true);
                Wire wire = new Wire(s);
                wire.request("S");
                update(id, "已连接。按住按钮后说一条口令，每条最多 2 秒。", true);
                String motion = "S";
                while (!s.isClosed()) {
                    if (capture.getAndSet(false) && held) {
                        update(id, "正在接收语音…", true);
                        String result = record(wire);
                        String[] fields = result.split(" ", 3);
                        if (fields.length != 3 || !fields[0].equals("K") ||
                            !validMotion(fields[1], fields[2]))
                            throw new IOException("识别回包格式错误");
                        motion = fields[2];
                        String[] keys = {"UNKNOWN", "STRAIGHT", "LEFT90", "RIGHT90", "REVERSE", "STOP"};
                        String[] labels = {"未识别，已停车", "直行", "左转 90°",
                                           "右转 90°",       "倒车", "停车"};
                        update(id, labels[java.util.Arrays.asList(keys).indexOf(fields[1])], true);
                    } else if (!motion.equals("S")) {
                        int state = wire.request(motion);
                        if (state >= 2) {
                            motion = "S";
                            wire.request(motion);
                            update(id, state == 6 ? "动作完成" : "小车已停止，状态码 " + state, true);
                        }
                    }
                    // Wake promptly on press while keeping the car's 650 ms lease.
                    for (int i = 0; i < 12 && !capture.get() && !s.isClosed(); i++)
                        Thread.sleep(10);
                }
            } catch (Exception e) {
                runOnUiThread(() -> {
                    if (session == id)
                        disconnect("已断开：" + e.getMessage());
                });
            }
        }, "voice-radio").start();
    }
    private static boolean validMotion(String label, String m) {
        if (label.equals("UNKNOWN") || label.equals("STOP"))
            return m.equals("S");
        if (label.equals("STRAIGHT"))
            return m.equals("F 55 0");
        if (label.equals("REVERSE"))
            return m.equals("B 50 1");
        if (label.equals("LEFT90") || label.equals("RIGHT90"))
            return m.matches("A [1-9][0-9]{0,4} " + (label.equals("LEFT90") ? "90" : "-90") + " 60 0");
        return false;
    }
    private String record(Wire w) throws IOException {
        int channel = AudioFormat.CHANNEL_IN_MONO, format = AudioFormat.ENCODING_PCM_16BIT;
        int min = AudioRecord.getMinBufferSize(8000, channel, format);
        if (min < 0)
            throw new IOException("手机不支持 8 kHz 单声道录音");
        AudioRecord mic = new AudioRecord(MediaRecorder.AudioSource.VOICE_RECOGNITION, 8000, channel,
                                          format, Math.max(3200, min));
        try {
            if (mic.getState() != AudioRecord.STATE_INITIALIZED)
                throw new IOException("麦克风初始化失败");
            AudioRequest audio = new AudioRequest(w.out);
            mic.startRecording();
            if (mic.getRecordingState() != AudioRecord.RECORDSTATE_RECORDING)
                throw new IOException("录音启动失败");
            short[] pcm = new short[160];
            while (held && !w.s.isClosed()) {
                int n = mic.read(pcm, 0, pcm.length);
                if (n <= 0)
                    throw new IOException("录音读取失败");
                audio.write(pcm, n);
            }
            audio.finish();
            return w.read();
        } finally {
            mic.release();
        }
    }
    private static final class Wire {
        final Socket s;
        final OutputStream out;
        final BufferedInputStream in;
        int seq;
        Wire(Socket s) throws IOException {
            this.s = s;
            out = s.getOutputStream();
            in = new BufferedInputStream(s.getInputStream());
        }
        void line(String v) throws IOException { out.write((v + "\n").getBytes("US-ASCII")); }
        String read() throws IOException {
            StringBuilder b = new StringBuilder();
            for (int c; (c = in.read()) >= 0;) {
                if (c == 10)
                    return b.toString();
                if (c < 32 || c > 126 || b.length() >= 896)
                    throw new IOException("回包损坏");
                b.append((char)c);
            }
            throw new EOFException("小车断开连接");
        }
        int request(String motion) throws IOException {
            seq = (seq + 1) & 65535;
            line(seq + " U " + motion);
            String[] f = read().split(" ");
            if (f.length != 64 || !f[0].equals("T") || !f[1].equals(Integer.toString(seq)))
                throw new IOException("小车协议不匹配");
            return Integer.parseInt(f[2]);
        }
    }
}
