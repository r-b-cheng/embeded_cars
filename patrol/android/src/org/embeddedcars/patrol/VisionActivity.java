package org.embeddedcars.patrol;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.media.Image;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.AtomicFile;
import android.util.Log;
import android.view.MotionEvent;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import com.google.ar.core.Anchor;
import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Camera;
import com.google.ar.core.CameraIntrinsics;
import com.google.ar.core.Config;
import com.google.ar.core.Coordinates2d;
import com.google.ar.core.DepthPoint;
import com.google.ar.core.HitResult;
import com.google.ar.core.Plane;
import com.google.ar.core.Point;
import com.google.ar.core.Pose;
import com.google.ar.core.Session;
import com.google.ar.core.TrackingState;
import com.google.ar.core.exceptions.NotYetAvailableException;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.Arrays;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

public final class VisionActivity extends Activity {
    private static final String TAG = "PatrolVision";
    private static final int CAMERA_REQUEST = 1;
    private static final int ORIGIN_CELL = Grid.referenceCell(0, 0);
    private static final float[] START_PROBES = {0, 0, .055f, 0, -.055f, 0, 0, .055f, 0, -.055f};
    private static final int MAX_PROBES = 64 + START_PROBES.length / 2;
    private static final float[] TEXTURE_CORNERS = {0, 0, 1, 0, 0, 1};
    private static final float DIRECTION_MIN_M = .25f, ALIGNMENT_MIN_M = .50f;
    private static final long SCAN_MEMORY_LIMIT_KIB = 1024L * 1024L;
    private static final int EXTERNAL_TEXTURE = 0x8d65;
    private static final float[] SCREEN = {-1, -1, 1, -1, -1, 1, 1, 1};
    private final Scanner scanner = new Scanner();
    private final Handler ui = new Handler(Looper.getMainLooper());
    private long nextMemoryCheck;
    private final Runnable renderTick = new Runnable() {
        @Override public void run() {
            if (!running) return;
            long now = SystemClock.elapsedRealtime();
            if (now >= nextMemoryCheck) {
                nextMemoryCheck = now + 1500;
                long memory = residentMemoryKiB();
                if (memory >= SCAN_MEMORY_LIMIT_KIB) {
                    Log.w(TAG, "Pausing AR camera at RSS " + memory + " KiB");
                    holdCamera("相机内存增长过快，已暂停。可保存已扫地图或重启相机。");
                    return;
                }
            }
            preview.requestRender();
            ui.postDelayed(this, 66);
        }
    };
    private GLSurfaceView preview;
    private MarkOverlay marks;
    private TextView status;
    private Button save, cameraHeading, reset;
    private MapView map;
    private Session session;
    private boolean installRequested, permissionRequested, closing, held;
    private volatile boolean running;
    private byte[] candidate, baseMap;
    private int scanGeneration;
    private String diagnostics;

    static final String BASE_MAP = "org.embeddedcars.patrol.VISION_BASE";
    static final String MAP_RESULT = "org.embeddedcars.patrol.VISION_MAP";

    enum SavedMap {
        PARTIAL("部分视觉地图", "vision-draft-v1"),
        BACKUP("备份视觉地图", "vision-backup-v1"),
        COMPLETE("已保存的视觉地图", "vision-grid-v1"),
        UPDATED("补扫后的地图", "vision-revised-v1");

        final String title;
        private final String filename;

        SavedMap(String title, String filename) {
            this.title = title;
            this.filename = filename;
        }

        AtomicFile file(Context context) {
            return new AtomicFile(new File(context.getFilesDir(), filename));
        }
    }

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        baseMap = getIntent().getByteArrayExtra(BASE_MAP);
        if (baseMap != null && baseMap.length != Grid.REFERENCE_N * Grid.REFERENCE_N) {
            finish();
            return;
        }
        scanner.grid = new VisionGrid(baseMap);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        LinearLayout page = new LinearLayout(this);
        page.setOrientation(LinearLayout.VERTICAL);
        page.setOnApplyWindowInsetsListener((view, insets) -> {
            page.setPadding(insets.getSystemWindowInsetLeft(), insets.getSystemWindowInsetTop(),
                insets.getSystemWindowInsetRight(), insets.getSystemWindowInsetBottom());
            return insets;
        });
        status = new TextView(this);
        status.setPadding(12, 10, 12, 10);
        status.setTextSize(14);
        status.setMinLines(3);
        status.setText("正在初始化 ARCore");
        page.addView(status);
        preview = new GLSurfaceView(this);
        preview.setEGLContextClientVersion(2);
        preview.setPreserveEGLContextOnPause(true);
        preview.setRenderer(scanner);
        preview.setRenderMode(GLSurfaceView.RENDERMODE_WHEN_DIRTY);
        preview.setOnTouchListener((view, event) -> {
            if (event.getActionMasked() == MotionEvent.ACTION_UP && running) {
                float x = event.getX(), y = event.getY();
                preview.queueEvent(() -> scanner.tap = new float[]{x, y});
                view.performClick();
            }
            return true;
        });
        preview.setContentDescription("视觉建图相机预览，点按地面选择车辆起点和前进方向");
        FrameLayout cameraView = new FrameLayout(this);
        cameraView.addView(preview);
        marks = new MarkOverlay();
        cameraView.addView(marks);
        page.addView(cameraView, new LinearLayout.LayoutParams(-1, 0, 3));
        map = new MapView(this);
        map.grid = Grid.referenceGrid();
        map.grid.visionReference = true;
        map.showOrigin = baseMap != null;
        map.pilot = new Pilot();
        map.zoom = 1.6f;
        map.setContentDescription("视觉网格预览，白格为已确认地面，浅黄格为预览，深色为障碍");
        page.addView(map, new LinearLayout.LayoutParams(-1, 0, 1));
        LinearLayout actions = new LinearLayout(this);
        reset = new Button(this);
        reset.setText("重选起点");
        reset.setOnClickListener(view -> {
            if (running) {
                int generation = ++scanGeneration;
                preview.queueEvent(() -> scanner.reset(generation));
                marks.show(false, null, null, false);
                map.showOrigin = baseMap != null;
                cameraHeading.setVisibility(View.GONE);
                diagnostics = null;
                update(baseMap == null ? "慢慢横移手机，在画面里点空地标记起点"
                    : "请重新点旧图起点，然后点原车头方向的地面", null);
            } else if (!closing) {
                held = false;
                reset.setText("重选起点");
                resumeCamera();
            }
        });
        actions.addView(reset, new LinearLayout.LayoutParams(0, -2, 1));
        cameraHeading = new Button(this);
        cameraHeading.setText("用画面朝向");
        cameraHeading.setTextSize(13);
        cameraHeading.setSingleLine(true);
        cameraHeading.setVisibility(View.GONE);
        cameraHeading.setOnClickListener(view -> preview.queueEvent(() -> scanner.useCameraHeading = true));
        actions.addView(cameraHeading, new LinearLayout.LayoutParams(0, -2, 1));
        save = new Button(this);
        save.setText("保存地图");
        save.setOnClickListener(view -> {
            if (candidate == null) {
                String title = baseMap == null ? "还没有可保存的地图格" : "还没有可保存的补扫变化";
                new AlertDialog.Builder(this).setTitle(title)
                    .setMessage(status.getText()).setPositiveButton("继续扫描", null).show();
                return;
            }
            SavedMap target = baseMap != null ? SavedMap.UPDATED
                : canNavigate(candidate) ? SavedMap.COMPLETE : SavedMap.PARTIAL;
            if (!preserveDraft(target) || !MainActivity.saveMap(target.file(this), 0, 0, 0, candidate)) {
                new AlertDialog.Builder(this).setMessage("地图保存失败，请重试")
                    .setPositiveButton("确定", null).show();
                return;
            }
            setResult(RESULT_OK, new Intent().putExtra(MAP_RESULT, target.name()));
            finish();
        });
        actions.addView(save, new LinearLayout.LayoutParams(0, -2, 2));
        page.addView(actions);
        setContentView(page);
        if (baseMap != null) update("已载入旧图。请点同一个地面起点和原来的车头方向。", null);
    }

    private boolean preserveDraft(SavedMap target) {
        if (target != SavedMap.PARTIAL) return true;
        AtomicFile backup = SavedMap.BACKUP.file(this), draft = SavedMap.PARTIAL.file(this);
        if (backup.getBaseFile().exists() || !draft.getBaseFile().exists()) return true;
        try {
            Grid previous = MainActivity.readMap(draft);
            return MainActivity.saveMap(backup, previous.x, previous.y, previous.heading, previous.evidence);
        } catch (java.io.IOException e) {
            Log.w(TAG, "Unable to back up the previous draft", e);
            return false;
        }
    }

    @Override protected void onResume() {
        super.onResume();
        if (!held) resumeCamera();
    }

    private void resumeCamera() {
        if (running || closing || held) return;
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            status.setText("视觉建图需要相机权限");
            if (!permissionRequested) {
                permissionRequested = true;
                requestPermissions(new String[]{Manifest.permission.CAMERA}, CAMERA_REQUEST);
            }
            return;
        }
        try {
            if (session == null) {
                ArCoreApk.InstallStatus install = ArCoreApk.getInstance().requestInstall(this, !installRequested);
                if (install == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                    installRequested = true;
                    status.setText("正在等待 Google Play Services for AR 安装或更新");
                    return;
                }
                Session opened = new Session(this);
                boolean supported = opened.isDepthModeSupported(Config.DepthMode.AUTOMATIC);
                if (!supported) {
                    opened.close();
                    status.setText("这部手机的 ARCore 会话不支持深度建图");
                    return;
                }
                Config config = new Config(opened);
                config.setDepthMode(Config.DepthMode.DISABLED);
                config.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE);
                config.setPlaneFindingMode(Config.PlaneFindingMode.HORIZONTAL);
                try {
                    opened.configure(config);
                } catch (RuntimeException e) {
                    opened.close();
                    throw e;
                }
                session = opened;
                scanner.depthEnabled = false;
                scanner.updateTexture = scanner.updateGeometry = true;
                Log.i(TAG, "ARCore session started for ground selection");
            }
            scanner.rotation = getWindowManager().getDefaultDisplay().getRotation();
            session.resume();
            running = true;
            preview.onResume();
            nextMemoryCheck = SystemClock.elapsedRealtime() + 2000;
            ui.post(renderTick);
        } catch (Exception e) {
            showError(e);
        }
    }

    @Override public void onRequestPermissionsResult(int request, String[] names, int[] results) {
        super.onRequestPermissionsResult(request, names, results);
        if (request == CAMERA_REQUEST && results.length > 0 && results[0] == PackageManager.PERMISSION_GRANTED)
            resumeCamera();
        else if (request == CAMERA_REQUEST)
            status.setText("请在系统设置中授权相机，然后重新打开视觉建图");
    }

    static String lastScan(Context context) {
        return context.getSharedPreferences("vision-diagnostics", MODE_PRIVATE).getString("last", null);
    }

    private void pauseCamera() {
        if (!running) return;
        running = false;
        ui.removeCallbacks(renderTick);
        preview.onPause();
        session.pause();
    }

    private void rememberDiagnostics() {
        if (diagnostics != null)
            getSharedPreferences("vision-diagnostics", MODE_PRIVATE).edit().putString("last", diagnostics).apply();
    }

    @Override protected void onPause() {
        pauseCamera();
        rememberDiagnostics();
        super.onPause();
    }

    @Override protected void onDestroy() {
        if (session != null) {
            Session closingSession = session;
            new Thread(closingSession::close, "patrol-ar-close").start();
        }
        super.onDestroy();
    }

    private static long residentMemoryKiB() {
        try (BufferedReader in = new BufferedReader(new FileReader("/proc/self/status"))) {
            String line;
            while ((line = in.readLine()) != null)
                if (line.startsWith("VmRSS:")) return Long.parseLong(new java.util.StringTokenizer(line.substring(6)).nextToken());
        } catch (IOException | NumberFormatException ignored) {
            // Collection can be restricted on some Android builds.
        }
        return 0;
    }

    private void holdCamera(String message) {
        pauseCamera();
        held = true;
        byte[] current = candidate;
        if (session != null) {
            Session opened = session;
            session = null;
            ++scanGeneration;
            scanner.start = null;
            scanner.reset(scanGeneration);
            closing = true;
            reset.setEnabled(false);
            new Thread(() -> {
                try {
                    opened.close();
                } finally {
                    runOnUiThread(() -> {
                        closing = false;
                        if (!isDestroyed()) reset.setEnabled(true);
                    });
                }
            }, "patrol-ar-close").start();
        }
        marks.show(false, null, null, false);
        cameraHeading.setVisibility(View.GONE);
        reset.setText("重启相机");
        if (diagnostics != null) diagnostics += "\n" + message;
        rememberDiagnostics();
        update(message, current);
    }

    private void showError(Exception e) {
        Log.e(TAG, "ARCore camera error", e);
        holdCamera("相机建图暂停 · " + e.getClass().getSimpleName());
    }

    private void update(String message, byte[] cells) {
        if (!message.contentEquals(status.getText())) status.setText(message);
        candidate = null;
        if (baseMap != null) {
            if (cells != null && !Arrays.equals(cells, baseMap)) candidate = cells;
            save.setText("保存补扫结果");
        } else {
            if (cells != null) for (byte cell : cells) {
                if (cell == 0) continue;
                candidate = cells;
                break;
            }
            save.setText(candidate == null ? "保存地图"
                : canNavigate(candidate) ? "保存并使用地图" : "保存部分地图");
        }
        byte[] shown = cells == null ? baseMap : cells;
        if (shown != null) System.arraycopy(shown, 0, map.grid.evidence, 0, shown.length);
        else Arrays.fill(map.grid.evidence, (byte)0);
        map.invalidate();
    }

    private static boolean canNavigate(byte[] cells) {
        return cells != null && Grid.visualStartReady(cells, Grid.referenceCell(0, 0),Grid.REFERENCE_N);
    }

    private final class MarkOverlay extends View {
        private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
        private final float scale = getResources().getDisplayMetrics().density;
        private boolean available, hasForward;
        private float[] origin, forward;

        MarkOverlay() {
            super(VisionActivity.this);
        }

        void show(boolean available, float[] origin, float[] forward, boolean hasForward) {
            this.available = available;
            this.hasForward = hasForward;
            this.origin = origin;
            this.forward = forward;
            invalidate();
        }

        @Override protected void onDraw(Canvas canvas) {
            if (origin != null) drawMark(canvas, origin, "起点");
            if (forward != null) drawMark(canvas, forward, "前方");
            if (hasForward) return;
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(2 * scale);
            paint.setColor(available ? 0xff56f1ab : 0xdfffffff);
            canvas.drawCircle(getWidth() * .5f, getHeight() * .5f, 10 * scale, paint);
        }

        private void drawMark(Canvas canvas, float[] point, String label) {
            paint.setStyle(Paint.Style.FILL);
            paint.setColor(0xff056754);
            canvas.drawCircle(point[0], point[1], 7 * scale, paint);
            paint.setColor(-1);
            paint.setTextSize(14 * scale);
            paint.setShadowLayer(3 * scale, 0, 0, 0xff102d2a);
            canvas.drawText(label, point[0] + 10 * scale, point[1] + 5 * scale, paint);
            paint.clearShadowLayer();
        }
    }

    private static FloatBuffer buffer() {
        return ByteBuffer.allocateDirect(32).order(ByteOrder.nativeOrder()).asFloatBuffer();
    }

    private static int shader(int type, String source) {
        int id = GLES20.glCreateShader(type);
        GLES20.glShaderSource(id, source);
        GLES20.glCompileShader(id);
        return id;
    }

    private final class Scanner implements GLSurfaceView.Renderer {
        private final FloatBuffer positions = buffer(), texcoords = buffer();
        private final float[] uv = new float[8], cameraPoint = new float[3], worldPoint = new float[3];
        private final float[] view = new float[16], projection = new float[16], viewProjection = new float[16];
        private final float[] vertex = new float[4], projected = new float[4];
        private final float[] textureRays = new float[6];
        private static final int RAW_SAMPLE_LIMIT = 30000;
        private final float[] rawX = new float[RAW_SAMPLE_LIMIT], rawY = new float[RAW_SAMPLE_LIMIT],
            rawZ = new float[RAW_SAMPLE_LIMIT];
        private final byte[] rawConfidence = new byte[RAW_SAMPLE_LIMIT];
        private final float[] probeView = new float[MAX_PROBES * 2], probeTexture = new float[MAX_PROBES * 2];
        private final float[] probeX = new float[MAX_PROBES], probeY = new float[MAX_PROBES], probeZ = new float[MAX_PROBES];
        private final boolean[] probeDepthHit = new boolean[MAX_PROBES], probeOriginFeature = new boolean[MAX_PROBES];
        private final int[] expectedDepth = new int[MAX_PROBES];
        private final int[][] matchedExpected = new int[DepthAlignment.LAYOUTS][MAX_PROBES];
        private final int[][] measuredDepth = new int[DepthAlignment.LAYOUTS][MAX_PROBES];
        private final byte[][] measuredConfidence = new byte[DepthAlignment.LAYOUTS][MAX_PROBES];
        private final float[][] matchedVertical = new float[DepthAlignment.LAYOUTS][MAX_PROBES];
        private DepthAlignment alignment = new DepthAlignment();
        private int planeHits, planeDepthHits, rejectedDepthFrames, directionCm, centreCm;
        private int referencePairs, projectionErrorMm;
        private boolean physicalIntrinsics, originVisible;
        private int originVisibleFrames, originObservations, originDepthHits;
        private int originDepthMissing, originDepthDisagreed, originForeground;
        private int originRawMissing, originRawDisagreed, originLowConfidence, originRayMismatch;
        private int originRawHits, originFeatureHits, originClosestExpected, originClosestMeasured;
        private int originClosestResidual = Integer.MAX_VALUE;
        private boolean depthEnabled;
        private boolean depthMisaligned;
        private VisionGrid grid;
        private Anchor start;
        private float[] forwardOffset;
        private int generation;
        private boolean previousBasis;
        private long nextSample, nextStatus, nextMarks, depthTimestamp = -1, mappedRawTimestamp = -1;
        private static final int POSE_HISTORY = 16;
        private final long[] poseTimestamps = new long[POSE_HISTORY];
        private final Pose[] framePoses = new Pose[POSE_HISTORY];
        private int poseCursor;
        private int depthFrames, rawPoints, usablePoints;
        private int alignedFrames, rawFramesMapped, groundSamples, aboveFloor, belowFloor;
        private int previewFrames, previewGroundSamples, previewWithoutPose;
        private boolean markedOrigin, markedDirection;
        private Pose lastLowConfidenceView, lastPreviewView;
        private long previewTimestamp = -1, nextDiagnosticsSave;
        private boolean useCameraHeading;
        private int texture, width, height, program, position, texcoord;
        private boolean updateTexture, updateGeometry, failed;
        private volatile int rotation;
        private float[] tap;
        private String notice;
        private long noticeUntil;
        private TrackingState previousTracking;

        @Override public void onSurfaceCreated(GL10 gl, EGLConfig config) {
            positions.put(SCREEN).position(0);
            int[] ids = new int[1];
            GLES20.glGenTextures(1, ids, 0);
            texture = ids[0];
            GLES20.glBindTexture(EXTERNAL_TEXTURE, texture);
            GLES20.glTexParameteri(EXTERNAL_TEXTURE, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(EXTERNAL_TEXTURE, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
            GLES20.glTexParameteri(EXTERNAL_TEXTURE, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
            GLES20.glTexParameteri(EXTERNAL_TEXTURE, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
            int vertex = shader(GLES20.GL_VERTEX_SHADER,
                "attribute vec2 p; attribute vec2 uv; varying vec2 v;"
                + "void main(){ gl_Position=vec4(p,0.0,1.0); v=uv; }");
            int fragment = shader(GLES20.GL_FRAGMENT_SHADER,
                "#extension GL_OES_EGL_image_external : require\n"
                + "precision mediump float; varying vec2 v; uniform samplerExternalOES image;"
                + "void main(){ gl_FragColor=texture2D(image,v); }");
            program = GLES20.glCreateProgram();
            GLES20.glAttachShader(program, vertex);
            GLES20.glAttachShader(program, fragment);
            GLES20.glLinkProgram(program);
            GLES20.glDeleteShader(vertex);
            GLES20.glDeleteShader(fragment);
            position = GLES20.glGetAttribLocation(program, "p");
            texcoord = GLES20.glGetAttribLocation(program, "uv");
            updateTexture = true;
            updateGeometry = true;
        }

        @Override public void onSurfaceChanged(GL10 gl, int w, int h) {
            width = w;
            height = h;
            GLES20.glViewport(0, 0, w, h);
            updateGeometry = true;
        }

        @Override public void onDrawFrame(GL10 gl) {
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
            if (!running || failed || width <= 0 || height <= 0) return;
            try {
                drawFrame();
            } catch (Exception e) {
                failed = true;
                runOnUiThread(() -> showError(e));
            }
        }

        private void drawFrame() throws Exception {
            if (updateTexture) {
                session.setCameraTextureName(texture);
                updateTexture = false;
            }
            if (updateGeometry) session.setDisplayGeometry(rotation, width, height);
            com.google.ar.core.Frame frame = session.update();
            if (frame.getTimestamp() == 0) return;
            if (updateGeometry || frame.hasDisplayGeometryChanged()) {
                frame.transformCoordinates2d(Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES,
                    SCREEN, Coordinates2d.TEXTURE_NORMALIZED, uv);
                texcoords.position(0);
                texcoords.put(uv).position(0);
                updateGeometry = false;
            }
            GLES20.glUseProgram(program);
            GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
            GLES20.glBindTexture(EXTERNAL_TEXTURE, texture);
            GLES20.glEnableVertexAttribArray(position);
            GLES20.glEnableVertexAttribArray(texcoord);
            GLES20.glVertexAttribPointer(position, 2, GLES20.GL_FLOAT, false, 0, positions);
            GLES20.glVertexAttribPointer(texcoord, 2, GLES20.GL_FLOAT, false, 0, texcoords);
            GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
            GLES20.glDisableVertexAttribArray(position);
            GLES20.glDisableVertexAttribArray(texcoord);

            Camera camera = frame.getCamera();
            TrackingState tracking = camera.getTrackingState();
            if (tracking == TrackingState.TRACKING && frame.getTimestamp() != poseTimestamps[poseCursor]) {
                poseCursor = (poseCursor + 1) % POSE_HISTORY;
                poseTimestamps[poseCursor] = frame.getTimestamp();
                framePoses[poseCursor] = camera.getDisplayOrientedPose();
            }
            if (tracking != previousTracking) {
                if (tracking != TrackingState.TRACKING) {
                    Arrays.fill(poseTimestamps, 0);
                    Arrays.fill(framePoses, null);
                }
                Log.i(TAG, "Tracking " + tracking + " (" + camera.getTrackingFailureReason() + ")");
                previousTracking = tracking;
            }
            long now = SystemClock.elapsedRealtime();
            if (tracking == TrackingState.TRACKING && tap != null && forwardOffset == null) {
                mark(frame, camera, now);
                nextMarks = nextStatus = 0;
            }
            tap = null;
            if (useCameraHeading) {
                useCameraHeading = false;
                if (tracking == TrackingState.TRACKING && start != null && forwardOffset == null
                    && start.getTrackingState() == TrackingState.TRACKING) {
                    Pose display = camera.getDisplayOrientedPose();
                    float[] axis = display.getZAxis();
                    float sign = -1;
                    double length = Math.hypot(axis[0], axis[2]);
                    if (length < .35) {
                        axis = display.getYAxis();
                        sign = 1;
                        length = Math.hypot(axis[0], axis[2]);
                    }
                    if (length >= .25) {
                        Pose origin = start.getPose();
                        setForward((float)(origin.tx() + sign * axis[0] / length),
                            (float)(origin.tz() + sign * axis[2] / length));
                    }
                    nextMarks = nextStatus = 0;
                }
            }
            VisionGrid.Basis basis = tracking == TrackingState.TRACKING ? basis() : null;
            if ((basis != null) != previousBasis) {
                previousBasis = basis != null;
                Log.i(TAG, previousBasis ? "Map anchor tracking" : "Map anchor tracking paused");
                nextStatus = 0;
                lastLowConfidenceView = lastPreviewView = null;
                planeHits = 0;
            }
            if (depthEnabled != (forwardOffset != null)) {
                setDepthEnabled(forwardOffset != null);
                return;
            }
            if (depthEnabled && tracking == TrackingState.TRACKING && now >= nextSample) {
                nextSample = now + 300;
                sample(frame, camera, basis);
            }
            if (now >= nextMarks) {
                nextMarks = now + 120;
                showMarks(frame, camera, tracking == TrackingState.TRACKING);
            }
            if (now >= nextStatus) {
                nextStatus = now + 650;
                publish(camera, basis != null, now);
            }
        }

        private void setDepthEnabled(boolean enabled) {
            Config config = session.getConfig();
            config.setDepthMode(enabled ? Config.DepthMode.AUTOMATIC : Config.DepthMode.DISABLED);
            session.configure(config);
            depthEnabled = enabled;
            Log.i(TAG, enabled ? "Direction set; depth capture enabled" : "Depth capture paused for ground selection");
        }

        private HitResult groundHit(com.google.ar.core.Frame frame, Pose cameraPose, float x, float y) {
            HitResult floor = null;
            for (HitResult hit : frame.hitTest(x, y)) {
                Pose point = hit.getHitPose();
                if (cameraPose.ty() - point.ty() < .30f) continue;
                if (start != null && Math.abs(point.ty() - start.getPose().ty()) > .08f) continue;
                if (hit.getTrackable().getTrackingState() != TrackingState.TRACKING) continue;
                if (hit.getTrackable() instanceof Plane) {
                    Plane plane = (Plane)hit.getTrackable();
                    if (plane.getType() == Plane.Type.HORIZONTAL_UPWARD_FACING
                        && (plane.isPoseInPolygon(point) || nearPlaneEdge(plane, point)))
                        return hit;
                } else if (floor == null && hit.getTrackable() instanceof DepthPoint) {
                    floor = hit;
                }
            }
            if (floor == null) return null;
            // The depth hit provides positions even if ARCore has yet to create a plane.
            // Check the nearby surface in both screen directions before using it as ground.
            float offset = Math.min(width, height) * .035f;
            float sideX = x + (x + offset < width ? offset : -offset);
            float sideY = y + (y + offset < height ? offset : -offset);
            Pose centre = floor.getHitPose(), horizontal = depthHit(frame, sideX, y), vertical = depthHit(frame, x, sideY);
            return horizontalPatch(centre, horizontal, vertical) ? floor : null;
        }

        private boolean nearPlaneEdge(Plane plane, Pose hit) {
            float[] local = plane.getCenterPose().inverse().transformPoint(hit.getTranslation());
            FloatBuffer polygon = plane.getPolygon();
            int size = polygon.limit();
            if (size < 6) return false;
            for (int a = size - 2, b = 0; b < size; a = b, b += 2) {
                float x = polygon.get(a), z = polygon.get(a + 1);
                float dx = polygon.get(b) - x, dz = polygon.get(b + 1) - z;
                float length = dx * dx + dz * dz;
                if (length == 0) continue;
                float along = Math.max(0, Math.min(1, ((local[0] - x) * dx + (local[2] - z) * dz) / length));
                if (Math.hypot(local[0] - x - along * dx, local[2] - z - along * dz) <= .08) return true;
            }
            return false;
        }

        private Pose groundDirection(Camera camera, float x, float y) {
            if (start == null || start.getTrackingState() != TrackingState.TRACKING) return null;
            camera.getProjectionMatrix(projection, 0, .05f, 10f);
            Pose eye = camera.getDisplayOrientedPose();
            float[] ray = {(2 * x / width - 1 + projection[8]) / projection[0],
                (1 - 2 * y / height + projection[9]) / projection[5], -1};
            float[] rotated = eye.rotateVector(ray);
            if (rotated[1] >= -.15f) return null;
            float depth = (start.getPose().ty() - eye.ty()) / rotated[1];
            if (depth < .25f || depth > 3f) return null;
            return Pose.makeTranslation(eye.tx() + rotated[0] * depth, start.getPose().ty(),
                eye.tz() + rotated[2] * depth);
        }

        private Pose depthHit(com.google.ar.core.Frame frame, float x, float y) {
            for (HitResult hit : frame.hitTest(x, y))
                if (hit.getTrackable() instanceof DepthPoint
                    && hit.getTrackable().getTrackingState() == TrackingState.TRACKING) return hit.getHitPose();
            return null;
        }

        private boolean horizontalPatch(Pose centre, Pose side, Pose other) {
            if (side == null || other == null) return false;
            float ax = side.tx() - centre.tx(), az = side.tz() - centre.tz();
            float bx = other.tx() - centre.tx(), bz = other.tz() - centre.tz();
            return Math.abs(side.ty() - centre.ty()) < .025f && Math.abs(other.ty() - centre.ty()) < .025f
                && Math.abs(ax * bz - az * bx) > .0003f;
        }

        private float directionDistance(Pose destination) {
            Pose origin = start.getPose();
            return (float)Math.hypot(destination.tx() - origin.tx(), destination.tz() - origin.tz());
        }

        private boolean farEnough(Pose destination) {
            return directionDistance(destination) >= (baseMap == null ? DIRECTION_MIN_M : ALIGNMENT_MIN_M);
        }

        private void mark(com.google.ar.core.Frame frame, Camera camera, long now) {
            if (start == null) {
                HitResult hit = groundHit(frame, camera.getPose(), tap[0], tap[1]);
                if (hit == null) {
                    notice = "此处未确认地面。斜向地砖缝，缓慢横移后再点空地。";
                } else {
                    start = session.createAnchor(Pose.makeTranslation(hit.getHitPose().getTranslation()));
                    markedOrigin = true;
                    Log.i(TAG, "Ground origin selected using " + hit.getTrackable().getClass().getSimpleName());
                    notice = null;
                }
            } else {
                Pose ahead = groundDirection(camera, tap[0], tap[1]);
                if (start.getTrackingState() == TrackingState.TRACKING && (ahead == null || !farEnough(ahead))) {
                    HitResult hit = groundHit(frame, camera.getPose(), tap[0], tap[1]);
                    if (hit != null && farEnough(hit.getHitPose())) ahead = hit.getHitPose();
                }
                if (ahead == null) notice = "将镜头斜向同一块地面，再点前方。";
                else if (farEnough(ahead)) setForward(ahead.tx(), ahead.tz());
                else notice = "选点离起点约 " + Math.round(directionDistance(ahead) * 100)
                    + " cm。请点更远的地砖缝。";
            }
            noticeUntil = now + 3500;
        }

        private void setForward(float x, float z) {
            Pose origin = start.getPose();
            forwardOffset = origin.inverse().transformPoint(new float[]{x, origin.ty(), z});
            directionCm = Math.round((float)Math.hypot(x - origin.tx(), z - origin.tz()) * 100);
            markedDirection = true;
            notice = null;
            Log.i(TAG, "Ground heading selected");
        }

        private void showMarks(com.google.ar.core.Frame frame, Camera camera, boolean tracking) {
            boolean available = false;
            centreCm = 0;
            if (tracking && forwardOffset == null) {
                if (start == null) available = groundHit(frame, camera.getPose(), width * .5f, height * .5f) != null;
                else {
                    Pose centre = groundDirection(camera, width * .5f, height * .5f);
                    if (centre != null) {
                        centreCm = Math.round(directionDistance(centre) * 100);
                        available = farEnough(centre);
                    }
                }
            }
            float[] origin = null, ahead = null;
            boolean hasForward = forwardOffset != null;
            if (tracking && start != null && start.getTrackingState() == TrackingState.TRACKING) {
                camera.getViewMatrix(view, 0);
                camera.getProjectionMatrix(projection, 0, .05f, 10f);
                Matrix.multiplyMM(viewProjection, 0, projection, 0, view, 0);
                Pose originPose = start.getPose();
                origin = project(originPose.getTranslation());
                if (hasForward) ahead = project(originPose.transformPoint(forwardOffset));
            }
            float[] originMark = origin, forwardMark = ahead;
            boolean reticleAvailable = available;
            int scan = generation;
            runOnUiThread(() -> {
                if (running && scan == scanGeneration) marks.show(reticleAvailable, originMark, forwardMark, hasForward);
            });
        }

        private float[] project(float[] point) {
            vertex[0] = point[0];
            vertex[1] = point[1];
            vertex[2] = point[2];
            vertex[3] = 1;
            Matrix.multiplyMV(projected, 0, viewProjection, 0, vertex, 0);
            if (projected[3] <= 0) return null;
            return new float[]{(1 + projected[0] / projected[3]) * width * .5f,
                (1 - projected[1] / projected[3]) * height * .5f};
        }

        private VisionGrid.Basis basis() {
            if (start == null || forwardOffset == null || start.getTrackingState() != TrackingState.TRACKING) return null;
            Pose origin = start.getPose();
            float[] ahead = origin.transformPoint(forwardOffset);
            if (Math.hypot(ahead[0] - origin.tx(), ahead[2] - origin.tz()) < .20) return null;
            return new VisionGrid.Basis(origin.tx(), origin.ty(), origin.tz(), ahead[0], ahead[2]);
        }

        private void sample(com.google.ar.core.Frame frame, Camera camera, VisionGrid.Basis basis) {
            if (basis != null) {
                ++alignedFrames;
                frame.transformCoordinates2d(Coordinates2d.TEXTURE_NORMALIZED, TEXTURE_CORNERS,
                    Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, textureRays);
                camera.getProjectionMatrix(projection, 0, .05f, 10f);
            }
            sampleRaw(frame, camera, basis);
            if (basis != null) {
                samplePreview(frame, camera, basis);
                Pose pose = camera.getPose();
                grid.finishFrame(basis.forward(pose.tx(), pose.tz()), basis.left(pose.tx(), pose.tz()));
            }
        }

        private void findPlaneProbes(com.google.ar.core.Frame frame, Camera camera, VisionGrid.Basis basis) {
            Pose inverse = camera.getPose().inverse();
            camera.getViewMatrix(view, 0);
            camera.getProjectionMatrix(projection, 0, .05f, 10f);
            Matrix.multiplyMM(viewProjection, 0, projection, 0, view, 0);
            planeHits = 0;
            originVisible = false;
            for (int i = 0; i < START_PROBES.length; i += 2) {
                float forward = START_PROBES[i], left = START_PROBES[i + 1];
                float[] ground = {
                    basis.x + forward * basis.forwardX + left * basis.forwardZ, basis.y,
                    basis.z + forward * basis.forwardZ - left * basis.forwardX
                };
                float[] screen = project(ground);
                if (screen == null || screen[0] < 1 || screen[0] >= width - 1
                    || screen[1] < 1 || screen[1] >= height - 1) continue;
                originVisible = true;
                addPlaneProbe(frame, inverse, basis, screen[0], screen[1], ground);
            }
            if (originVisible) ++originVisibleFrames;
            for (int row = 1; row < 9; ++row)
                for (int col = 1; col < 9; ++col)
                    addPlaneProbe(frame, inverse, basis, width * col / 9f, height * row / 9f, null);
            if (planeHits > 0)
                frame.transformCoordinates2d(Coordinates2d.VIEW, probeView, Coordinates2d.TEXTURE_NORMALIZED, probeTexture);
        }

        private void addPlaneProbe(com.google.ar.core.Frame frame, Pose inverse, VisionGrid.Basis basis,
            float x, float y, float[] target) {
            HitResult ground = null, surface = null, feature = null;
            for (HitResult hit : frame.hitTest(x, y)) {
                if (hit.getTrackable().getTrackingState() != TrackingState.TRACKING) continue;
                if (surface == null && hit.getTrackable() instanceof DepthPoint) surface = hit;
                if (target != null && feature == null && hit.getTrackable() instanceof Point) {
                    Point candidate = (Point)hit.getTrackable();
                    Pose featurePose = hit.getHitPose();
                    if (candidate.getOrientationMode() == Point.OrientationMode.ESTIMATED_SURFACE_NORMAL
                        && featurePose.getYAxis()[1] >= .90f
                        && basis.cell(featurePose.tx(), featurePose.tz()) == ORIGIN_CELL) feature = hit;
                }
                if (ground == null && hit.getTrackable() instanceof Plane) {
                    Plane plane = (Plane)hit.getTrackable();
                    Pose location = hit.getHitPose();
                    if (plane.getType() != Plane.Type.HORIZONTAL_UPWARD_FACING
                        || Math.abs(location.ty() - basis.y) > .04f || !plane.isPoseInPolygon(location)) continue;
                    ground = hit;
                }
                if (ground != null && surface != null && (target == null || feature != null)) break;
            }
            float[] point = ground != null ? ground.getHitPose().getTranslation() : target;
            if (point == null) return;
            int cell = basis.cell(point[0], point[2]);
            if (target != null && cell != ORIGIN_CELL) return;
            boolean corroborated = false;
            if (surface != null) {
                Pose measured = surface.getHitPose();
                if (ground != null && surface.getDistance() < ground.getDistance() - .07f) {
                    if (cell == ORIGIN_CELL) ++originForeground;
                    return;
                }
                corroborated = Math.abs(measured.ty() - point[1]) <= .04f
                    && Math.hypot(measured.tx() - point[0], measured.tz() - point[2]) <= .07f
                    && (cell != ORIGIN_CELL || basis.cell(measured.tx(), measured.tz()) == ORIGIN_CELL);
            }
            // An origin probe outside the detected plane can only contribute when its
            // current depth hit agrees with the explicitly placed ground anchor.
            if (ground == null && !corroborated) return;
            int depth = Math.round(-1000 * inverse.transformPoint(point)[2]);
            if (depth < 350 || depth > 3000) return;
            boolean featureAgrees = false;
            if (cell == ORIGIN_CELL) {
                if (surface == null) ++originDepthMissing;
                else if (!corroborated) ++originDepthDisagreed;
                if (feature != null && ground != null && (surface == null || corroborated)) {
                    Pose measured = feature.getHitPose();
                    featureAgrees = Math.abs(measured.ty() - point[1]) <= .025f
                        && Math.hypot(measured.tx() - point[0], measured.tz() - point[2]) <= .065f
                        && Math.abs(feature.getDistance() - ground.getDistance()) <= .06f;
                }
            }
            int i = planeHits++;
            probeView[2 * i] = x;
            probeView[2 * i + 1] = y;
            probeX[i] = point[0];
            probeY[i] = point[1];
            probeZ[i] = point[2];
            expectedDepth[i] = depth;
            probeDepthHit[i] = corroborated;
            probeOriginFeature[i] = featureAgrees;
        }

        private DepthProjection alignDepth(com.google.ar.core.Frame frame, Camera camera, VisionGrid.Basis basis,
            ByteBuffer mm, ByteBuffer quality, Image.Plane distances, Image.Plane scores, int width, int height) {
            findPlaneProbes(frame, camera, basis);
            DepthProjection viewport = new DepthProjection(camera.getDisplayOrientedPose(), textureRays, projection, width, height);
            DepthProjection intrinsics = new DepthProjection(camera.getPose(), camera.getTextureIntrinsics(), width, height);
            double viewportError = 0, intrinsicsError = 0;
            for (int i = 0; i < planeHits; ++i) {
                float texX = probeTexture[2 * i] * width, texY = probeTexture[2 * i + 1] * height;
                viewportError += projectionError(viewport, i, texX, texY);
                intrinsicsError += projectionError(intrinsics, i, texX, texY);
            }
            physicalIntrinsics = planeHits > 0 && intrinsicsError + .005 * planeHits < viewportError;
            DepthProjection projector = physicalIntrinsics ? intrinsics : viewport;
            projectionErrorMm = planeHits == 0 ? 0
                : (int)Math.round(1000 * Math.min(intrinsicsError, viewportError) / planeHits);

            Pose cameraPose = camera.getPose();
            float cameraForward = basis.forward(cameraPose.tx(), cameraPose.tz());
            float cameraLeft = basis.left(cameraPose.tx(), cameraPose.tz());
            referencePairs = 0;
            for (int i = 0; i < planeHits; ++i) {
                int col = (int)Math.floor(probeTexture[2 * i] * width);
                int row = (int)Math.floor(probeTexture[2 * i + 1] * height);
                boolean paired = false;
                for (int layout = 0; layout < DepthAlignment.LAYOUTS; ++layout) {
                    measuredDepth[layout][i] = matchedExpected[layout][i] = 0;
                    measuredConfidence[layout][i] = 0;
                    matchedVertical[layout][i] = 0;
                    matchProbe(i, col, row, layout, projector, basis, mm, quality, distances, scores, width, height);
                    paired |= measuredDepth[layout][i] > 0;
                }
                if (paired) ++referencePairs;
            }
            if (projectionErrorMm <= 35)
                alignment.observe(cameraForward, cameraLeft, matchedExpected, measuredDepth, planeHits);
            DepthAlignment.Result model = alignment.result();
            int matched = 0, paired = 0;
            int layout = model == null ? 0 : model.layout;
            double scale = model == null ? 1 : model.scale;
            for (int i = 0; i < planeHits; ++i) {
                boolean origin = basis.cell(probeX[i], probeZ[i]) == ORIGIN_CELL;
                int measured = measuredDepth[layout][i], expected = matchedExpected[layout][i];
                int confidence = measuredConfidence[layout][i] & 255;
                if (model != null && measured > 0) {
                    ++paired;
                    if (DepthAlignment.matches(expected, measured, scale)) ++matched;
                }
                // A trusted sample on the original camera ray can validate the origin
                // locally while the whole-frame orientation and scale are still being checked.
                boolean raw = (origin || model != null)
                    && DepthAlignment.localFloorMatch(expected, measured, confidence, scale,
                        matchedVertical[layout][i], projectionErrorMm, model != null);
                boolean feature = origin && probeOriginFeature[i];
                boolean confirmed = probeDepthHit[i] || raw || feature;
                if (probeDepthHit[i] || raw) ++planeDepthHits;
                if (origin) {
                    ++originObservations;
                    if (measured == 0) ++originRawMissing;
                    else {
                        int residual = (int)Math.round(Math.abs(measured * scale - expected));
                        if (residual < originClosestResidual) {
                            originClosestResidual = residual;
                            originClosestExpected = expected;
                            originClosestMeasured = (int)Math.round(measured * scale);
                        }
                        if (!raw) {
                            int minimum = model == null ? VisionGrid.HIGH_CONFIDENCE : VisionGrid.LOW_CONFIDENCE;
                            if (confidence < minimum) ++originLowConfidence;
                            else if (projectionErrorMm > 35) ++originRayMismatch;
                            else ++originRawDisagreed;
                        }
                    }
                    if (raw) ++originRawHits;
                    if (feature) ++originFeatureHits;
                    if (probeDepthHit[i] || raw) ++originDepthHits;
                }
                grid.observePlane(basis, probeX[i], probeZ[i], confirmed, cameraForward, cameraLeft);
            }
            depthMisaligned = model == null || projectionErrorMm > 35 || (paired >= 5 && matched * 2 < paired);
            return projector;
        }

        private void matchProbe(int probe, int col, int row, int layout, DepthProjection projector,
            VisionGrid.Basis basis, ByteBuffer mm, ByteBuffer quality, Image.Plane distances, Image.Plane scores, int width, int height) {
            int best = 0;
            for (int y = Math.max(0, row - 2); y <= Math.min(height - 1, row + 2); ++y) {
                int sy = DepthAlignment.imageRow(y, height, layout);
                for (int x = Math.max(0, col - 2); x <= Math.min(width - 1, col + 2); ++x) {
                    int sx = DepthAlignment.imageColumn(x, width, layout);
                    int certainty = quality.get(quality.position() + sy * scores.getRowStride()
                        + sx * scores.getPixelStride()) & 255;
                    if (certainty < 32) continue;
                    int score = certainty - (Math.abs(x - col) + Math.abs(y - row)) * 24;
                    if (score <= best) continue;
                    int measured = mm.getShort(mm.position() + sy * distances.getRowStride()
                        + sx * distances.getPixelStride()) & 65535;
                    if (measured < 250 || measured > 5000) continue;
                    projector.project(x + .5f, y + .5f, 1, cameraPoint, worldPoint);
                    float dy = worldPoint[1] - projector.pose.ty();
                    if (dy >= -.10f) continue;
                    float metres = (probeY[probe] - projector.pose.ty()) / dy;
                    if (metres < .35f || metres > 3f) continue;
                    projector.project(x + .5f, y + .5f, metres, cameraPoint, worldPoint);
                    if (Math.hypot(worldPoint[0] - probeX[probe], worldPoint[2] - probeZ[probe]) > .09) continue;
                    if (basis.cell(probeX[probe], probeZ[probe]) == ORIGIN_CELL
                        && basis.cell(worldPoint[0], worldPoint[2]) != ORIGIN_CELL) continue;
                    best = score;
                    measuredDepth[layout][probe] = measured;
                    matchedExpected[layout][probe] = Math.round(metres * 1000);
                    measuredConfidence[layout][probe] = (byte)certainty;
                    matchedVertical[layout][probe] = -dy;
                }
            }
        }

        private double projectionError(DepthProjection model, int probe, float x, float y) {
            model.project(x, y, expectedDepth[probe] * .001f, cameraPoint, worldPoint);
            return Math.sqrt((worldPoint[0] - probeX[probe]) * (worldPoint[0] - probeX[probe])
                + (worldPoint[1] - probeY[probe]) * (worldPoint[1] - probeY[probe])
                + (worldPoint[2] - probeZ[probe]) * (worldPoint[2] - probeZ[probe]));
        }

        private boolean moved(Pose cameraPose, Pose priorView) {
            return priorView == null || Math.hypot(cameraPose.tx() - priorView.tx(), cameraPose.tz() - priorView.tz()) >= .08;
        }

        private void sampleRaw(com.google.ar.core.Frame frame, Camera camera, VisionGrid.Basis basis) {
            try (Image depth = frame.acquireRawDepthImage16Bits();
                 Image confidence = frame.acquireRawDepthConfidenceImage()) {
                long timestamp = depth.getTimestamp();
                boolean fresh = timestamp != depthTimestamp;
                if (!fresh && (basis == null || timestamp == mappedRawTimestamp)) return;
                Image.Plane distances = depth.getPlanes()[0], scores = confidence.getPlanes()[0];
                ByteBuffer mm = distances.getBuffer().order(ByteOrder.LITTLE_ENDIAN);
                ByteBuffer quality = scores.getBuffer();
                int w = depth.getWidth(), h = depth.getHeight();
                if (confidence.getWidth() != w || confidence.getHeight() != h) return;
                if (fresh) ++depthFrames;
                depthTimestamp = timestamp;
                if (basis != null) {
                    mappedRawTimestamp = timestamp;
                    ++rawFramesMapped;
                }
                DepthProjection projector = basis == null ? null
                    : alignDepth(frame, camera, basis, mm, quality, distances, scores, w, h);
                DepthAlignment.Result model = alignment.result();
                int layout = model == null ? 0 : model.layout;
                double scale = model == null ? 1 : model.scale;
                int raw = 0, valid = 0, samples = 0, floor = 0, above = 0, below = 0;
                boolean moving = projector != null && moved(projector.pose, lastLowConfidenceView);
                int stride = Math.max(1, (int)Math.ceil(Math.sqrt(w * h / (double)RAW_SAMPLE_LIMIT)));
                for (int row = 0; row < h; row += stride) {
                    int imageRow = DepthAlignment.imageRow(row, h, layout);
                    int distanceRow = mm.position() + imageRow * distances.getRowStride();
                    int scoreRow = quality.position() + imageRow * scores.getRowStride();
                    for (int col = 0; col < w; col += stride) {
                        int imageCol = DepthAlignment.imageColumn(col, w, layout);
                        int certainty = quality.get(scoreRow + imageCol * scores.getPixelStride()) & 255;
                        if (certainty == 0) continue;
                        int value = mm.getShort(distanceRow + imageCol * distances.getPixelStride()) & 65535;
                        if (value < 250 || value > 5000) continue;
                        ++raw;
                        if (certainty < VisionGrid.HIGH_CONFIDENCE
                            && (!moving || value > 2500 || certainty < VisionGrid.LOW_CONFIDENCE)) continue;
                        ++valid;
                        if (basis == null) continue;
                        if (samples >= RAW_SAMPLE_LIMIT) continue;
                        projector.project(col + .5f, row + .5f, (float)(value * scale * .001), cameraPoint, worldPoint);
                        float height = worldPoint[1] - basis.y;
                        if (height < -VisionGrid.FLOOR_TOLERANCE) ++below;
                        else if (height > VisionGrid.FLOOR_TOLERANCE) ++above;
                        else ++floor;
                        rawX[samples] = worldPoint[0];
                        rawY[samples] = worldPoint[1];
                        rawZ[samples] = worldPoint[2];
                        rawConfidence[samples++] = (byte)certainty;
                    }
                }
                groundSamples += floor;
                aboveFloor += above;
                belowFloor += below;
                if (samples > 0) {
                    depthMisaligned |= !VisionGrid.depthAgreesWithFloor(planeHits, floor, above, below);
                    if (depthMisaligned) ++rejectedDepthFrames;
                    else {
                        for (int i = 0; i < samples; ++i)
                            grid.observe(basis, rawX[i], rawY[i], rawZ[i], rawConfidence[i] & 255);
                        if (moving) lastLowConfidenceView = projector.pose;
                    }
                }
                rawPoints = raw;
                usablePoints = valid;
                if (fresh && depthFrames == 1) Log.i(TAG, "First raw depth image: " + w + "x" + h + ", pixels=" + raw);
            } catch (NotYetAvailableException ignored) {
                // The camera needs motion and overlapping views to produce depth.
            }
        }

        private void samplePreview(com.google.ar.core.Frame frame, Camera camera, VisionGrid.Basis basis) {
            if (!moved(camera.getPose(), lastPreviewView)) return;
            try (Image depth = frame.acquireDepthImage16Bits()) {
                // Full depth can lag behind the camera. Project with the camera pose of
                // that exact frame and use the interpolated data only for the draft overlay.
                long timestamp = depth.getTimestamp();
                if (timestamp == previewTimestamp) return;
                previewTimestamp = timestamp;
                Pose pose = null;
                for (int i = 0; i < POSE_HISTORY; ++i)
                    if (poseTimestamps[i] == timestamp) {
                        pose = framePoses[i];
                        break;
                    }
                if (pose == null) {
                    ++previewWithoutPose;
                    return;
                }
                if (!moved(pose, lastPreviewView)) return;
                ++previewFrames;
                int w = depth.getWidth(), h = depth.getHeight();
                DepthProjection projector = new DepthProjection(pose, textureRays, projection, w, h);
                Image.Plane plane = depth.getPlanes()[0];
                ByteBuffer mm = plane.getBuffer().order(ByteOrder.LITTLE_ENDIAN);
                int stride = Math.max(2, w / 120), points = 0;
                for (int row = 0; row < h; row += stride) {
                    int offset = mm.position() + row * plane.getRowStride();
                    for (int col = 0; col < w; col += stride) {
                        int value = mm.getShort(offset + col * plane.getPixelStride()) & 65535;
                        if (value < 350 || value > 2500) continue;
                        projector.project(col + .5f, row + .5f, value * .001f, cameraPoint, worldPoint);
                        if (Math.abs(worldPoint[1] - basis.y) > VisionGrid.FLOOR_TOLERANCE) continue;
                        grid.observePreview(basis, worldPoint[0], worldPoint[1], worldPoint[2]);
                        ++points;
                    }
                }
                previewGroundSamples += points;
                if (points > 0) lastPreviewView = projector.pose;
            } catch (NotYetAvailableException ignored) {
                // The depth image may not be ready, even while the camera is tracking.
            }
        }

        private void publish(Camera camera, boolean anchored, long now) {
            byte[] cells = forwardOffset == null ? null : grid.snapshot();
            int floor = 0, provisional = 0, obstacle = 0, changed = 0;
            byte[] shown = cells == null ? baseMap : cells;
            if (shown != null) for (int i = 0; i < shown.length; i++) {
                byte value = shown[i];
                if (value < 0) ++floor;
                else if (value == Grid.VISUAL_PREVIEW) ++provisional;
                else if (value >= 2) ++obstacle;
                if (baseMap != null && value != baseMap[i]) ++changed;
            }
            boolean hasMap = baseMap == null ? floor + provisional + obstacle > 0 : changed > 0;
            String hint;
            if (camera.getTrackingState() != TrackingState.TRACKING && hasMap)
                hint = "相机定位暂停，可以保存已扫地图。";
            else if (camera.getTrackingState() != TrackingState.TRACKING) {
                switch (camera.getTrackingFailureReason()) {
                    case INSUFFICIENT_LIGHT: hint = "光线不足，请开灯后继续扫描。"; break;
                    case EXCESSIVE_MOTION: hint = "手机移动太快，请放慢。"; break;
                    default: hint = "正在定位。镜头斜向地面，缓慢横移手机。";
                }
            } else if (notice != null && noticeUntil > now) hint = notice;
            else if (start == null) hint = baseMap == null ? "点一处可识别的空地设为起点。"
                : "请点旧图的原起点。位置和朝向用来对齐旧图。";
            else if (start.getTrackingState() == TrackingState.STOPPED)
                hint = hasMap ? "起点跟踪已结束。可保存已扫地图。" : "起点跟踪已结束。请重新选起点。";
            else if (start.getTrackingState() == TrackingState.PAUSED)
                hint = "起点暂停跟踪。将镜头移回选点处。";
            else if (forwardOffset == null) {
                String distance = centreCm > 0 ? "准星距起点 " + centreCm + " cm。 " : "";
                hint = baseMap == null ? distance + "点前方的地砖缝，或用画面朝向。"
                    : distance + "沿旧图方向点前方两格地砖。";
            }
            else if (!anchored) hint = "地面标记暂未跟踪，请将镜头移回起点附近。";
            else if (baseMap != null) hint = hasMap ? "已更新 " + changed + " 格，可保存补扫结果。"
                : "对齐后慢慢横移，扫描要修正的地面。";
            else if (!hasMap) hint = "慢慢横移，保持起点和砖缝在画面中。";
            else if (!canNavigate(cells)) hint = "可保存部分地图。浅黄为预览，导航需要白格。";
            else hint = "继续扫通道和障碍物底部。白格为已确认地面。";
            int originViews = grid.confirmationViews(ORIGIN_CELL);
            boolean originConfirmed = shown != null && shown[ORIGIN_CELL] < 0;
            if (anchored && !originConfirmed) {
                hint = originVisible ? "起点确认 " + originViews + "/" + VisionGrid.CLEAR_VIEWS
                    + "。对着起点从不同位置缓慢横移。" : "起点不在画面内。把镜头移回「起点」标记。";
            } else if (anchored && depthMisaligned) {
                hint = alignment.result() == null ? "正在用已识别地面核对深度，请缓慢横移。"
                    : "当前深度与地面不符，保留已确认地图。";
            }
            String depthStatus = depthEnabled ? "深度 " + depthFrames + " 帧 · 原始 " + rawPoints + " 点 · 采样 "
                + usablePoints + " 点" : "方向确认后开始采集深度";
            String message = hint + "\n" + depthStatus
                + "\n白格 " + floor + " · 预览 " + provisional + " · 障碍 " + obstacle;
            boolean offerHeading = baseMap == null && forwardOffset == null && start != null
                && start.getTrackingState() == TrackingState.TRACKING
                && camera.getTrackingState() == TrackingState.TRACKING;
            DepthAlignment.Result model = alignment.result();
            String detail = (baseMap == null ? "新建扫描" : "补扫旧图")
                + "\n起点 " + (markedOrigin ? "已选" : "未选")
                + " · 方向 " + (markedDirection ? directionCm + " cm" : "未选")
                + " · 对齐采集 " + alignedFrames + " 次"
                + "\n原始深度 " + depthFrames + " 帧 · 已投影 " + rawFramesMapped + " 帧"
                + "\n地面高度带 " + groundSamples + " 点 · 高于 " + aboveFloor + " · 低于 " + belowFloor
                + "\n完整深度预览 " + previewFrames + " 次 · 地面 " + previewGroundSamples
                + " 点 · 缺匹配位姿 " + previewWithoutPose + " 次"
                + "\n本帧参照像素 " + referencePairs + " · 射线误差 " + projectionErrorMm + " mm"
                + "\n深度对齐 " + (model == null ? "未确认" : String.format(java.util.Locale.ROOT,
                    "方向 %d · 系数 %.3f · 中位误差 %d mm · 配准 %d 点", model.layout, model.scale, model.errorMm, model.matches))
                + "\n平面深度交叉确认 " + planeDepthHits + " 点 · 拒绝偏离地面的帧 " + rejectedDepthFrames
                + "\n起点入镜 " + originVisibleFrames + " 帧 · 地面采样 " + originObservations
                + " 点 · 深度认可 " + originDepthHits + " 点 · 确认视角 " + originViews + "/" + VisionGrid.CLEAR_VIEWS
                + "\n起点深度命中：缺失 " + originDepthMissing + " · 不一致 " + originDepthDisagreed
                + " · 前方遮挡 " + originForeground
                + "\n起点原始深度：无配对 " + originRawMissing + " · 低置信 " + originLowConfidence
                + " · 射线不符 " + originRayMismatch + " · 深度不符 " + originRawDisagreed + " · 认可 " + originRawHits
                + (originClosestResidual == Integer.MAX_VALUE ? "" : "\n起点最接近的一对：地面 " + originClosestExpected
                    + " mm · 测得 " + originClosestMeasured + " mm")
                + "\n起点地面特征认可 " + originFeatureHits + " 点"
                + "\n白格 " + floor + " · 预览 " + provisional + " · 障碍 " + obstacle
                + (baseMap == null ? "" : " · 修正 " + changed + " 格");
            boolean hasDiagnostic = markedOrigin || depthFrames > 0;
            boolean persist = hasDiagnostic && now >= nextDiagnosticsSave;
            if (persist) nextDiagnosticsSave = now + 3000;
            boolean showStart = markedOrigin || baseMap != null;
            int scan = generation;
            runOnUiThread(() -> {
                if (running && scan == scanGeneration) {
                    map.showOrigin = showStart;
                    if (hasDiagnostic) diagnostics = detail;
                    if (persist) rememberDiagnostics();
                    update(message, cells);
                    cameraHeading.setVisibility(offerHeading ? View.VISIBLE : View.GONE);
                }
            });
        }

        private void reset(int generation) {
            this.generation = generation;
            if (start != null) start.detach();
            start = null;
            forwardOffset = null;
            notice = null;
            tap = null;
            failed = false;
            updateTexture = updateGeometry = true;
            grid = new VisionGrid(baseMap);
            lastLowConfidenceView = lastPreviewView = null;
            useCameraHeading = false;
            depthTimestamp = mappedRawTimestamp = previewTimestamp = -1;
            Arrays.fill(poseTimestamps, 0);
            Arrays.fill(framePoses, null);
            depthFrames = rawPoints = usablePoints = 0;
            alignedFrames = rawFramesMapped = groundSamples = aboveFloor = belowFloor = 0;
            previewFrames = previewGroundSamples = previewWithoutPose = 0;
            markedOrigin = markedDirection = depthMisaligned = false;
            alignment = new DepthAlignment();
            referencePairs = projectionErrorMm = 0;
            originVisible = false;
            originVisibleFrames = originObservations = originDepthHits = 0;
            originDepthMissing = originDepthDisagreed = originForeground = 0;
            originRawMissing = originRawDisagreed = originLowConfidence = originRayMismatch = 0;
            originRawHits = originFeatureHits = originClosestExpected = originClosestMeasured = 0;
            originClosestResidual = Integer.MAX_VALUE;
            planeHits = planeDepthHits = rejectedDepthFrames = directionCm = centreCm = 0;
            nextDiagnosticsSave = 0;
        }
    }

    private static final class DepthProjection {
        final Pose pose;
        final float startX, startY, colX, colY, rowX, rowY;

        DepthProjection(Pose pose, float[] ndc, float[] projection, int width, int height) {
            this.pose = pose;
            // Use the runtime's texture-to-viewport transform and the display-oriented camera.
            startX = (ndc[0] + projection[8]) / projection[0];
            startY = (ndc[1] + projection[9]) / projection[5];
            colX = (ndc[2] - ndc[0]) / (projection[0] * width);
            colY = (ndc[3] - ndc[1]) / (projection[5] * width);
            rowX = (ndc[4] - ndc[0]) / (projection[0] * height);
            rowY = (ndc[5] - ndc[1]) / (projection[5] * height);
        }

        DepthProjection(Pose pose, CameraIntrinsics intrinsics, int width, int height) {
            this.pose = pose;
            int[] image = intrinsics.getImageDimensions();
            float[] focal = intrinsics.getFocalLength(), centre = intrinsics.getPrincipalPoint();
            startX = -centre[0] / focal[0];
            startY = centre[1] / focal[1];
            colX = image[0] / (focal[0] * width);
            colY = rowX = 0;
            rowY = -image[1] / (focal[1] * height);
        }

        void project(float col, float row, float metres, float[] camera, float[] world) {
            camera[0] = (startX + colX * col + rowX * row) * metres;
            camera[1] = (startY + colY * col + rowY * row) * metres;
            camera[2] = -metres;
            pose.transformPoint(camera, 0, world, 0);
        }
    }
}
