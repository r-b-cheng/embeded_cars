package org.embeddedcars.patrol;

import android.Manifest;
import android.app.Activity;
import android.content.Context;
import android.content.pm.PackageManager;
import android.media.Image;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.SystemClock;
import android.util.AtomicFile;
import android.util.Log;
import android.view.MotionEvent;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

import com.google.ar.core.Anchor;
import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Camera;
import com.google.ar.core.CameraIntrinsics;
import com.google.ar.core.Config;
import com.google.ar.core.Coordinates2d;
import com.google.ar.core.HitResult;
import com.google.ar.core.Plane;
import com.google.ar.core.Pose;
import com.google.ar.core.Session;
import com.google.ar.core.TrackingState;
import com.google.ar.core.exceptions.NotYetAvailableException;

import java.io.File;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

public final class VisionActivity extends Activity {
    private static final String TAG = "PatrolVision";
    private static final int CAMERA_REQUEST = 1;
    private static final int EXTERNAL_TEXTURE = 0x8d65;
    private static final float[] SCREEN = {-1, -1, 1, -1, -1, 1, 1, 1};
    private final Scanner scanner = new Scanner();
    private GLSurfaceView preview;
    private TextView status;
    private Button save;
    private MapView map;
    private Session session;
    private boolean installRequested, permissionRequested;
    private volatile boolean running;
    private byte[] candidate;

    static AtomicFile mapFile(Context context) {
        return new AtomicFile(new File(context.getFilesDir(), "vision-grid-v1"));
    }

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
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
        status.setTextSize(16);
        status.setText("正在初始化 ARCore");
        page.addView(status);
        preview = new GLSurfaceView(this);
        preview.setEGLContextClientVersion(2);
        preview.setPreserveEGLContextOnPause(true);
        preview.setRenderer(scanner);
        preview.setOnTouchListener((view, event) -> {
            if (event.getActionMasked() == MotionEvent.ACTION_UP && running) {
                float x = event.getX(), y = event.getY();
                preview.queueEvent(() -> scanner.tap = new float[]{x, y});
                view.performClick();
            }
            return true;
        });
        preview.setContentDescription("视觉建图相机预览，点按地面选择车辆起点和前进方向");
        page.addView(preview, new LinearLayout.LayoutParams(-1, 0, 3));
        map = new MapView(this);
        map.grid = new Grid();
        map.pilot = new Pilot();
        map.zoom = 1.6f;
        map.setContentDescription("视觉网格预览，白色为地面，深色为障碍，灰色为未知");
        page.addView(map, new LinearLayout.LayoutParams(-1, 0, 1));
        LinearLayout actions = new LinearLayout(this);
        Button reset = new Button(this);
        reset.setText("重选起点");
        reset.setOnClickListener(view -> {
            if (running) {
                preview.queueEvent(scanner::reset);
                update("请点按小车起点的地面", null);
            } else {
                resumeCamera();
            }
        });
        actions.addView(reset, new LinearLayout.LayoutParams(0, -2, 1));
        save = new Button(this);
        save.setText("保存并使用地图");
        save.setEnabled(false);
        save.setOnClickListener(view -> {
            if (candidate == null) return;
            if (!MainActivity.saveMap(mapFile(this), 0, 0, 0, candidate)) {
                status.setText("地图保存失败，请重试");
                return;
            }
            setResult(RESULT_OK);
            finish();
        });
        actions.addView(save, new LinearLayout.LayoutParams(0, -2, 2));
        page.addView(actions);
        setContentView(page);
    }

    @Override protected void onResume() {
        super.onResume();
        resumeCamera();
    }

    private void resumeCamera() {
        if (running) return;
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
                config.setDepthMode(Config.DepthMode.AUTOMATIC);
                config.setPlaneFindingMode(Config.PlaneFindingMode.HORIZONTAL);
                try {
                    opened.configure(config);
                } catch (RuntimeException e) {
                    opened.close();
                    throw e;
                }
                session = opened;
                Log.i(TAG, "ARCore session configured; raw depth is supported");
            }
            scanner.rotation = getWindowManager().getDefaultDisplay().getRotation();
            session.resume();
            running = true;
            preview.onResume();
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

    @Override protected void onPause() {
        if (running) {
            preview.onPause();
            session.pause();
            running = false;
        }
        super.onPause();
    }

    @Override protected void onDestroy() {
        if (session != null) session.close();
        super.onDestroy();
    }

    private void showError(Exception e) {
        Log.e(TAG, "ARCore camera error", e);
        update("相机建图暂不可用 · " + e.getClass().getSimpleName(), null);
    }

    private void update(String message, byte[] cells) {
        status.setText(message);
        candidate = cells != null && cells[Grid.cell(0, 0)] < 0 ? cells : null;
        save.setEnabled(candidate != null);
        if (cells != null) System.arraycopy(cells, 0, map.grid.evidence, 0, cells.length);
        else java.util.Arrays.fill(map.grid.evidence, (byte)0);
        map.invalidate();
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
        private VisionGrid grid = new VisionGrid();
        private Anchor start, forward;
        private long nextSample, nextStatus, depthTimestamp;
        private int depthFrames, depthPoints;
        private int texture, width, height, program, position, texcoord;
        private boolean updateTexture, updateGeometry, failed;
        private volatile int rotation;
        private float[] tap;
        private String notice;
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
            if (tracking != previousTracking) {
                Log.i(TAG, "Tracking " + tracking + " (" + camera.getTrackingFailureReason() + ")");
                previousTracking = tracking;
            }
            long now = SystemClock.elapsedRealtime();
            if (tracking == TrackingState.TRACKING && tap != null && forward == null) mark(frame);
            tap = null;
            VisionGrid.Basis basis = tracking == TrackingState.TRACKING ? basis() : null;
            if (tracking == TrackingState.TRACKING && now >= nextSample) {
                nextSample = now + 120;
                sample(frame, camera, basis);
            }
            if (now >= nextStatus) {
                nextStatus = now + 450;
                publish(tracking, basis != null);
            }
        }

        private void mark(com.google.ar.core.Frame frame) {
            for (HitResult hit : frame.hitTest(tap[0], tap[1])) {
                if (!(hit.getTrackable() instanceof Plane)) continue;
                Plane plane = (Plane)hit.getTrackable();
                Pose point = hit.getHitPose();
                if (plane.getType() != Plane.Type.HORIZONTAL_UPWARD_FACING
                    || plane.getTrackingState() != TrackingState.TRACKING || !plane.isPoseInPolygon(point))
                    continue;
                if (start == null) {
                    // A detected tabletop is also an upward-facing plane. Confirm the chosen
                    // floor is below the camera, and require both marks at the same height.
                    if (frame.getCamera().getPose().ty() - point.ty() < .3f) break;
                    start = hit.createAnchor();
                } else {
                    if (start.getTrackingState() != TrackingState.TRACKING) break;
                    Pose origin = start.getPose();
                    if (Math.abs(point.ty() - origin.ty()) > .10
                        || Math.hypot(point.tx() - origin.tx(), point.tz() - origin.tz()) < .50) {
                        notice = "请选同一地面上、离起点至少 50 cm 的前方标记";
                        return;
                    }
                    forward = hit.createAnchor();
                }
                notice = null;
                return;
            }
            notice = "未识别到所点的地面，请移动手机后重试";
        }

        private VisionGrid.Basis basis() {
            if (start == null || forward == null || start.getTrackingState() != TrackingState.TRACKING
                || forward.getTrackingState() != TrackingState.TRACKING) return null;
            Pose origin = start.getPose(), ahead = forward.getPose();
            if (Math.hypot(ahead.tx() - origin.tx(), ahead.tz() - origin.tz()) < .45) return null;
            return new VisionGrid.Basis(origin.tx(), origin.ty(), origin.tz(), ahead.tx(), ahead.tz());
        }

        private void sample(com.google.ar.core.Frame frame, Camera camera, VisionGrid.Basis basis) {
            try (Image depth = frame.acquireRawDepthImage16Bits();
                 Image confidence = frame.acquireRawDepthConfidenceImage()) {
                if (depth.getTimestamp() == depthTimestamp) return;
                depthTimestamp = depth.getTimestamp();
                Image.Plane distances = depth.getPlanes()[0], scores = confidence.getPlanes()[0];
                ByteBuffer mm = distances.getBuffer().order(ByteOrder.LITTLE_ENDIAN);
                ByteBuffer quality = scores.getBuffer();
                int w = depth.getWidth(), h = depth.getHeight();
                if (confidence.getWidth() != w || confidence.getHeight() != h) return;
                CameraIntrinsics intrinsic = camera.getTextureIntrinsics();
                int[] size = intrinsic.getImageDimensions();
                float[] focal = intrinsic.getFocalLength(), center = intrinsic.getPrincipalPoint();
                float fx = focal[0] * w / size[0], fy = focal[1] * h / size[1];
                float cx = center[0] * w / size[0], cy = center[1] * h / size[1];
                Pose cameraPose = camera.getPose();
                int valid = 0;
                for (int row = 0; row < h; row += 2) {
                    int distanceRow = mm.position() + row * distances.getRowStride();
                    int scoreRow = quality.position() + row * scores.getRowStride();
                    for (int col = 0; col < w; col += 2) {
                        if ((quality.get(scoreRow + col * scores.getPixelStride()) & 255) < 128) continue;
                        int value = mm.getShort(distanceRow + col * distances.getPixelStride()) & 65535;
                        if (value < 250 || value > 5000) continue;
                        ++valid;
                        if (basis == null) continue;
                        float metres = value * .001f;
                        cameraPoint[0] = (col - cx) * metres / fx;
                        cameraPoint[1] = (cy - row) * metres / fy;
                        cameraPoint[2] = -metres;
                        cameraPose.transformPoint(cameraPoint, 0, worldPoint, 0);
                        grid.observe(basis, worldPoint[0], worldPoint[1], worldPoint[2]);
                    }
                }
                if (basis != null) grid.finishFrame();
                if (valid == 0) return;
                ++depthFrames;
                depthPoints = valid;
                if (depthFrames == 1) Log.i(TAG, "First valid raw depth: " + w + "x" + h + ", points=" + valid);
            } catch (NotYetAvailableException ignored) {
                // The camera needs motion and overlapping views to produce depth.
            }
        }

        private void publish(TrackingState tracking, boolean anchored) {
            byte[] cells = forward == null ? null : grid.snapshot();
            int floor = 0, obstacle = 0;
            if (cells != null) for (byte cell : cells) {
                if (cell < 0) ++floor;
                else if (cell >= 2) ++obstacle;
            }
            String hint;
            if (tracking != TrackingState.TRACKING)
                hint = "相机定位中，请缓慢移动手机并对准有纹理的地面";
            else if (notice != null) hint = notice;
            else if (start == null) hint = "在地上标记车轴中点，然后点按画面上的起点";
            else if (forward == null) hint = "点按起点正前方至少 50 cm 的地面";
            else if (!anchored) hint = "地面标记暂未跟踪，请将镜头移回起点附近";
            else if (cells[Grid.cell(0, 0)] >= 0) hint = "缓慢横移扫描地面，先让起点周围变白";
            else hint = "继续扫描通道和障碍物底部，白色表示已观测地面";
            String message = hint + "\n深度帧 " + depthFrames + " · 有效采样 " + depthPoints
                + " · 地面 " + floor + " 格 · 障碍 " + obstacle + " 格";
            runOnUiThread(() -> {
                if (running) update(message, cells);
                if (!anchored || floorMissing(cells)) save.setEnabled(false);
            });
        }

        private boolean floorMissing(byte[] cells) {
            if (cells == null) return true;
            int origin = Grid.cell(0, 0);
            if (cells[origin] >= 0) return true;
            return cells[origin + Grid.N] >= 0 && cells[origin - Grid.N] >= 0
                && cells[origin + 1] >= 0 && cells[origin - 1] >= 0;
        }

        private void reset() {
            if (start != null) start.detach();
            if (forward != null) forward.detach();
            start = forward = null;
            notice = null;
            tap = null;
            failed = false;
            updateTexture = updateGeometry = true;
            grid = new VisionGrid();
            depthTimestamp = 0;
            depthFrames = depthPoints = 0;
        }
    }
}
