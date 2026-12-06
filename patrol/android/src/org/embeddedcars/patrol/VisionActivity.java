package org.embeddedcars.patrol;

import android.Manifest;
import android.app.Activity;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.media.Image;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Bundle;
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
    private static final float AHEAD_MIN_METRES = .50f;
    private static final int EXTERNAL_TEXTURE = 0x8d65;
    private static final float[] SCREEN = {-1, -1, 1, -1, -1, 1, 1, 1};
    private final Scanner scanner = new Scanner();
    private GLSurfaceView preview;
    private MarkOverlay marks;
    private TextView status;
    private Button save;
    private MapView map;
    private Session session;
    private boolean installRequested, permissionRequested;
    private volatile boolean running;
    private byte[] candidate;
    private int scanGeneration;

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
        status.setTextSize(14);
        status.setMinLines(3);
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
        FrameLayout cameraView = new FrameLayout(this);
        cameraView.addView(preview);
        marks = new MarkOverlay();
        cameraView.addView(marks);
        page.addView(cameraView, new LinearLayout.LayoutParams(-1, 0, 3));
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
                int generation = ++scanGeneration;
                preview.queueEvent(() -> scanner.reset(generation));
                marks.show(false, null, null, false);
                update("慢慢横移手机，准星变绿后可点空地标记起点", null);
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
        if (!message.contentEquals(status.getText())) status.setText(message);
        candidate = canSave(cells) ? cells : null;
        save.setEnabled(candidate != null);
        if (cells != null) System.arraycopy(cells, 0, map.grid.evidence, 0, cells.length);
        else java.util.Arrays.fill(map.grid.evidence, (byte)0);
        map.invalidate();
    }

    private static boolean canSave(byte[] cells) {
        if (cells == null) return false;
        int origin = Grid.cell(0, 0);
        return cells[origin] < 0 && (cells[origin + Grid.N] < 0 || cells[origin - Grid.N] < 0
            || cells[origin + 1] < 0 || cells[origin - 1] < 0);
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
        private VisionGrid grid = new VisionGrid();
        private Anchor start;
        private float[] forwardOffset;
        private int generation;
        private boolean previousBasis;
        private long nextSample, nextStatus, nextMarks, depthTimestamp = -1;
        private int depthFrames, rawPoints, usablePoints;
        private Pose lastLowConfidenceView;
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
            if (tracking != previousTracking) {
                Log.i(TAG, "Tracking " + tracking + " (" + camera.getTrackingFailureReason() + ")");
                previousTracking = tracking;
            }
            long now = SystemClock.elapsedRealtime();
            if (tracking == TrackingState.TRACKING && tap != null && forwardOffset == null) {
                mark(frame, camera.getPose(), now);
                nextMarks = nextStatus = 0;
            }
            tap = null;
            VisionGrid.Basis basis = tracking == TrackingState.TRACKING ? basis() : null;
            if ((basis != null) != previousBasis) {
                previousBasis = basis != null;
                Log.i(TAG, previousBasis ? "Map anchor tracking" : "Map anchor tracking paused");
                nextStatus = 0;
                lastLowConfidenceView = null;
            }
            if (tracking == TrackingState.TRACKING && now >= nextSample) {
                nextSample = now + 120;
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

        private HitResult groundHit(com.google.ar.core.Frame frame, Pose cameraPose, float x, float y) {
            HitResult floor = null;
            for (HitResult hit : frame.hitTest(x, y)) {
                Pose point = hit.getHitPose();
                if (cameraPose.ty() - point.ty() < .30f) continue;
                if (start != null && Math.abs(point.ty() - start.getPose().ty()) > .08f) continue;
                if (hit.getTrackable().getTrackingState() != TrackingState.TRACKING) continue;
                if (hit.getTrackable() instanceof Plane) {
                    Plane plane = (Plane)hit.getTrackable();
                    if (plane.getType() == Plane.Type.HORIZONTAL_UPWARD_FACING && plane.isPoseInPolygon(point))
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

        private boolean farEnough(Pose destination) {
            if (start == null) return true;
            Pose origin = start.getPose();
            return Math.hypot(destination.tx() - origin.tx(), destination.tz() - origin.tz()) >= AHEAD_MIN_METRES;
        }

        private void mark(com.google.ar.core.Frame frame, Pose cameraPose, long now) {
            HitResult hit = groundHit(frame, cameraPose, tap[0], tap[1]);
            if (hit == null) {
                notice = "此处未确认地面。斜向地砖缝，缓慢横移后再点空地。";
            } else if (start == null) {
                start = session.createAnchor(Pose.makeTranslation(hit.getHitPose().getTranslation()));
                Log.i(TAG, "Ground origin selected using " + hit.getTrackable().getClass().getSimpleName());
                notice = null;
            } else if (start.getTrackingState() == TrackingState.TRACKING) {
                if (farEnough(hit.getHitPose())) {
                    Pose origin = start.getPose(), ahead = hit.getHitPose();
                    forwardOffset = origin.inverse().transformPoint(new float[]{ahead.tx(), origin.ty(), ahead.tz()});
                    Log.i(TAG, "Ground heading selected using " + hit.getTrackable().getClass().getSimpleName());
                    notice = null;
                } else {
                    notice = "前方点离起点太近，请沿车头方向再远一点（至少 50 cm）。";
                }
            }
            noticeUntil = now + 3500;
        }

        private void showMarks(com.google.ar.core.Frame frame, Camera camera, boolean tracking) {
            HitResult centre = tracking && forwardOffset == null
                ? groundHit(frame, camera.getPose(), width * .5f, height * .5f) : null;
            boolean available = centre != null && farEnough(centre.getHitPose());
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
            int scan = generation;
            runOnUiThread(() -> {
                if (running && scan == scanGeneration) marks.show(available, originMark, forwardMark, hasForward);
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
            if (Math.hypot(ahead[0] - origin.tx(), ahead[2] - origin.tz()) < .45) return null;
            return new VisionGrid.Basis(origin.tx(), origin.ty(), origin.tz(), ahead[0], ahead[2]);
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
                int raw = 0, valid = 0;
                boolean moving = basis != null && (lastLowConfidenceView == null
                    || Math.hypot(cameraPose.tx() - lastLowConfidenceView.tx(),
                        cameraPose.tz() - lastLowConfidenceView.tz()) >= .07);
                int stride = Math.max(1, w / 160);
                for (int row = 0; row < h; row += stride) {
                    int distanceRow = mm.position() + row * distances.getRowStride();
                    int scoreRow = quality.position() + row * scores.getRowStride();
                    for (int col = 0; col < w; col += stride) {
                        int certainty = quality.get(scoreRow + col * scores.getPixelStride()) & 255;
                        if (certainty == 0) continue;
                        int value = mm.getShort(distanceRow + col * distances.getPixelStride()) & 65535;
                        if (value < 250 || value > 5000) continue;
                        ++raw;
                        if (certainty < VisionGrid.HIGH_CONFIDENCE
                            && (!moving || value > 2500 || certainty < VisionGrid.LOW_CONFIDENCE)) continue;
                        ++valid;
                        if (basis == null) continue;
                        float metres = value * .001f;
                        cameraPoint[0] = (col - cx) * metres / fx;
                        cameraPoint[1] = (cy - row) * metres / fy;
                        cameraPoint[2] = -metres;
                        cameraPose.transformPoint(cameraPoint, 0, worldPoint, 0);
                        grid.observe(basis, worldPoint[0], worldPoint[1], worldPoint[2], certainty);
                    }
                }
                if (basis != null) grid.finishFrame();
                if (moving && valid > 0) lastLowConfidenceView = cameraPose;
                rawPoints = raw;
                usablePoints = valid;
                if (++depthFrames == 1) Log.i(TAG, "First raw depth image: " + w + "x" + h + ", pixels=" + raw);
            } catch (NotYetAvailableException ignored) {
                // The camera needs motion and overlapping views to produce depth.
            }
        }

        private void publish(Camera camera, boolean anchored, long now) {
            byte[] cells = forwardOffset == null ? null : grid.snapshot();
            int floor = 0, obstacle = 0;
            if (cells != null) for (byte cell : cells) {
                if (cell < 0) ++floor;
                else if (cell >= 2) ++obstacle;
            }
            String hint;
            if (camera.getTrackingState() != TrackingState.TRACKING && canSave(cells))
                hint = "相机定位暂停，可以保存已扫地图。";
            else if (camera.getTrackingState() != TrackingState.TRACKING) {
                switch (camera.getTrackingFailureReason()) {
                    case INSUFFICIENT_LIGHT: hint = "光线不足，请开灯后继续扫描。"; break;
                    case EXCESSIVE_MOTION: hint = "手机移动太快，请放慢。"; break;
                    default: hint = "正在定位。镜头斜向地面，缓慢横移手机。";
                }
            } else if (notice != null && noticeUntil > now) hint = notice;
            else if (start == null) hint = "准星变绿后，点空地设为小车起点。";
            else if (start.getTrackingState() == TrackingState.STOPPED)
                hint = "起点跟踪已结束。可以保存已扫地图，或重新选点。";
            else if (start.getTrackingState() == TrackingState.PAUSED)
                hint = "起点暂未跟踪。请将镜头移回起点附近。";
            else if (forwardOffset == null) hint = "已选起点。点正前方至少 50 cm 的同一地面。";
            else if (!anchored) hint = "地面标记暂未跟踪，请将镜头移回起点附近。";
            else if (depthFrames == 0 || rawPoints == 0) hint = "正在等深度。缓慢横移手机，让地砖缝留在画面中。";
            else if (!canSave(cells)) hint = "扫清起点周围，白格连通后即可保存。";
            else hint = "继续扫通道和障碍物底部。白格为已确认地面。";
            String message = hint + "\n深度 " + depthFrames + " 帧 · 原始 " + rawPoints + " 点 · 采样 " + usablePoints
                + " 点\n地面 " + floor + " 格 · 障碍 " + obstacle + " 格";
            int scan = generation;
            runOnUiThread(() -> {
                if (running && scan == scanGeneration) update(message, cells);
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
            grid = new VisionGrid();
            lastLowConfidenceView = null;
            depthTimestamp = -1;
            depthFrames = rawPoints = usablePoints = 0;
        }
    }
}
