package org.embeddedcars.patrol;

import java.util.HashMap;
import java.util.Map;

/** Projects independently observed depth onto the existing navigation grid. */
final class VisionGrid {
    // Heights in metres above the selected ground plane.
    static final float FLOOR_TOLERANCE = .04f;
    private static final float OBSTACLE_TOP = .40f;
    static final int LOW_CONFIDENCE = 77, HIGH_CONFIDENCE = 128;
    private static final int FLOOR = 1, OBSTACLE = 2, WEAK = 4, PREVIEW = 8;
    static final int CLEAR_VIEWS = 3;
    private static final int REQUIRED_VOTES = 4, WEAK_SAMPLES = 3;
    private static final float CLEAR_VIEW_SPACING_M = .10f;
    private final byte[] floor = new byte[Grid.REFERENCE_N * Grid.REFERENCE_N], obstacle = new byte[floor.length];
    private final byte[] observed = new byte[floor.length];
    private final byte[] weakFloor = new byte[floor.length], weakObstacle = new byte[floor.length];
    private final byte[] previews = new byte[floor.length], previewSamples = new byte[floor.length];
    private final int[] touched = new int[floor.length];
    private final byte[] strongFloor = new byte[floor.length], strongObstacle = new byte[floor.length];
    private final byte[] baseline;
    private final Map<Integer, Views> planeViews = new HashMap<>();
    private final boolean[] planePreview = new boolean[floor.length], planeFloor = new boolean[floor.length];
    private final boolean[] suspectObstacle = new boolean[floor.length];
    private final Map<Integer, Views> groundViews = new HashMap<>(), obstacleViews = new HashMap<>();
    private int count;

    VisionGrid() {
        this(null);
    }

    VisionGrid(byte[] baseline) {
        this.baseline = baseline == null ? null : baseline.clone();
    }

    private static final class Views {
        final float[] forward = new float[CLEAR_VIEWS], left = new float[CLEAR_VIEWS];
        int count;

        void add(float x, float y) {
            if (count == CLEAR_VIEWS) return;
            for (int i = 0; i < count; ++i)
                if (Math.hypot(x - forward[i], y - left[i]) < CLEAR_VIEW_SPACING_M) return;
            forward[count] = x;
            left[count++] = y;
        }
    }

    static final class Basis {
        final float x, y, z, forwardX, forwardZ;

        Basis(float x, float y, float z, float aheadX, float aheadZ) {
            this.x = x;
            this.y = y;
            this.z = z;
            double length = Math.hypot(aheadX - x, aheadZ - z);
            if (length < .20) throw new IllegalArgumentException("Forward mark too close");
            forwardX = (float)((aheadX - x) / length);
            forwardZ = (float)((aheadZ - z) / length);
        }

        int cell(float worldX, float worldZ) {
            return Grid.referenceCell(1000 * forward(worldX, worldZ), 1000 * left(worldX, worldZ));
        }

        float forward(float worldX, float worldZ) {
            return (worldX - x) * forwardX + (worldZ - z) * forwardZ;
        }

        float left(float worldX, float worldZ) {
            return (worldX - x) * forwardZ - (worldZ - z) * forwardX;
        }
    }

    void observe(Basis basis, float x, float y, float z, int confidence) {
        if (confidence < LOW_CONFIDENCE) return;
        float height = y - basis.y;
        if (height < -FLOOR_TOLERANCE || height > OBSTACLE_TOP) return;
        int cell = basis.cell(x, z);
        if (cell < 0) return;
        if (observed[cell] == 0) touched[count++] = cell;
        boolean floorHeight = height <= FLOOR_TOLERANCE;
        if (confidence >= HIGH_CONFIDENCE) {
            observed[cell] |= floorHeight ? FLOOR : OBSTACLE;
            byte[] samples = floorHeight ? strongFloor : strongObstacle;
            if (samples[cell] < WEAK_SAMPLES) ++samples[cell];
        } else {
            observed[cell] |= WEAK;
            byte[] samples = floorHeight ? weakFloor : weakObstacle;
            if (samples[cell] < WEAK_SAMPLES) ++samples[cell];
        }
    }

    static boolean depthAgreesWithFloor(int referenceHits, int ground, int above, int below) {
        int total = ground + above + below;
        // A visible tracked floor and near-zero floor points indicate a coherent depth error.
        return referenceHits < 5 || total < 30 || ground * 20 >= total || Math.max(above, below) * 10 < total * 9;
    }

    void observePlane(Basis basis, float x, float z, boolean depthConfirmed, float cameraForward, float cameraLeft) {
        int cell = basis.cell(x, z);
        if (cell < 0) return;
        planePreview[cell] = true;
        if (!depthConfirmed || obstacle[cell] > 0) return;
        Views views = planeViews.computeIfAbsent(cell, key -> new Views());
        views.add(cameraForward, cameraLeft);
        planeFloor[cell] = views.count >= CLEAR_VIEWS;
        if (suspectObstacle[cell] || (baseline != null && baseline[cell] >= 2))
            groundViews.computeIfAbsent(cell, key -> new Views()).add(cameraForward, cameraLeft);
    }

    int confirmationViews(int cell) {
        Views clear = planeViews.get(cell);
        return clear == null ? 0 : clear.count;
    }

    void observePreview(Basis basis, float x, float y, float z) {
        if (Math.abs(y - basis.y) > FLOOR_TOLERANCE) return;
        int cell = basis.cell(x, z);
        if (cell < 0) return;
        if (observed[cell] == 0) touched[count++] = cell;
        observed[cell] |= PREVIEW;
        if (previewSamples[cell] < 4) ++previewSamples[cell];
    }

    void finishFrame() {
        finishFrame(0, 0);
    }

    void finishFrame(float cameraForward, float cameraLeft) {
        for (int i = 0; i < count; ++i) {
            int cell = touched[i];
            int mask = observed[cell];
            int floorVote = (mask & FLOOR) != 0 ? 2 : weakFloor[cell] >= WEAK_SAMPLES ? 1 : 0;
            int obstacleVote = strongObstacle[cell] >= WEAK_SAMPLES ? 2 : weakObstacle[cell] >= WEAK_SAMPLES ? 1 : 0;
            floor[cell] = (byte)Math.min(REQUIRED_VOTES, floor[cell] + floorVote);
            obstacle[cell] = (byte)Math.min(REQUIRED_VOTES, obstacle[cell] + obstacleVote);
            if (previewSamples[cell] >= 4 && previews[cell] < 2) ++previews[cell];
            if ((mask & OBSTACLE) != 0 || obstacleVote > 0) {
                groundViews.remove(cell);
                planeViews.remove(cell);
                planeFloor[cell] = false;
                if (obstacleVote == 0 && obstacle[cell] == 0) {
                    // A few strong pixels are ambiguous. Confirm them from another viewpoint.
                    suspectObstacle[cell] = true;
                    Views views = obstacleViews.computeIfAbsent(cell, key -> new Views());
                    views.add(cameraForward, cameraLeft);
                    if (views.count >= 2) obstacle[cell] = REQUIRED_VOTES;
                }
            } else if (obstacle[cell] == 0 && strongFloor[cell] >= WEAK_SAMPLES
                && ((baseline != null && baseline[cell] >= 2) || suspectObstacle[cell])) {
                groundViews.computeIfAbsent(cell, key -> new Views()).add(cameraForward, cameraLeft);
            }
            observed[cell] = weakFloor[cell] = weakObstacle[cell] = previewSamples[cell] = 0;
            strongFloor[cell] = strongObstacle[cell] = 0;
        }
        count = 0;
    }

    byte[] snapshot() {
        byte[] cells = baseline == null ? new byte[floor.length] : baseline.clone();
        for (int i = 0; i < cells.length; ++i) {
            boolean uncertain = suspectObstacle[i];
            Views verification = cells[i] >= 2 || uncertain ? groundViews.get(i) : null;
            boolean cleared = verification != null && verification.count >= CLEAR_VIEWS;
            if (obstacle[i] >= REQUIRED_VOTES) {
                cells[i] = 8;
            } else if (cells[i] >= 2) {
                if (obstacle[i] == 0 && cleared) cells[i] = -8;
            } else if (obstacle[i] > 0 || (uncertain && !cleared)) {
                cells[i] = 0;
            } else if (floor[i] >= REQUIRED_VOTES || planeFloor[i]) {
                cells[i] = -8;
            } else if (cells[i] == 0 && (previews[i] >= 2 || planePreview[i])) {
                cells[i] = Grid.VISUAL_PREVIEW;
            }
        }
        return cells;
    }
}
