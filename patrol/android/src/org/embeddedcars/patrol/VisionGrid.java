package org.embeddedcars.patrol;

/** Projects independently observed depth onto the existing navigation grid. */
final class VisionGrid {
    // Heights in metres above the selected ground plane.
    private static final float FLOOR_TOLERANCE = .04f, OBSTACLE_TOP = .40f;
    static final int LOW_CONFIDENCE = 77, HIGH_CONFIDENCE = 128;
    private static final int FLOOR = 1, OBSTACLE = 2, WEAK = 4, PREVIEW = 8;
    private static final int REQUIRED_VOTES = 4, WEAK_SAMPLES = 3;
    private final byte[] floor = new byte[Grid.N * Grid.N], obstacle = new byte[floor.length];
    private final byte[] observed = new byte[floor.length];
    private final byte[] weakFloor = new byte[floor.length], weakObstacle = new byte[floor.length];
    private final byte[] previews = new byte[floor.length], previewSamples = new byte[floor.length];
    private final int[] touched = new int[floor.length];
    private int count;

    static final class Basis {
        final float x, y, z, forwardX, forwardZ;

        Basis(float x, float y, float z, float aheadX, float aheadZ) {
            this.x = x;
            this.y = y;
            this.z = z;
            double length = Math.hypot(aheadX - x, aheadZ - z);
            if (length < .45) throw new IllegalArgumentException("Forward mark too close");
            forwardX = (float)((aheadX - x) / length);
            forwardZ = (float)((aheadZ - z) / length);
        }

        int cell(float worldX, float worldZ) {
            float dx = worldX - x, dz = worldZ - z;
            return Grid.cell(1000 * (dx * forwardX + dz * forwardZ),
                1000 * (dx * forwardZ - dz * forwardX));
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
        } else {
            observed[cell] |= WEAK;
            byte[] samples = floorHeight ? weakFloor : weakObstacle;
            if (samples[cell] < WEAK_SAMPLES) ++samples[cell];
        }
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
        for (int i = 0; i < count; ++i) {
            int cell = touched[i];
            int mask = observed[cell];
            int floorVote = (mask & FLOOR) != 0 ? 2 : weakFloor[cell] >= WEAK_SAMPLES ? 1 : 0;
            int obstacleVote = (mask & OBSTACLE) != 0 ? 2 : weakObstacle[cell] >= WEAK_SAMPLES ? 1 : 0;
            floor[cell] = (byte)Math.min(REQUIRED_VOTES, floor[cell] + floorVote);
            obstacle[cell] = (byte)Math.min(REQUIRED_VOTES, obstacle[cell] + obstacleVote);
            if (previewSamples[cell] >= 4 && previews[cell] < 2) ++previews[cell];
            observed[cell] = weakFloor[cell] = weakObstacle[cell] = previewSamples[cell] = 0;
        }
        count = 0;
    }

    byte[] snapshot() {
        byte[] cells = new byte[floor.length];
        for (int i = 0; i < cells.length; ++i) {
            // A single obstacle observation also suspends the free classification.
            if (obstacle[i] >= REQUIRED_VOTES) cells[i] = 8;
            else if (obstacle[i] == 0 && floor[i] >= REQUIRED_VOTES) cells[i] = -8;
            else if (obstacle[i] == 0 && previews[i] >= 2) cells[i] = Grid.VISUAL_PREVIEW;
        }
        return cells;
    }
}
