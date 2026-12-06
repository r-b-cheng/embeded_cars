package org.embeddedcars.patrol;

/** Projects independently observed depth onto the existing navigation grid. */
final class VisionGrid {
    // Heights in metres above the selected ground plane.
    private static final float FLOOR_TOLERANCE = .04f, OBSTACLE_TOP = .40f;
    private static final int FLOOR = 1, OBSTACLE = 2;
    private final byte[] floor = new byte[Grid.N * Grid.N], obstacle = new byte[floor.length];
    private final byte[] observed = new byte[floor.length];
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

    void observe(Basis basis, float x, float y, float z) {
        float height = y - basis.y;
        if (height < -FLOOR_TOLERANCE || height > OBSTACLE_TOP) return;
        int cell = basis.cell(x, z);
        if (cell < 0) return;
        if (observed[cell] == 0) touched[count++] = cell;
        observed[cell] |= height <= FLOOR_TOLERANCE ? FLOOR : OBSTACLE;
    }

    void finishFrame() {
        for (int i = 0; i < count; ++i) {
            int cell = touched[i];
            int mask = observed[cell];
            if ((mask & FLOOR) != 0 && floor[cell] < 2) ++floor[cell];
            if ((mask & OBSTACLE) != 0 && obstacle[cell] < 2) ++obstacle[cell];
            observed[cell] = 0;
        }
        count = 0;
    }

    byte[] snapshot() {
        byte[] cells = new byte[floor.length];
        for (int i = 0; i < cells.length; ++i) {
            // A single obstacle observation also suspends the free classification.
            if (obstacle[i] >= 2) cells[i] = 8;
            else if (obstacle[i] == 0 && floor[i] >= 2) cells[i] = -8;
        }
        return cells;
    }
}
