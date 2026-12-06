package org.embeddedcars.patrol;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;

/** Relates sensor depths to the floor observed in the same camera pixels. */
final class DepthAlignment {
    static final int LAYOUTS = 4;
    private static final int HISTORY = 8, MIN_VIEWS = 3, MIN_PAIRS = 12;
    private static final int MIN_DEPTH_SPAN_MM = 220;
    private static final float MIN_VIEW_DISTANCE_M = .07f;
    private final ArrayDeque<View> views = new ArrayDeque<>();
    private Result result;

    static final class Result {
        final int layout, matches, errorMm;
        final double scale;

        Result(int layout, double scale, int matches, int errorMm) {
            this.layout = layout;
            this.scale = scale;
            this.matches = matches;
            this.errorMm = errorMm;
        }
    }

    private static final class View {
        final float x, y;
        final int[][] expected;
        final int[][] measured;

        View(float x, float y, int[][] expected, int[][] measured, int count) {
            this.x = x;
            this.y = y;
            this.expected = new int[LAYOUTS][];
            this.measured = new int[LAYOUTS][];
            for (int i = 0; i < LAYOUTS; i++) {
                this.expected[i] = Arrays.copyOf(expected[i], count);
                this.measured[i] = Arrays.copyOf(measured[i], count);
            }
        }
    }

    static int imageColumn(int col, int width, int layout) {
        return (layout & 1) == 0 ? col : width - 1 - col;
    }

    static int imageRow(int row, int height, int layout) {
        return (layout & 2) == 0 ? row : height - 1 - row;
    }

    static boolean matches(int expected, int measured, double scale) {
        return expected > 0 && measured > 0
            && Math.abs(expected - measured * scale) <= Math.min(75, 25 + expected * .025);
    }

    static boolean localFloorMatch(int expected, int measured, int confidence, double scale,
        float verticalPerMetre, double rayErrorMm, boolean calibrated) {
        int minimum = calibrated ? VisionGrid.LOW_CONFIDENCE : VisionGrid.HIGH_CONFIDENCE;
        return confidence >= minimum && rayErrorMm <= 35 && matches(expected, measured, scale)
            && Math.abs(measured * scale - expected) * verticalPerMetre <= VisionGrid.FLOOR_TOLERANCE * 1000;
    }

    Result result() {
        return result;
    }

    void observe(float x, float y, int[][] expected, int[][] measured, int count) {
        if (result != null || count < 3) return;
        for (View view : views)
            if (Math.hypot(view.x - x, view.y - y) < MIN_VIEW_DISTANCE_M) return;
        boolean usable = false;
        for (int[] values : measured) {
            int n = 0;
            for (int i = 0; i < count; ++i) if (values[i] > 0) ++n;
            usable |= n >= 3;
        }
        if (!usable) return;
        views.addLast(new View(x, y, expected, measured, count));
        if (views.size() > HISTORY) views.removeFirst();
        if (views.size() < MIN_VIEWS) return;
        Result best = null;
        for (int layout = 0; layout < LAYOUTS; ++layout) {
            Result candidate = fit(layout);
            if (candidate != null && (best == null || candidate.errorMm + 10 < best.errorMm))
                best = candidate;
        }
        result = best;
    }

    private Result fit(int layout) {
        ArrayList<Double> scales = new ArrayList<>();
        for (View view : views)
            for (int i = 0; i < view.expected[layout].length; ++i)
                if (view.measured[layout][i] > 0)
                    scales.add(view.expected[layout][i] / (double)view.measured[layout][i]);
        if (scales.size() < MIN_PAIRS) return null;
        scales.sort(null);
        double scale = scales.get(scales.size() / 2);
        if (scale < .75 || scale > 1.30) return null;
        if (Math.abs(scale - 1) < .025) scale = 1;
        int agreement = 0, agreeingViews = 0, min = Integer.MAX_VALUE, max = 0;
        ArrayList<Integer> errors = new ArrayList<>();
        for (View view : views) {
            int acceptedHere = 0;
            for (int i = 0; i < view.expected[layout].length; ++i) {
                int expected = view.expected[layout][i], actual = view.measured[layout][i];
                if (actual <= 0) continue;
                errors.add((int)Math.round(Math.abs(expected - actual * scale)));
                if (matches(expected, actual, scale)) {
                    ++acceptedHere;
                    min = Math.min(min, expected);
                    max = Math.max(max, expected);
                }
            }
            if (acceptedHere >= 3) ++agreeingViews;
            agreement += acceptedHere;
        }
        if (agreement < MIN_PAIRS || agreement * 5 < scales.size() * 4 || agreeingViews < MIN_VIEWS
            || max - min < MIN_DEPTH_SPAN_MM) return null;
        errors.sort(null);
        return new Result(layout, scale, agreement, errors.get(errors.size() / 2));
    }
}
