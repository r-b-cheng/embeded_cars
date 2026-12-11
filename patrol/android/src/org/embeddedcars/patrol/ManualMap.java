package org.embeddedcars.patrol;

import android.util.AtomicFile;
import java.io.ByteArrayOutputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/** Format for a measured floor plan with a surveyed starting pose. */
final class ManualMap {
    static byte[] read(InputStream in) throws IOException {
        if (in == null) throw new IOException();
        ByteArrayOutputStream data = new ByteArrayOutputStream();
        byte[] chunk = new byte[4096];
        for (int count; (count = in.read(chunk)) != -1;) {
            if (data.size() + count > 65536) throw new IOException("Map file is too large");
            data.write(chunk, 0, count);
        }
        return data.toByteArray();
    }

    static Grid parse(byte[] data) throws JSONException {
        JSONObject root = new JSONObject(new String(data, StandardCharsets.UTF_8));
        if (!Integer.valueOf(1).equals(root.get("version"))) throw new JSONException("Unknown map version");
        int size = number(root.get("cell_mm"), 100, 10000);
        int rows = number(root.get("rows"), 1, Grid.REFERENCE_N/2);
        int columns = number(root.get("columns"), 1, Grid.REFERENCE_N/2);
        JSONObject start = root.getJSONObject("start");
        int row = number(start.get("row"), 1, rows);
        int column = number(start.get("column"), 1, columns);
        int maxOffset = (size - 1) / 2;
        int forward = number(start.get("forward_of_center_mm"), -maxOffset, maxOffset);
        int right = number(start.get("right_of_center_mm"), -maxOffset, maxOffset);
        JSONArray list = root.getJSONArray("blocked");
        boolean[] blocked = new boolean[rows * columns];
        for (int i = 0; i < list.length(); i++) {
            JSONArray tile = list.getJSONArray(i);
            if (tile.length() != 2) throw new JSONException("Expected a row and a column");
            int r = number(tile.get(0), 1, rows), c = number(tile.get(1), 1, columns);
            blocked[(r - 1) * columns + c - 1] = true;
        }
        if (blocked[(row - 1) * columns + column - 1]) throw new JSONException("Start tile is blocked");
        return new Grid(size, rows, columns, row, column, forward, right, blocked);
    }

    private static int number(Object value, int min, int max) throws JSONException {
        if (!(value instanceof Integer) || (int)value < min || (int)value > max)
            throw new JSONException("Invalid map coordinate or dimension");
        return (int)value;
    }

    static void write(AtomicFile file, byte[] data) throws IOException {
        FileOutputStream out = file.startWrite();
        try {
            out.write(data);
            file.finishWrite(out);
        } catch (IOException e) {
            file.failWrite(out);
            throw e;
        }
    }
}
