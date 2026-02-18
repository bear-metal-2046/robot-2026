package org.tahomarobotics.robot.util;

import java.util.Arrays;
import java.util.Map;
import java.util.TreeMap;

/**
 * A multi-output lookup table (LUT) that linearly interpolates between points.
 *
 * Keys are sorted automatically. Each entry stores N output columns (double[]).
 *
 * Example:
 *   table.addEntry(2.0, 50.0, 30.0); // input=2.0 -> outputs=[50, 30]
 *   table.addEntry(4.0, 70.0, 20.0);
 *   double[] out = table.get(3.0);   // interpolates halfway -> [60, 25]
 */
public class InterpolatingLookupTable {
    private final TreeMap<Double, double[]> map = new TreeMap<>();
    private int columns = -1;

    /** Adds a row: input -> outputs (one or more columns). */
    public void addEntry(double input, double... outputs) {
        if (outputs == null || outputs.length == 0) {
            throw new IllegalArgumentException("InterpolatingLookupTable.addEntry requires at least 1 output column.");
        }

        if (columns < 0) {
            columns = outputs.length; // first entry defines column count
        } else if (outputs.length != columns) {
            throw new IllegalArgumentException(
                    "Column count mismatch. Expected " + columns + " outputs but got " + outputs.length + ".");
        }

        // store a defensive copy so external code can't mutate internal table
        map.put(input, Arrays.copyOf(outputs, outputs.length));
    }

    /**
     * Gets interpolated outputs for the query.
     * - If query is below the smallest key, returns first row (clamped).
     * - If query is above the largest key, returns last row (clamped).
     * - If query is exactly on a key, returns that row.
     * - Otherwise returns linear interpolation between surrounding keys.
     */
    public double[] get(double query) {
        if (map.isEmpty()) {
            throw new IllegalStateException("InterpolatingLookupTable is empty. Add entries before calling get().");
        }

        Map.Entry<Double, double[]> floor = map.floorEntry(query);
        Map.Entry<Double, double[]> ceil = map.ceilingEntry(query);

        // Clamp low
        if (floor == null) {
            return Arrays.copyOf(map.firstEntry().getValue(), columns);
        }
        // Clamp high
        if (ceil == null) {
            return Arrays.copyOf(map.lastEntry().getValue(), columns);
        }

        double x0 = floor.getKey();
        double x1 = ceil.getKey();
        double[] y0 = floor.getValue();
        double[] y1 = ceil.getValue();

        // Exact key match or same bracket key (should be rare unless duplicate key)
        if (x1 == x0) {
            return Arrays.copyOf(y0, columns);
        }

        // Interpolation factor t in [0,1]
        double t = (query - x0) / (x1 - x0);

        double[] result = new double[columns];
        for (int i = 0; i < columns; i++) {
            result[i] = y0[i] + t * (y1[i] - y0[i]);
        }
        return result;
    }

    /** @return number of output columns per row, or -1 if no entries exist yet. */
    public int getColumnCount() {
        return columns;
    }

    /** @return number of rows in the table. */
    public int size() {
        return map.size();
    }

    /** Removes all entries. */
    public void clear() {
        map.clear();
        columns = -1;
    }
}
