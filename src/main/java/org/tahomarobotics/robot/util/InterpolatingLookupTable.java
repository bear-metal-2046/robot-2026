/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot.util;

import java.util.Arrays;
import java.util.Map;
import java.util.TreeMap;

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

        if (x1 == x0) {
            return Arrays.copyOf(y0, columns);
        }

        double t = (query - x0) / (x1 - x0);

        double[] result = new double[columns];
        for (int i = 0; i < columns; i++) {
            result[i] = y0[i] + t * (y1[i] - y0[i]);
        }
        return result;
    }

    public int getColumnCount() {
        return columns;
    }

    public int size() {
        return map.size();
    }

    public void clear() {
        map.clear();
        columns = -1;
    }
}

/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot.util;

import java.util.TreeMap;

public class InterpolatingLookupTable {

    private final TreeMap<Double, double[]> table = new TreeMap<>();
    private int columns = -1;

    public void addEntry(double input, double... values) {
        if (columns == -1) {
            columns = values.length;
        } else if (values.length != columns) {
            throw new IllegalArgumentException(
                    "Expected " + columns + " values but got " + values.length);
        }
        table.put(input, values.clone());
    }

    public double[] get(double input) {
        if (table.isEmpty()) {
            throw new IllegalStateException("Lookup table is empty");
        }

        Double lower = table.floorKey(input);
        Double upper = table.ceilingKey(input);

        if (lower == null) return table.firstEntry().getValue().clone();
        if (upper == null) return table.lastEntry().getValue().clone();
        if (lower.equals(upper)) return table.get(lower).clone();

        double t = (input - lower) / (upper - lower);
        double[] lo = table.get(lower);
        double[] hi = table.get(upper);

        double[] result = new double[columns];
        for (int i = 0; i < columns; i++) {
            result[i] = lo[i] + t * (hi[i] - lo[i]);
        }
        return result;
    }
}
