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
