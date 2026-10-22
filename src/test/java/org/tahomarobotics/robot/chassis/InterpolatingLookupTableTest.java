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
package org.tahomarobotics.robot.chassis;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import org.junit.jupiter.api.Test;
import org.tahomarobotics.robot.util.InterpolatingLookupTable;

public class InterpolatingLookupTableTest {

    @Test
    public void exactKeyReturnsExactRow() {
        InterpolatingLookupTable table = new InterpolatingLookupTable();
        table.addEntry(2.0, 10.0, 50.0, 1.0);
        table.addEntry(3.0, 30.0, 30.0, 3.0);

        double[] actual = table.get(2.0);
        double[] expected = {10.0, 50.0, 1.0};

        assertArrayEquals(expected, actual, 1e-6);
    }

    @Test
    public void midpointInterpolatesCorrectly() {
        InterpolatingLookupTable table = new InterpolatingLookupTable();
        table.addEntry(2.0, 10.0, 50.0, 1.0);
        table.addEntry(3.0, 30.0, 30.0, 3.0);

        // 2.5 is exactly halfway
        double[] actual = table.get(2.5);
        double[] expected = {20.0, 40.0, 2.0};

        assertArrayEquals(expected, actual, 1e-6);
    }

    @Test
    public void belowRangeClampsToFirstRow() {
        InterpolatingLookupTable table = new InterpolatingLookupTable();
        table.addEntry(2.0, 10.0, 50.0, 1.0);
        table.addEntry(3.0, 30.0, 30.0, 3.0);

        // Query below smallest key
        double[] actual = table.get(1.0);
        double[] expected = {10.0, 50.0, 1.0};

        assertArrayEquals(expected, actual, 1e-6);
    }

    @Test
    public void aboveRangeClampsToLastRow() {
        InterpolatingLookupTable table = new InterpolatingLookupTable();
        table.addEntry(2.0, 10.0, 50.0, 1.0);
        table.addEntry(3.0, 30.0, 30.0, 3.0);

        // Query above largest key
        double[] actual = table.get(10.0);
        double[] expected = {30.0, 30.0, 3.0};

        assertArrayEquals(expected, actual, 1e-6);
    }
}
