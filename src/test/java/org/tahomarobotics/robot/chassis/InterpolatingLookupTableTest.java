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
