package org.tahomarobotics.robot.chassis;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import org.junit.jupiter.api.Test;
import org.tahomarobotics.robot.util.InterpolatingLookupTable;

public class InterpolatingLookupTableTest {

    @Test
    public void getAt2Point5ReturnsExpectedWithinTolerance() {
        InterpolatingLookupTable table = new InterpolatingLookupTable();
        table.addEntry(2.0, 10.0, 50.0, 1.0);
        table.addEntry(3.0, 30.0, 30.0, 3.0);

        // halfway between 2.0 and 3.0
        double[] expected = {20.0, 40.0, 2.0};
        double[] actual = table.get(2.5);

        assertArrayEquals(expected, actual, 1e-6);
    }
}
