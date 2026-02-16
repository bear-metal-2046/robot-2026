package org.tahomarobotics.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.lang.reflect.Method;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.TestInstance;
import org.junit.jupiter.api.TestInstance.Lifecycle;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import edu.wpi.first.math.util.Units;

@TestInstance(Lifecycle.PER_CLASS)
class FullFuelSimulationTest {

    private FuelSimulation simulation;
    private Method calculateExpansionPosition;

    @BeforeAll
    void setup() throws Exception {
        simulation = new FuelSimulation(null, null, null, null, null, null, null);
        calculateExpansionPosition = FuelSimulation.class
            .getDeclaredMethod("calculateExpansionPosition", float.class);
        calculateExpansionPosition.setAccessible(true);
    }

    @ParameterizedTest
    @CsvSource({
        "0, 0.0",
        "45, 6.444",
        "90, 10.174",
        "114, 11.066",
        "138, 11.991"
    })
    void calculateExpansionPositionMatchesExpectedExtension(float angleDegrees, double expectedInches) throws Exception {
        float angleRadians = (float) Math.toRadians(angleDegrees);
        float resultMeters = (float) calculateExpansionPosition.invoke(simulation, angleRadians);
        double actualInches = Units.metersToInches(resultMeters);

        double toleranceInches = 0.01;

        assertEquals(
            expectedInches,
            actualInches,
            toleranceInches,
            String.format(
                "collectorAngle=%.1f deg -> expected %.3f in, actual %.3f in (delta %.3f in)",
                angleDegrees,
                expectedInches,
                actualInches,
                actualInches - expectedInches));
    }
}
