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

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static org.junit.jupiter.api.Assertions.*;

class SwerveDriveLimiterTest {

    private static final double HALF_WIDTH_METERS = 0.2635;
    private static final double DELTA_TIME = 0.02;
    private static final double MAX_ACCEL = ChassisConstants.MAX_ACCELERATION.in(MetersPerSecondPerSecond);
    private static final double TOLERANCE = 1e-9;
    private static final double MODULE_RADIUS = Math.hypot(HALF_WIDTH_METERS, HALF_WIDTH_METERS);

    // Speed delta producing acceleration above the limit
    private static final double ABOVE_LIMIT_SPEED = MAX_ACCEL * DELTA_TIME * 1.1;
    // Speed delta producing acceleration below the limit
    private static final double BELOW_LIMIT_SPEED = MAX_ACCEL * DELTA_TIME * 0.9;
    // Non-zero starting speed for tests that don't begin from rest
    private static final double STARTING_SPEED = MAX_ACCEL * DELTA_TIME * 5;

    private static final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
            new Translation2d(+HALF_WIDTH_METERS, +HALF_WIDTH_METERS),
            new Translation2d(+HALF_WIDTH_METERS, -HALF_WIDTH_METERS),
            new Translation2d(-HALF_WIDTH_METERS, +HALF_WIDTH_METERS),
            new Translation2d(-HALF_WIDTH_METERS, -HALF_WIDTH_METERS)
    );

    private SwerveDriveLimiter limiter;
    private SlewRateLimiter translationLimiter;
    private SlewRateLimiter rotationLimiter;

    @BeforeAll
    static void initHAL() {
        HAL.initialize(500, 0);
    }

    @BeforeEach
    void setUp() {
        SimHooks.pauseTiming();
        SimHooks.restartTiming();

        limiter = new SwerveDriveLimiter(kinematics, ChassisConstants.MAX_ACCELERATION, ChassisConstants.MAX_DECELERATION);
        limiter.reset(new ChassisSpeeds());

        translationLimiter = new SlewRateLimiter(MAX_ACCEL);
        rotationLimiter = new SlewRateLimiter(MAX_ACCEL / MODULE_RADIUS);
    }

    @AfterEach
    void tearDown() {
        SimHooks.resumeTiming();
    }

    private void resetWithSpeeds(ChassisSpeeds startingSpeeds) {
        limiter.reset(startingSpeeds);
        double startMagnitude = Math.hypot(startingSpeeds.vxMetersPerSecond, startingSpeeds.vyMetersPerSecond);
        translationLimiter.reset(startMagnitude);
        rotationLimiter.reset(startingSpeeds.omegaRadiansPerSecond);
    }

    private ChassisSpeeds stepAndCalculate(ChassisSpeeds requested) {
        SimHooks.stepTiming(DELTA_TIME);
        return limiter.calculate(requested);
    }

    /**
     * Compute expected output using two SlewRateLimiters: one for translational magnitude,
     * one for rotational velocity. Limit the magnitude then reconstruct vx/vy from the angle.
     */
    private ChassisSpeeds computeExpected(ChassisSpeeds requested) {
        double magnitude = Math.hypot(requested.vxMetersPerSecond, requested.vyMetersPerSecond);
        double angle = Math.atan2(requested.vyMetersPerSecond, requested.vxMetersPerSecond);

        double limitedMagnitude = translationLimiter.calculate(magnitude);
        double limitedOmega = rotationLimiter.calculate(requested.omegaRadiansPerSecond);

        return new ChassisSpeeds(
                limitedMagnitude * Math.cos(angle),
                limitedMagnitude * Math.sin(angle),
                limitedOmega);
    }

    private void assertSpeedsEqual(ChassisSpeeds expected, ChassisSpeeds actual, String label) {
        assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, TOLERANCE, label + " vx");
        assertEquals(expected.vyMetersPerSecond, actual.vyMetersPerSecond, TOLERANCE, label + " vy");
        assertEquals(expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, TOLERANCE, label + " omega");
    }

    // =====================================================================
    // Translation above limit
    // =====================================================================

    @Test
    void testTranslationAboveLimit_positiveX() {
        var requested = new ChassisSpeeds(ABOVE_LIMIT_SPEED, 0, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+X above limit");
    }

    @Test
    void testTranslationAboveLimit_negativeX() {
        resetWithSpeeds(new ChassisSpeeds(-STARTING_SPEED, 0, 0));
        var requested = new ChassisSpeeds(-(STARTING_SPEED + ABOVE_LIMIT_SPEED), 0, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-X above limit from moving");
    }

    @Test
    void testTranslationAboveLimit_positiveY() {
        resetWithSpeeds(new ChassisSpeeds(0, STARTING_SPEED, 0));
        var requested = new ChassisSpeeds(0, STARTING_SPEED + ABOVE_LIMIT_SPEED, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+Y above limit from moving");
    }

    @Test
    void testTranslationAboveLimit_negativeY() {
        var requested = new ChassisSpeeds(0, -ABOVE_LIMIT_SPEED, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-Y above limit");
    }

    @Test
    void testTranslationAboveLimit_positiveDiagonal() {
        double cs = STARTING_SPEED / Math.sqrt(2);
        double cr = (STARTING_SPEED + ABOVE_LIMIT_SPEED) / Math.sqrt(2);
        resetWithSpeeds(new ChassisSpeeds(cs, cs, 0));
        var requested = new ChassisSpeeds(cr, cr, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+X+Y above limit from moving");
    }

    @Test
    void testTranslationAboveLimit_negativeDiagonal() {
        double c = -ABOVE_LIMIT_SPEED / Math.sqrt(2);
        var requested = new ChassisSpeeds(c, c, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-X-Y above limit");
    }

    // =====================================================================
    // Translation below limit
    // =====================================================================

    @Test
    void testTranslationBelowLimit_positiveX() {
        var requested = new ChassisSpeeds(BELOW_LIMIT_SPEED, 0, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+X below limit");
        assertSpeedsEqual(requested, actual, "+X below limit (unchanged)");
    }

    @Test
    void testTranslationBelowLimit_negativeX() {
        resetWithSpeeds(new ChassisSpeeds(-STARTING_SPEED, 0, 0));
        var requested = new ChassisSpeeds(-(STARTING_SPEED + BELOW_LIMIT_SPEED), 0, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-X below limit from moving");
        assertSpeedsEqual(requested, actual, "-X below limit (unchanged)");
    }

    @Test
    void testTranslationBelowLimit_positiveY() {
        var requested = new ChassisSpeeds(0, BELOW_LIMIT_SPEED, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+Y below limit");
        assertSpeedsEqual(requested, actual, "+Y below limit (unchanged)");
    }

    @Test
    void testTranslationBelowLimit_negativeY() {
        resetWithSpeeds(new ChassisSpeeds(0, -STARTING_SPEED, 0));
        var requested = new ChassisSpeeds(0, -(STARTING_SPEED + BELOW_LIMIT_SPEED), 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-Y below limit from moving");
        assertSpeedsEqual(requested, actual, "-Y below limit (unchanged)");
    }

    @Test
    void testTranslationBelowLimit_positiveDiagonal() {
        double c = BELOW_LIMIT_SPEED / Math.sqrt(2);
        var requested = new ChassisSpeeds(c, c, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+X+Y below limit");
        assertSpeedsEqual(requested, actual, "+X+Y below limit (unchanged)");
    }

    @Test
    void testTranslationBelowLimit_negativeDiagonal() {
        double cs = -STARTING_SPEED / Math.sqrt(2);
        double cr = -(STARTING_SPEED + BELOW_LIMIT_SPEED) / Math.sqrt(2);
        resetWithSpeeds(new ChassisSpeeds(cs, cs, 0));
        var requested = new ChassisSpeeds(cr, cr, 0);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-X-Y below limit from moving");
        assertSpeedsEqual(requested, actual, "-X-Y below limit (unchanged)");
    }

    // =====================================================================
    // Rotation above limit
    // =====================================================================

    @Test
    void testRotationAboveLimit_positive() {
        double omega = ABOVE_LIMIT_SPEED / MODULE_RADIUS;
        var requested = new ChassisSpeeds(0, 0, omega);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+omega above limit");
    }

    @Test
    void testRotationAboveLimit_negative() {
        double startOmega = -STARTING_SPEED / MODULE_RADIUS;
        resetWithSpeeds(new ChassisSpeeds(0, 0, startOmega));
        double omega = -(STARTING_SPEED + ABOVE_LIMIT_SPEED) / MODULE_RADIUS;
        var requested = new ChassisSpeeds(0, 0, omega);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-omega above limit from moving");
    }

    // =====================================================================
    // Rotation below limit
    // =====================================================================

    @Test
    void testRotationBelowLimit_positive() {
        double startOmega = STARTING_SPEED / MODULE_RADIUS;
        resetWithSpeeds(new ChassisSpeeds(0, 0, startOmega));
        double omega = (STARTING_SPEED + BELOW_LIMIT_SPEED) / MODULE_RADIUS;
        var requested = new ChassisSpeeds(0, 0, omega);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "+omega below limit from moving");
        assertSpeedsEqual(requested, actual, "+omega below limit (unchanged)");
    }

    @Test
    void testRotationBelowLimit_negative() {
        double omega = -BELOW_LIMIT_SPEED / MODULE_RADIUS;
        var requested = new ChassisSpeeds(0, 0, omega);
        var actual = stepAndCalculate(requested);
        var expected = computeExpected(requested);
        assertSpeedsEqual(expected, actual, "-omega below limit");
        assertSpeedsEqual(requested, actual, "-omega below limit (unchanged)");
    }
}
