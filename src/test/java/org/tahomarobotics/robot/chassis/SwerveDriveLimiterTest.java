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

import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class SwerveDriveLimiterTest {

  private static final double DELTA_TIME = 0.02;
  private static final double MAX_LINEAR_ACCEL =
      ChassisConstants.MAX_ACCELERATION.in(MetersPerSecondPerSecond);
  private static final double MAX_ANGULAR_ACCEL =
      ChassisConstants.MAX_ANGULAR_ACCELERATION.in(RadiansPerSecondPerSecond);
  private static final double TOLERANCE = 1e-9;

  // Speed delta producing acceleration above the limit
  private static final double ABOVE_LIMIT_SPEED = MAX_LINEAR_ACCEL * DELTA_TIME * 1.1;
  // Speed delta producing acceleration below the limit
  private static final double BELOW_LIMIT_SPEED = MAX_LINEAR_ACCEL * DELTA_TIME * 0.9;
  // Non-zero starting speed for tests that don't begin from rest
  private static final double STARTING_SPEED = MAX_LINEAR_ACCEL * DELTA_TIME * 5;

  // Angular velocity delta producing acceleration above the limit
  private static final double ABOVE_LIMIT_OMEGA = MAX_ANGULAR_ACCEL * DELTA_TIME * 1.1;
  // Angular velocity delta producing acceleration below the limit
  private static final double BELOW_LIMIT_OMEGA = MAX_ANGULAR_ACCEL * DELTA_TIME * 0.9;
  // Non-zero starting angular velocity for tests that don't begin from rest
  private static final double STARTING_OMEGA = MAX_ANGULAR_ACCEL * DELTA_TIME * 5;

  private SwerveDriveLimiter limiter;
  private ChassisSpeeds lastSpeeds;

  @BeforeAll
  static void initHAL() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    SimHooks.restartTiming();

    limiter = new SwerveDriveLimiter(MAX_LINEAR_ACCEL, MAX_ANGULAR_ACCEL);
    limiter.reset(new ChassisSpeeds());
    lastSpeeds = new ChassisSpeeds();
  }

  @AfterEach
  void tearDown() {
    SimHooks.resumeTiming();
  }

  private void resetWithSpeeds(ChassisSpeeds startingSpeeds) {
    limiter.reset(startingSpeeds);
    lastSpeeds = startingSpeeds;
  }

  private ChassisSpeeds stepAndCalculate(ChassisSpeeds requested) {
    SimHooks.stepTiming(DELTA_TIME);
    ChassisSpeeds actual = limiter.calculate(requested);
    lastSpeeds = actual;
    return actual;
  }

  /**
   * Expected value for a single axis: the previous value moved toward the requested value by at
   * most one timestep worth of acceleration.
   */
  private double computeExpectedAxis(double previous, double requested, double maxAccel) {
    double maxDelta = maxAccel * DELTA_TIME;
    return previous + MathUtil.clamp(requested - previous, -maxDelta, maxDelta);
  }

  /** Compute expected output by limiting vx, vy and omega independently. */
  private ChassisSpeeds computeExpected(ChassisSpeeds requested) {
    return new ChassisSpeeds(
        computeExpectedAxis(
            lastSpeeds.vxMetersPerSecond, requested.vxMetersPerSecond, MAX_LINEAR_ACCEL),
        computeExpectedAxis(
            lastSpeeds.vyMetersPerSecond, requested.vyMetersPerSecond, MAX_LINEAR_ACCEL),
        computeExpectedAxis(
            lastSpeeds.omegaRadiansPerSecond, requested.omegaRadiansPerSecond, MAX_ANGULAR_ACCEL));
  }

  private void assertSpeedsEqual(ChassisSpeeds expected, ChassisSpeeds actual, String label) {
    assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, TOLERANCE, label + " vx");
    assertEquals(expected.vyMetersPerSecond, actual.vyMetersPerSecond, TOLERANCE, label + " vy");
    assertEquals(
        expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, TOLERANCE, label + " omega");
  }

  // =====================================================================
  // Translation above limit
  // =====================================================================

  @Test
  void testTranslationAboveLimit_positiveX() {
    var requested = new ChassisSpeeds(ABOVE_LIMIT_SPEED, 0, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+X above limit");
    assertEquals(MAX_LINEAR_ACCEL * DELTA_TIME, actual.vxMetersPerSecond, TOLERANCE, "+X limited");
  }

  @Test
  void testTranslationAboveLimit_negativeX() {
    resetWithSpeeds(new ChassisSpeeds(-STARTING_SPEED, 0, 0));
    var requested = new ChassisSpeeds(-(STARTING_SPEED + ABOVE_LIMIT_SPEED), 0, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-X above limit from moving");
  }

  @Test
  void testTranslationAboveLimit_positiveY() {
    resetWithSpeeds(new ChassisSpeeds(0, STARTING_SPEED, 0));
    var requested = new ChassisSpeeds(0, STARTING_SPEED + ABOVE_LIMIT_SPEED, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+Y above limit from moving");
  }

  @Test
  void testTranslationAboveLimit_negativeY() {
    var requested = new ChassisSpeeds(0, -ABOVE_LIMIT_SPEED, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-Y above limit");
  }

  @Test
  void testTranslationAboveLimit_positiveDiagonal() {
    resetWithSpeeds(new ChassisSpeeds(STARTING_SPEED, STARTING_SPEED, 0));
    var requested =
        new ChassisSpeeds(
            STARTING_SPEED + ABOVE_LIMIT_SPEED, STARTING_SPEED + ABOVE_LIMIT_SPEED, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+X+Y above limit from moving");
  }

  @Test
  void testTranslationAboveLimit_negativeDiagonal() {
    var requested = new ChassisSpeeds(-ABOVE_LIMIT_SPEED, -ABOVE_LIMIT_SPEED, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-X-Y above limit");
  }

  @Test
  void testTranslationAboveLimit_axesLimitedIndependently() {
    // Only vx changes faster than the limit, so only vx should be limited
    resetWithSpeeds(new ChassisSpeeds(0, STARTING_SPEED, STARTING_OMEGA));
    var requested = new ChassisSpeeds(ABOVE_LIMIT_SPEED, STARTING_SPEED, STARTING_OMEGA);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "vx above limit only");
    assertEquals(STARTING_SPEED, actual.vyMetersPerSecond, TOLERANCE, "vy untouched");
    assertEquals(STARTING_OMEGA, actual.omegaRadiansPerSecond, TOLERANCE, "omega untouched");
  }

  // =====================================================================
  // Translation below limit
  // =====================================================================

  @Test
  void testTranslationBelowLimit_positiveX() {
    var requested = new ChassisSpeeds(BELOW_LIMIT_SPEED, 0, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+X below limit");
    assertSpeedsEqual(requested, actual, "+X below limit (unchanged)");
  }

  @Test
  void testTranslationBelowLimit_negativeX() {
    resetWithSpeeds(new ChassisSpeeds(-STARTING_SPEED, 0, 0));
    var requested = new ChassisSpeeds(-(STARTING_SPEED + BELOW_LIMIT_SPEED), 0, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-X below limit from moving");
    assertSpeedsEqual(requested, actual, "-X below limit (unchanged)");
  }

  @Test
  void testTranslationBelowLimit_positiveY() {
    var requested = new ChassisSpeeds(0, BELOW_LIMIT_SPEED, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+Y below limit");
    assertSpeedsEqual(requested, actual, "+Y below limit (unchanged)");
  }

  @Test
  void testTranslationBelowLimit_negativeY() {
    resetWithSpeeds(new ChassisSpeeds(0, -STARTING_SPEED, 0));
    var requested = new ChassisSpeeds(0, -(STARTING_SPEED + BELOW_LIMIT_SPEED), 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-Y below limit from moving");
    assertSpeedsEqual(requested, actual, "-Y below limit (unchanged)");
  }

  @Test
  void testTranslationBelowLimit_positiveDiagonal() {
    resetWithSpeeds(new ChassisSpeeds(STARTING_SPEED, STARTING_SPEED, 0));
    var requested =
        new ChassisSpeeds(
            STARTING_SPEED + BELOW_LIMIT_SPEED, STARTING_SPEED + BELOW_LIMIT_SPEED, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+X+Y below limit");
    assertSpeedsEqual(requested, actual, "+X+Y below limit (unchanged)");
  }

  @Test
  void testTranslationBelowLimit_negativeDiagonal() {
    resetWithSpeeds(new ChassisSpeeds(-STARTING_SPEED, -STARTING_SPEED, 0));
    var requested =
        new ChassisSpeeds(
            -(STARTING_SPEED + BELOW_LIMIT_SPEED), -(STARTING_SPEED + BELOW_LIMIT_SPEED), 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-X-Y below limit from moving");
    assertSpeedsEqual(requested, actual, "-X-Y below limit (unchanged)");
  }

  // =====================================================================
  // Rotation above limit
  // =====================================================================

  @Test
  void testRotationAboveLimit_positive() {
    var requested = new ChassisSpeeds(0, 0, ABOVE_LIMIT_OMEGA);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+omega above limit");
    assertEquals(
        MAX_ANGULAR_ACCEL * DELTA_TIME, actual.omegaRadiansPerSecond, TOLERANCE, "+omega limited");
  }

  @Test
  void testRotationAboveLimit_negative() {
    resetWithSpeeds(new ChassisSpeeds(0, 0, -STARTING_OMEGA));
    var requested = new ChassisSpeeds(0, 0, -(STARTING_OMEGA + ABOVE_LIMIT_OMEGA));
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-omega above limit from moving");
  }

  // =====================================================================
  // Rotation below limit
  // =====================================================================

  @Test
  void testRotationBelowLimit_positive() {
    resetWithSpeeds(new ChassisSpeeds(0, 0, STARTING_OMEGA));
    var requested = new ChassisSpeeds(0, 0, STARTING_OMEGA + BELOW_LIMIT_OMEGA);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "+omega below limit from moving");
    assertSpeedsEqual(requested, actual, "+omega below limit (unchanged)");
  }

  @Test
  void testRotationBelowLimit_negative() {
    var requested = new ChassisSpeeds(0, 0, -BELOW_LIMIT_OMEGA);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "-omega below limit");
    assertSpeedsEqual(requested, actual, "-omega below limit (unchanged)");
  }

  // =====================================================================
  // Reset and multi-step behavior
  // =====================================================================

  @Test
  void testResetLimitsFromCurrentSpeeds() {
    // After a reset the limiter accelerates away from the reset speeds instead of from rest
    resetWithSpeeds(new ChassisSpeeds(STARTING_SPEED, STARTING_SPEED, STARTING_OMEGA));
    var requested = new ChassisSpeeds(0, 0, 0);
    var expected = computeExpected(requested);
    var actual = stepAndCalculate(requested);
    assertSpeedsEqual(expected, actual, "decelerating from reset speeds");
    assertEquals(
        STARTING_SPEED - MAX_LINEAR_ACCEL * DELTA_TIME,
        actual.vxMetersPerSecond,
        TOLERANCE,
        "vx decelerating at limit");
    assertEquals(
        STARTING_OMEGA - MAX_ANGULAR_ACCEL * DELTA_TIME,
        actual.omegaRadiansPerSecond,
        TOLERANCE,
        "omega decelerating at limit");
  }

  @Test
  void testRepeatedStepsAccelerateAtLimit() {
    var requested = new ChassisSpeeds(STARTING_SPEED * 10, 0, 0);
    for (int step = 1; step <= 5; step++) {
      var expected = computeExpected(requested);
      var actual = stepAndCalculate(requested);
      assertSpeedsEqual(expected, actual, "step " + step);
      assertEquals(
          MAX_LINEAR_ACCEL * DELTA_TIME * step,
          actual.vxMetersPerSecond,
          TOLERANCE,
          "step " + step + " ramp");
    }
  }

  @Test
  void testRepeatedStepsHoldSpeedWithinLimit() {
    var requested = new ChassisSpeeds(BELOW_LIMIT_SPEED * 0.5, BELOW_LIMIT_SPEED * 0.5, 0);
    for (int step = 1; step <= 3; step++) {
      var expected = computeExpected(requested);
      var actual = stepAndCalculate(requested);
      assertSpeedsEqual(expected, actual, "step " + step);
      assertSpeedsEqual(requested, actual, "step " + step + " (unchanged)");
    }
  }
}
