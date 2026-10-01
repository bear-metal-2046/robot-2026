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
package org.tahomarobotics.robot.climber;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;

public class ClimberConstants {
  public static final Angle CLIMBER_ZEROING_ANGLE = Rotations.of(0);
  public static final Angle CLIMBER_STOWED_ANGLE = Rotations.of(0);
  public static final Angle CLIMBER_DEPLOYED_ANGLE = Rotations.of(1.9);
  public static final Angle CLIMBER_CLIMBED_ANGLE = Rotations.of(0.2);

  public static final double CLIMBER_ZEROING_OUTPUT = -1;
  public static final double CLIMBER_ZEROING_DELAY = 0.1;
  public static final AngularVelocity CLIMBER_ZERO_VELOCITY_THRESHOLD = DegreesPerSecond.of(0.1);

  public static final Distance CLIMBER_HEIGHT = Inches.of(7.28712 - 0.4752);
  public static final Distance SPOOL_RADIUS = Inches.of(0.562);

  static final AngularVelocity CLIMBER_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(100);
  static final AngularAcceleration CLIMBER_MAX_ANGULAR_ACCELERATION =
      RotationsPerSecondPerSecond.of(50);
  static final Current CLIMBER_CURRENT_LIMIT = Amps.of(10);
  static final Current CLIMBER_ZEROING_CURRENT_LIMIT = Amps.of(1);
  static final double CLIMBER_GEAR_RATIO = 23d / 1d * (60d / 10d);
  static final InvertedValue CLIMBER_INVERTED_VALUE = InvertedValue.Clockwise_Positive;

  static final TalonFXConfiguration CLIMBER_MOTOR_CONFIG =
      new TalonFXConfiguration()
          .withSlot0(
              new Slot0Configs()
                  .withKP(55d)
                  .withKI(0)
                  .withKD(0)
                  .withKS(0)
                  .withKV(16.6)
                  .withKA(0.0016)
                  .withKG(0.17))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withNeutralMode(NeutralModeValue.Brake)
                  .withInverted(CLIMBER_INVERTED_VALUE))
          .withCurrentLimits(
              new CurrentLimitsConfigs().withStatorCurrentLimit(CLIMBER_CURRENT_LIMIT))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(CLIMBER_MAX_ANGULAR_VELOCITY)
                  .withMotionMagicAcceleration(CLIMBER_MAX_ANGULAR_ACCELERATION)
                  .withMotionMagicJerk(5000))
          .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
          .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(CLIMBER_GEAR_RATIO));
}
