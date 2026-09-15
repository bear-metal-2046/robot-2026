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
package org.tahomarobotics.robot.hopper;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import org.tahomarobotics.robot.util.Identity;

public class HopperConstants {
    static final double HOPPER_GEAR_RATIO;
    static final AngularVelocity SET_ANGULAR_VELOCITY_DEFAULT = RotationsPerSecond.of(45);
    static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(200);
    static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(40);

    static final AngularVelocity INDEXING_VELOCITY;
    static final AngularVelocity COLLECTING_VELOCITY = RotationsPerSecond.of(1);
    static final AngularVelocity EJECTING_VELOCITY = RotationsPerSecond.of(-65); // Previous: -30 RPS
    static final AngularVelocity BACKWARDS_SHOT_INDEXING_VELOCITY = RotationsPerSecond.of(15);

    // Time to spin the hopper half a rotation (at COLLECTING_VELOCITY) to push balls partly into the superstructure
    static final Time HOPPER_HALF_ROTATION_TIME = Seconds.of(0.5);

    private static final Current HOPPER_CURRENT_LIMIT = Amps.of(20);

    private static final double NOMINAL_RANGE;
    private static final double FRONT_HOPPER_CURRENT_AVERAGE;
    private static final double BACK_HOPPER_CURRENT_AVERAGE;

    static final Current FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MIN;
    static final Current FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MAX;
    static final Current BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MIN;
    static final Current BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MAX;

    static final TalonFXConfiguration HOPPER_MOTOR_CONFIG;

    static {
        switch (Identity.getIdentity()) {
                case BEARODACTYL:
                        INDEXING_VELOCITY = RotationsPerSecond.of(30);
                        HOPPER_GEAR_RATIO = (32d / 9d) * (20d / 15d);
                        HOPPER_MOTOR_CONFIG = new TalonFXConfiguration()
                                .withSlot0(
                                        new Slot0Configs()
                                                .withKP(0.05243 * 2)
                                                .withKS(0.16206)
                                                .withKV(0.11791)
                                                .withKA(0.0026633)
                                ).withMotorOutput(new MotorOutputConfigs()
                                        .withNeutralMode(NeutralModeValue.Coast)
                                        .withInverted(InvertedValue.CounterClockwise_Positive))
                                .withMotionMagic(new MotionMagicConfigs()
                                        .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                                        .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                                        .withMotionMagicJerk(5000))
                                .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true));
                        NOMINAL_RANGE = 0.20;
                        FRONT_HOPPER_CURRENT_AVERAGE = 2.1126;
                        BACK_HOPPER_CURRENT_AVERAGE = 0;

                        FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MIN = Amps.of(FRONT_HOPPER_CURRENT_AVERAGE - (FRONT_HOPPER_CURRENT_AVERAGE * NOMINAL_RANGE));
                        FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MAX = Amps.of(FRONT_HOPPER_CURRENT_AVERAGE + (FRONT_HOPPER_CURRENT_AVERAGE * NOMINAL_RANGE));

                        BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MIN = null;
                        BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MAX = null;
                        break;
                case HINDENBEARG_MK2:
                case SIMULATION:
                default:
                        INDEXING_VELOCITY = RotationsPerSecond.of(75); // Desired: ~70-80 RPS, Previous: 35 RPS
                        HOPPER_GEAR_RATIO = (28d / 12) * (15d / 20d) * Math.pow((20d / 21d), 5); // Previous: (28d / 14d) * (20d / 15d)
                        HOPPER_MOTOR_CONFIG = new TalonFXConfiguration()
                                .withSlot0(
                                        new Slot0Configs()
                                                .withKP(0.049394 * 2)
                                                .withKS(0.22935)
                                                .withKV(0.25477)
                                                .withKA(0.0069193*2)
                                ).withMotorOutput(new MotorOutputConfigs()
                                        .withNeutralMode(NeutralModeValue.Coast)
                                        .withInverted(InvertedValue.CounterClockwise_Positive))
                                .withMotionMagic(new MotionMagicConfigs()
                                        .withMotionMagicCruiseVelocity(MAX_ANGULAR_VELOCITY)
                                        .withMotionMagicAcceleration(MAX_ANGULAR_ACCELERATION)
                                        .withMotionMagicJerk(5000))
                                .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(HOPPER_GEAR_RATIO))
                                .withAudio(new AudioConfigs().withBeepOnBoot(true).withBeepOnConfig(true))
                                .withCurrentLimits(new CurrentLimitsConfigs()
                                        .withSupplyCurrentLimit(HOPPER_CURRENT_LIMIT));

                    NOMINAL_RANGE = 0.30;
                    FRONT_HOPPER_CURRENT_AVERAGE = 8.8;
                    BACK_HOPPER_CURRENT_AVERAGE = 8.8;
                
                    FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MIN = Amps.of(FRONT_HOPPER_CURRENT_AVERAGE - (FRONT_HOPPER_CURRENT_AVERAGE * NOMINAL_RANGE));
                    FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MAX = Amps.of(FRONT_HOPPER_CURRENT_AVERAGE + (FRONT_HOPPER_CURRENT_AVERAGE * NOMINAL_RANGE));
                    
                    BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MIN = Amps.of(BACK_HOPPER_CURRENT_AVERAGE - (BACK_HOPPER_CURRENT_AVERAGE * NOMINAL_RANGE));
                    BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MAX = Amps.of(BACK_HOPPER_CURRENT_AVERAGE + (BACK_HOPPER_CURRENT_AVERAGE * NOMINAL_RANGE));

                    break;
        }
    }
}